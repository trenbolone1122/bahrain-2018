// Cockpit module: steering wheel, column, cowl, coaming, headrest, seat, tub liner,
// halo and mirrors. Authored reconstruction, not measured from a real chassis.
// Car-local metres, +X forward, +Y driver's left, +Z up.
//
// Static parts are built once and cached. The wheel is cached in its own frame and rotated by
// pose.steer. The LCD and shift lights are rebuilt per pose with a constant triangle count, so
// shutter poses can be used as motion keys.
#include "scene.h"
#include "wheel_mount.h"
#include "cockpit_parts.h"
#include "livery_art.h"
#include "bh_camera.h"
#include <array>
#include <cctype>
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>

namespace cockpit_artist {

// ---------------------------------------------------------------- frames and small maths
struct P2 { float x = 0, y = 0; };
using Loop = std::vector<P2>;   // closed outline, counter-clockwise, last point not repeated
using Row = std::vector<V>;
struct Frame {
    V o, x{1, 0, 0}, y{0, 1, 0}, z{0, 0, 1};
    V p(float a, float b, float c = 0) const { return o + x * a + y * b + z * c; }
    V d(float a, float b, float c = 0) const { return x * a + y * b + z * c; }
    Frame at(float a, float b, float c = 0) const { return {p(a, b, c), x, y, z}; }
};
static float smoothstep(float a, float b, float t) {
    t = std::clamp((t - a) / (b - a), 0.f, 1.f);
    return t * t * (3 - 2 * t);
}
// Part marks: every fixed triangle from `first` on belongs to `part`, until the next mark.
struct Mark { size_t first; cockpit_parts::Part part; };
static std::vector<Mark>& marks() { static std::vector<Mark> m; return m; }
static void mark(const Scene& s, cockpit_parts::Part p) { marks().push_back({s.tris.size(), p}); }
static float lerp(float a, float b, float t) { return a + (b - a) * t; }
static float spow(float v, float e) { return std::copysign(std::pow(std::abs(v), e), v); }

// Uniform Catmull-Rom through all points.
static std::vector<V> spline(const std::vector<V>& p, int sub, bool closed = false) {
    std::vector<V> r;
    const int n = int(p.size()), seg = closed ? n : n - 1;
    auto at = [&](int i) {
        if (closed) return p[size_t((i % n + n) % n)];
        if (i < 0) return p[0] * 2 - p[1];
        if (i >= n) return p[n - 1] * 2 - p[n - 2];
        return p[size_t(i)];
    };
    for (int i = 0; i < seg; i++) for (int k = 0; k < sub; k++) {
        float t = float(k) / sub, t2 = t * t, t3 = t2 * t;
        V a = at(i - 1), b = at(i), c = at(i + 1), d = at(i + 2);
        r.push_back((b * 2 + (c - a) * t + (a * 2 - b * 5 + c * 4 - d) * t2 + (b * 3 - a - c * 3 + d) * t3) * .5f);
    }
    if (!closed) r.push_back(p.back());
    return r;
}
// Piecewise smooth interpolation of a table keyed on its first column (monotone increasing).
static float table(const std::vector<P2>& t, float x) {
    if (x <= t.front().x) return t.front().y;
    for (size_t i = 1; i < t.size(); i++)
        if (x <= t[i].x) return t[i - 1].y + (t[i].y - t[i - 1].y) * smoothstep(t[i - 1].x, t[i].x, x);
    return t.back().y;
}

// ---------------------------------------------------------------- surfaces
enum Side { AS_IS, FLIP, OUTWARD };
// Smooth-shaded grid with area-weighted normals. UVs are metres along rows and columns.
static void grid(Scene& s, const std::vector<Row>& g, int m, bool closed = false, Side side = AS_IS) {
    const int R = int(g.size()), C = int(g[0].size()), cells = closed ? C : C - 1;
    std::vector<V> nrm(size_t(R * C));
    auto P = [&](int i, int j) { return g[size_t(i)][size_t(j % C)]; };
    auto N = [&](int i, int j) -> V& { return nrm[size_t(i * C + j % C)]; };
    for (int i = 0; i + 1 < R; i++) for (int j = 0; j < cells; j++) {
        V a = P(i, j), b = P(i + 1, j), c = P(i + 1, j + 1), d = P(i, j + 1);
        V n = cross(c - a, d - b);
        N(i, j) += n; N(i + 1, j) += n; N(i + 1, j + 1) += n; N(i, j + 1) += n;
    }
    float sign = side == FLIP ? -1.f : 1.f;
    if (side == OUTWARD) {
        float sum = 0;
        for (int i = 0; i < R; i++) {
            V c; for (V p : g[size_t(i)]) c += p;
            c = c / float(C);
            for (int j = 0; j < C; j++) sum += dot(N(i, j), P(i, j) - c);
        }
        sign = sum < 0 ? -1.f : 1.f;
    }
    // Poles: rows that collapse to a point share one normal.
    for (int i : {0, R - 1}) if (len(P(i, 0) - P(i, C / 2)) < 1e-6f) {
        V n; for (int j = 0; j < C; j++) n += N(i, j);
        for (int j = 0; j < C; j++) N(i, j) = n;
    }
    for (V& n : nrm) n = unit(n) * sign;
    std::vector<float> vu(size_t(C + 1), 0.f);
    const int mid = R / 2;
    for (int j = 1; j <= C; j++) vu[size_t(j)] = vu[size_t(j - 1)] + len(P(mid, j) - P(mid, j - 1));
    float v0 = 0;
    for (int i = 0; i + 1 < R; i++) {
        float v1 = v0 + len(P(i + 1, C / 3) - P(i, C / 3));
        for (int j = 0; j < cells; j++) {
            Vert a{P(i, j), N(i, j), {vu[size_t(j)], v0}}, b{P(i + 1, j), N(i + 1, j), {vu[size_t(j)], v1}};
            Vert c{P(i + 1, j + 1), N(i + 1, j + 1), {vu[size_t(j + 1)], v1}}, d{P(i, j + 1), N(i, j + 1), {vu[size_t(j + 1)], v0}};
            s.smooth(a, b, c, m); s.smooth(a, c, d, m);
        }
        v0 = v1;
    }
}

// ---------------------------------------------------------------- outlines and extrusions
static Loop rrect(float hx, float hy, float r, int n = 8) {
    Loop o; r = std::min({r, hx * .999f, hy * .999f});
    const float cx[4] = {hx - r, -hx + r, -hx + r, hx - r}, cy[4] = {hy - r, hy - r, -hy + r, -hy + r};
    for (int q = 0; q < 4; q++) for (int i = 0; i <= n; i++) {
        float a = (q + float(i) / n) * PI / 2;
        o.push_back({cx[q] + r * std::cos(a), cy[q] + r * std::sin(a)});
    }
    return o;
}
static Loop circle(float r, int n) {
    Loop o; for (int i = 0; i < n; i++) o.push_back({r * std::cos(TAU * i / n), r * std::sin(TAU * i / n)});
    return o;
}
static Loop mirrored(Loop o) { for (P2& p : o) p.x = -p.x; std::reverse(o.begin(), o.end()); return o; }
static Loop smoothLoop(const Loop& c, int sub) {
    std::vector<V> q; for (P2 p : c) q.push_back({p.x, p.y, 0});
    Loop o; for (V p : spline(q, sub, true)) o.push_back({p.x, p.y});
    return o;
}
static P2 edgeNormal(const Loop& o, int i) {
    const int n = int(o.size()); P2 a = o[size_t((i % n + n) % n)], b = o[size_t(((i + 1) % n + n) % n)];
    float x = b.y - a.y, y = a.x - b.x, l = std::hypot(x, y);
    return l > 1e-9f ? P2{x / l, y / l} : P2{0, 0};
}
static P2 mitre(const Loop& o, int i) {
    P2 a = edgeNormal(o, i - 1), b = edgeNormal(o, i);
    if (a.x == 0 && a.y == 0) a = edgeNormal(o, i - 2);
    if (b.x == 0 && b.y == 0) b = edgeNormal(o, i + 1);
    float x = a.x + b.x, y = a.y + b.y, l2 = x * x + y * y;
    if (l2 < 1e-6f) return a;
    float k = std::min(2 / l2, 1.6f / std::sqrt(l2));
    return {x * k, y * k};
}
static Loop offset(const Loop& o, float d) {
    Loop r; for (int i = 0; i < int(o.size()); i++) { P2 m = mitre(o, i); r.push_back({o[size_t(i)].x + m.x * d, o[size_t(i)].y + m.y * d}); }
    return r;
}
// Ear clipping; UVs are metres in the frame plane.
static void fill(Scene& s, const Frame& f, const Loop& o, float z, bool up, int m) {
    std::vector<int> id; for (int i = 0; i < int(o.size()); i++) id.push_back(i);
    V n = up ? f.z : -f.z;
    auto area = [](P2 a, P2 b, P2 c) { return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x); };
    auto vert = [&](int i) { P2 p = o[size_t(i)]; return Vert{f.p(p.x, p.y, z), n, {p.x, p.y}}; };
    size_t k = 0, stuck = 0;
    while (id.size() > 3 && stuck <= id.size()) {
        size_t c = id.size(), i0 = (k + c - 1) % c, i1 = k % c, i2 = (k + 1) % c;
        P2 a = o[size_t(id[i0])], b = o[size_t(id[i1])], d = o[size_t(id[i2])];
        float A = area(a, b, d); bool ear = A > 1e-12f, flat = std::abs(A) <= 1e-12f;
        if (ear) for (int q : id) {
            if (q == id[i0] || q == id[i1] || q == id[i2]) continue;
            P2 p = o[size_t(q)];
            if (area(a, b, p) >= -1e-12f && area(b, d, p) >= -1e-12f && area(d, a, p) >= -1e-12f) { ear = false; break; }
        }
        if (ear || flat) {
            if (ear) s.smooth(vert(id[i0]), vert(id[i1]), vert(id[i2]), m);
            id.erase(id.begin() + long(i1)); stuck = 0; k = i1 % id.size() + 1;   // step on for better shapes
        } else { k++; stuck++; }
    }
    // A tight corner can fold the inset outline over itself. Take the flattest corner each time so the face still closes.
    while (id.size() > 3) {
        const size_t c = id.size(); size_t best = 0; float least = 1e9f;
        for (size_t i = 0; i < c; i++) { const float A = std::abs(area(o[size_t(id[(i + c - 1) % c])], o[size_t(id[i])], o[size_t(id[(i + 1) % c])])); if (A < least) { least = A; best = i; } }
        const int i0 = id[(best + c - 1) % c], i1 = id[best], i2 = id[(best + 1) % c];
        if (area(o[size_t(i0)], o[size_t(i1)], o[size_t(i2)]) > 1e-12f) s.smooth(vert(i0), vert(i1), vert(i2), m);
        id.erase(id.begin() + long(best));
    }
    if (id.size() == 3) s.smooth(vert(id[0]), vert(id[1]), vert(id[2]), m);
}
struct PP { float off, z, no, nz; };   // offset from the outline, height, normal components
static void band(Scene& s, const Frame& f, const Loop& o, const std::vector<PP>& prof, int m, float crease = .82f) {
    const int n = int(o.size()); float u = 0;
    std::vector<P2> mit; for (int i = 0; i < n; i++) mit.push_back(mitre(o, i));
    for (int i = 0; i < n; i++) {
        int j = (i + 1) % n; P2 e = edgeNormal(o, i), a = edgeNormal(o, i - 1), b = edgeNormal(o, j);
        if (e.x == 0 && e.y == 0) continue;
        auto blend = [&](P2 q) {
            if (q.x * e.x + q.y * e.y < crease) return e;
            float x = q.x + e.x, y = q.y + e.y, l = std::hypot(x, y); return P2{x / l, y / l};
        };
        P2 na = blend(a), nb = blend(b), pa = o[size_t(i)], pb = o[size_t(j)];
        float u1 = u + std::hypot(pb.x - pa.x, pb.y - pa.y), v = 0;
        for (size_t k = 0; k + 1 < prof.size(); k++) {
            PP p = prof[k], q = prof[k + 1]; float v1 = v + std::hypot(q.off - p.off, q.z - p.z);
            if (v1 - v < 1e-8f) continue;
            auto mk = [&](P2 at, P2 mi, P2 nn, PP w, float uu, float vv) {
                return Vert{f.p(at.x + mi.x * w.off, at.y + mi.y * w.off, w.z), unit(f.d(nn.x * w.no, nn.y * w.no, w.nz)), {uu, vv}};
            };
            P2 ma = mit[size_t(i)], mb = mit[size_t(j)];
            Vert A = mk(pa, ma, na, p, u, v), B = mk(pb, mb, nb, p, u1, v), C = mk(pb, mb, nb, q, u1, v1), D = mk(pa, ma, na, q, u, v1);
            s.smooth(A, B, C, m); s.smooth(A, C, D, m); v = v1;
        }
        u = u1;
    }
}
static void arcProfile(std::vector<PP>& p, float co, float cz, float r, float a0, float a1, int n) {
    for (int i = 0; i <= n; i++) { float a = a0 + (a1 - a0) * i / n; p.push_back({co + r * std::cos(a), cz + r * std::sin(a), std::cos(a), std::sin(a)}); }
}
// Solid plate with rounded top and bottom edges.
static void slab(Scene& s, const Frame& f, const Loop& o, float z0, float z1, float r, int m, int seg = 4) {
    r = std::min(r, (z1 - z0) * .49f);
    std::vector<PP> p; arcProfile(p, -r, z0 + r, r, -PI / 2, 0, seg); arcProfile(p, -r, z1 - r, r, 0, PI / 2, seg);
    band(s, f, o, p, m);
    Loop in = offset(o, -r); fill(s, f, in, z1, true, m); fill(s, f, in, z0, false, m);
}
// Raised frame of constant width.
static void ring(Scene& s, const Frame& f, const Loop& o, float w, float z0, float z1, float r, int m, int seg = 4) {
    r = std::min({r, w * .49f, z1 - z0});
    std::vector<PP> p{{0, z0, 1, 0}}; arcProfile(p, -r, z1 - r, r, 0, PI / 2, seg);
    arcProfile(p, -w + r, z1 - r, r, PI / 2, PI, seg); p.push_back({-w, z0, -1, 0});
    band(s, f, o, p, m);
}
// Surface of revolution about f.z. Profile (radius, z) runs from the bottom edge up and in to the axis.
static void lathe(Scene& s, const Frame& f, const Loop& prof, int m, int seg = 40, float crease = .78f) {
    const int K = int(prof.size()) - 1;
    auto nrm = [&](int k) { float x = prof[size_t(k + 1)].y - prof[size_t(k)].y, y = prof[size_t(k)].x - prof[size_t(k + 1)].x, l = std::hypot(x, y); return P2{x / l, y / l}; };
    float v = 0;
    for (int k = 0; k < K; k++) {
        P2 e = nrm(k), a = e, b = e, p = prof[size_t(k)], q = prof[size_t(k + 1)];
        auto blend = [&](P2 o) { if (o.x * e.x + o.y * e.y < crease) return e; float x = o.x + e.x, y = o.y + e.y, l = std::hypot(x, y); return P2{x / l, y / l}; };
        if (k) a = blend(nrm(k - 1));
        if (k + 1 < K) b = blend(nrm(k + 1));
        float v1 = v + std::hypot(q.x - p.x, q.y - p.y);
        for (int i = 0; i < seg; i++) {
            float t0 = TAU * i / seg, t1 = TAU * ((i + 1) % seg) / seg, r = std::max(p.x, q.x);
            auto mk = [&](P2 w, P2 n, float t, float u, float vv) { float c = std::cos(t), d = std::sin(t); return Vert{f.p(w.x * c, w.x * d, w.y), unit(f.d(n.x * c, n.x * d, n.y)), {u, vv}}; };
            float u0 = r * TAU * i / seg, u1 = r * TAU * (i + 1) / seg;
            Vert A = mk(p, a, t0, u0, v), B = mk(p, a, t1, u1, v), C = mk(q, b, t1, u1, v1), D = mk(q, b, t0, u0, v1);
            s.smooth(A, B, C, m); s.smooth(A, C, D, m);
        }
        v = v1;
    }
}

// ---------------------------------------------------------------- stroke typeface
// Original single-weight engineering face. Centrelines live in a unit-height box.
struct Glyph { std::vector<Loop> strokes; std::vector<char> closed; float w = .52f; };
static Glyph parse(const char* src, float w) {
    Glyph g; g.w = w; const char* c = src; auto num = [&] { char* e; float v = std::strtof(c, &e); c = e; return v; };
    while (*c) {
        char k = *c++;
        if (k == 'M') { float x = num(), y = num(); g.strokes.push_back({{x, y}}); g.closed.push_back(0); }
        else if (k == 'L') { float x = num(), y = num(); g.strokes.back().push_back({x, y}); }
        else if (k == 'A') {
            float cx = num(), cy = num(), rx = num(), ry = num(), a = num() * PI / 180, b = num() * PI / 180;
            if (g.strokes.empty() || g.closed.back() == 2) { g.strokes.push_back({}); g.closed.push_back(0); }
            int n = std::max(3, int(std::ceil(std::abs(b - a) / (PI / 14))));
            for (int i = 0; i <= n; i++) {
                float t = a + (b - a) * i / n; P2 p{cx + rx * std::cos(t), cy + ry * std::sin(t)};
                Loop& l = g.strokes.back();
                if (l.empty() || std::hypot(l.back().x - p.x, l.back().y - p.y) > 1e-3f) l.push_back(p);
            }
        }
        else if (k == 'O') { g.strokes.push_back({}); g.closed.push_back(0); }   // start a stroke at the next arc
        else if (k == 'Z') { g.closed.back() = 1; Loop& l = g.strokes.back(); if (std::hypot(l.back().x - l[0].x, l.back().y - l[0].y) < 1e-3f) l.pop_back(); }
    }
    return g;
}
static const Glyph& glyph(char c) {
    static const std::array<Glyph, 128> all = [] {
        std::array<Glyph, 128> g; for (Glyph& q : g) q.w = .30f;
        auto def = [&](char k, const char* p, float w = .52f) { g[size_t(k)] = parse(p, w); };
        const char* o = "O A.26 .26 .26 .26 180 360 A.26 .74 .26 .26 0 180 Z";
        def('0', o); def('O', o);
        def('1', "M0 .78 L.2 1 L.2 0", .2f);
        def('2', "O A.25 .74 .25 .26 172 -34 L0 0 L.5 0", .5f);
        def('3', "O A.25 .755 .235 .245 160 -90 L.13 .51 M.25 .51 A.25 .255 .255 .255 90 -160", .505f);
        def('4', "M.38 0 L.38 1 L0 .28 L.53 .28", .53f);
        def('5', "M.46 1 L.06 1 L.03 .53 A.24 .32 .26 .32 138 -150", .5f);
        def('6', "O A.26 .74 .26 .26 22 180 L0 .3 A.26 .29 .26 .29 180 540");
        def('7', "M0 1 L.5 1 L.15 0", .5f);
        def('8', "O A.26 .765 .22 .235 -90 270 Z O A.26 .265 .26 .265 90 450 Z");
        def('9', "O A.26 .26 .26 .26 202 360 L.52 .7 A.26 .71 .26 .29 0 360");
        def('A', "M0 0 L.28 1 L.56 0 M.085 .3 L.475 .3", .56f);
        def('B', "M.27 .53 L0 .53 M0 0 L0 1 L.26 1 A.26 .765 .23 .235 90 -90 M.27 .53 A.27 .265 .25 .265 90 -90 L0 0");
        def('C', "O A.26 .74 .26 .26 8 180 L0 .26 A.26 .26 .26 .26 180 352");
        def('D', "M0 0 L0 1 L.24 1 A.24 .72 .28 .28 90 0 L.52 .28 A.24 .28 .28 .28 0 -90 Z");
        def('E', "M.47 1 L0 1 L0 0 L.47 0 M0 .52 L.41 .52", .47f);
        def('F', "M.47 1 L0 1 L0 0 M0 .5 L.41 .5", .47f);
        def('G', "O A.26 .74 .26 .26 8 180 L0 .26 A.26 .26 .26 .26 180 360 L.52 .46 L.29 .46");
        def('H', "M0 0 L0 1 M.52 0 L.52 1 M0 .52 L.52 .52");
        def('I', "M0 0 L0 1", 0);
        def('J', "M.4 1 L.4 .22 A.2 .22 .2 .22 0 -165", .4f);
        def('K', "M0 0 L0 1 M.5 1 L.02 .42 M.17 .6 L.52 0");
        def('L', "M0 1 L0 0 L.45 0", .45f);
        def('M', "M0 0 L0 1 L.33 .28 L.66 1 L.66 0", .66f);
        def('N', "M0 0 L0 1 L.52 0 L.52 1");
        def('P', "M0 0 L0 1 L.26 1 A.26 .74 .26 .26 90 -90 L0 .48");
        def('Q', "O A.26 .26 .26 .26 180 360 A.26 .74 .26 .26 0 180 Z M.32 .22 L.54 -.05", .54f);
        def('R', "M0 0 L0 1 L.26 1 A.26 .74 .26 .26 90 -90 L0 .48 M.28 .48 L.52 0");
        def('S', "O A.255 .755 .245 .245 14 270 A.255 .255 .255 .255 90 -166", .51f);
        def('T', "M0 1 L.54 1 M.27 1 L.27 0", .54f);
        def('U', "M0 1 L0 .26 A.26 .26 .26 .26 180 360 L.52 1");
        def('V', "M0 1 L.28 0 L.56 1", .56f);
        def('W', "M0 1 L.2 0 L.42 .82 L.64 0 L.84 1", .84f);
        def('X', "M0 0 L.54 1 M0 1 L.54 0", .54f);
        def('Y', "M0 1 L.28 .46 L.56 1 M.28 .46 L.28 0", .56f);
        def('Z', "M0 1 L.5 1 L0 0 L.5 0", .5f);
        def('-', "M.02 .48 L.34 .48", .36f); def('+', "M0 .48 L.42 .48 M.21 .27 L.21 .69", .42f);
        def('/', "M0 0 L.36 1", .36f); def('.', "M0 0 L.002 0", 0); def(':', "M0 .2 L.002 .2 M0 .76 L.002 .76", 0);
        def('%', "O A.1 .82 .1 .16 0 360 Z M.03 0 L.53 1 O A.46 .18 .1 .16 0 360 Z", .56f);
        def('>', "M0 .86 L.4 .5 L0 .14", .4f); def('<', "M.4 .86 L0 .5 L.4 .14", .4f);
        return g;
    }();
    unsigned k = (unsigned char)c; if (k >= 'a' && k <= 'z') k -= 32;
    return all[k < 128 ? k : ' '];
}
// Draws one glyph with its left edge at x. map(x,y) returns the surface point and normal.
template <class F> static void drawGlyph(Scene& s, char c, float x, float y, float h, float w, int m, const F& map, float step = 1e9f) {
    const Glyph& g = glyph(c); const float k = h - w, r = w / 2;
    auto emit = [&](P2 a, P2 b, P2 d) {
        auto v = [&](P2 p) { Vert q = map(x + r + p.x, y + r + p.y); q.uv = {p.x, p.y}; return q; };
        s.smooth(v(a), v(b), v(d), m);
    };
    for (size_t q = 0; q < g.strokes.size(); q++) {
        Loop p; const Loop& src = g.strokes[q]; const bool shut = g.closed[q] == 1; const size_t cnt = src.size();
        for (size_t i = 0; i < cnt + (shut ? 1 : 0); i++) {
            P2 a{src[i % cnt].x * k, src[i % cnt].y * k};
            if (!p.empty()) {
                P2 b = p.back(); int n = std::min(64, int(std::hypot(a.x - b.x, a.y - b.y) / step));
                for (int j = 1; j <= n; j++) { float t = float(j) / (n + 1); p.push_back({b.x + (a.x - b.x) * t, b.y + (a.y - b.y) * t}); }
            }
            p.push_back(a);
        }
        const int N = int(p.size());
        auto dir = [&](int i) { P2 a = p[size_t(i)], b = p[size_t(i + 1)]; float dx = b.x - a.x, dy = b.y - a.y, l = std::max(1e-9f, std::hypot(dx, dy)); return P2{dx / l, dy / l}; };
        for (int i = 0; i + 1 < N; i++) {
            P2 d = dir(i), a = p[size_t(i)], b = p[size_t(i + 1)], na{-d.y * r, d.x * r}, nb = na;
            auto join = [&](P2 e, P2 at, P2& n, bool disc) {
                float cosv = d.x * e.x + d.y * e.y;
                if (cosv > -.25f) {
                    float mx = -(d.y + e.y), my = d.x + e.x, l2 = mx * mx + my * my; n = {mx * 2 * r / l2, my * 2 * r / l2};
                } else if (disc) for (int j = 0; j < 14; j++) {
                    float t = TAU * j / 14, u = TAU * (j + 1) / 14;
                    emit(at, {at.x + r * std::cos(t), at.y + r * std::sin(t)}, {at.x + r * std::cos(u), at.y + r * std::sin(u)});
                }
            };
            if (i > 0) join(dir(i - 1), a, na, true); else if (shut) join(dir(N - 2), a, na, true); else { a.x -= d.x * r; a.y -= d.y * r; }
            if (i + 2 < N) join(dir(i + 1), b, nb, false); else if (shut) join(dir(0), b, nb, false); else { b.x += d.x * r; b.y += d.y * r; }
            P2 a0{a.x - na.x, a.y - na.y}, a1{a.x + na.x, a.y + na.y}, b0{b.x - nb.x, b.y - nb.y}, b1{b.x + nb.x, b.y + nb.y};
            emit(a0, b0, b1); emit(a0, b1, a1);
        }
    }
}
static float glyphWidth(char c, float h, float w) { return glyph(c).w * (h - w) + w; }
static float textWidth(const std::string& t, float h, float w, float track = .17f) {
    float x = 0; for (char c : t) x += (c == ' ' ? .34f * h : glyphWidth(c, h, w) + track * h);
    return t.empty() ? 0 : x - track * h;
}
// align: -1 left, 0 centre, 1 right. (x,y) is on the text's vertical centre.
template <class F> static void text(Scene& s, const std::string& t, float x, float y, float h, float weight, int align, int m, const F& map, float step = 1e9f, float track = .17f) {
    const float w = weight * h; x -= textWidth(t, h, w, track) * (align + 1) * .5f;
    for (char c : t) {
        if (c == ' ') { x += .34f * h; continue; }
        drawGlyph(s, c, x, y - h / 2, h, w, m, map, step); x += glyphWidth(c, h, w) + track * h;
    }
}
struct Flat { Frame f; float z; Vert operator()(float x, float y) const { return {f.p(x, y, z), f.z, {x, y}}; } };

// ---------------------------------------------------------------- materials
struct Mats {
    int first;
    // static, car-local detail
    int carbon, carbonMatte, silver, teal, black, foam, foamSide, strap, titanium, steel, alu, rubber, plastic, mirror,
        white, tealPrint, red, yellow, orange, wireRed, wireBlue, wireGrey, voidBlack, seatShell, label;
    // wheel, UV-locked detail (tex = -2)
    int wCarbon, wBack, wGrip, wGripSeam, wBezel, wTitanium, wAlu, wPlastic, wWhite, wInk, wGrey, wTag, wBronze;
    int cap[9];     // red green yellow blue white orange cyan black purple
    int print[10];  // orange purple blue yellow mint pink light-blue white red dark-green
    int roll[6];    // anodised red blue orange gold silver green
    // display and lights
    int lcd, lcdNavy, lcdGrid, lcdWhite, lcdDim, lcdPale, lcdCyan, lcdGreen, lcdMint, lcdPurple, lcdDull, ledOff, ledRed, ledBlue;
    int dash;
    int haloBlack, haloWeave, haloInner, mirrorTeal, dashTrim, glass; std::array<int, 10> fade;   // fade: silver to black on the halo post
    int last;
};
constexpr float LCD_LEVEL = 1.0f;   // levels set against the replay through the onboard camera's tone curve
static Mats materials(Scene& s) {
    Mats m{}; const V K{1, 1, 1};
    m.first = m.carbon = s.mat(rgb(0x2b2d30), .24f, .18f, CARBON, .70f);
    m.carbonMatte = s.mat(rgb(0x101113), .60f, 0, PLAIN);   // the replay shows no weave on the tub sides
    m.silver = s.mat({.56f, .585f, .60f}, .25f, .92f, PAINT, 1);   // same paint as the bodywork
    m.teal = s.mat(rgb(0x00a399), .25f, .56f, PAINT, .93f);
    m.black = s.mat(rgb(0x17191b), .30f, .1f, PAINT, .75f);
    m.foam = s.mat(rgb(0x2e3135), .88f, 0, FABRIC);
    m.foamSide = s.mat(rgb(0x1b1d1f), .70f, 0, RUBBER);
    m.strap = s.mat(rgb(0x5a6066), .80f, 0, FABRIC);
    m.titanium = s.mat(rgb(0x9a948c), .30f, 1, STEEL);
    m.steel = s.mat(rgb(0xc4c8cb), .20f, 1, STEEL);
    m.alu = s.mat(rgb(0xa9aeb3), .34f, 1, STEEL);
    m.rubber = s.mat(rgb(0x141516), .74f, 0, RUBBER);
    m.plastic = s.mat(rgb(0x1d1f22), .45f, 0, PLAIN);
    m.mirror = s.mat({.92f, .93f, .94f}, .02f, 1, STEEL);
    m.white = s.mat(rgb(0xe9ecee), .42f);
    m.tealPrint = s.mat(rgb(0x0f8f94), .40f);
    m.red = s.mat(rgb(0xc3141c), .34f, 0, PLAIN, .5f);
    m.yellow = s.mat(rgb(0xf0c20e), .40f);
    m.orange = s.mat(rgb(0xe8650c), .42f);
    m.wireRed = s.mat(rgb(0x8d1b1b), .5f); m.wireBlue = s.mat(rgb(0x1d4f86), .5f); m.wireGrey = s.mat(rgb(0x4b5056), .62f, 0, FABRIC);
    m.voidBlack = s.mat({.004f, .004f, .005f}, .95f);
    m.seatShell = s.mat(rgb(0x2a2c2f), .32f, .15f, CARBON, .45f);
    m.label = s.mat(rgb(0xd9dcdc), .55f);
    auto w = [&](unsigned c, float r, float me, int fin, float coat = 0) { return s.mat(rgb(c), r, me, fin, coat, {}, -2); };
    m.wCarbon = w(0x101113, .52f, 0, PLAIN, .06f); m.wBack = w(0x0e0f10, .60f, 0, PLAIN);   // nor on the wheel
    m.wGrip = w(0x353a40, .70f, 0, RUBBER); m.wGripSeam = w(0x2b2f34, .66f, 0, RUBBER);
    m.wBezel = w(0x101113, .36f, .1f, PLAIN, .2f); m.wTitanium = w(0x9a948c, .28f, 1, STEEL); m.wAlu = w(0x3a3e43, .32f, .9f, STEEL);
    m.wPlastic = w(0x17181a, .46f, 0, PLAIN); m.wWhite = w(0xeef0f1, .42f, 0, PLAIN); m.wInk = w(0x0b0c0d, .50f, 0, PLAIN); m.wGrey = w(0x8b9197, .46f, 0, PLAIN); m.wTag = w(0x86ace6, .46f, 0, PLAIN); m.wBronze = w(0x5d4b3d, .34f, .7f, STEEL);
    const unsigned caps[9] = {0x98262b, 0x24663d, 0xa89a56, 0x3f7ea6, 0xc6c9ca, 0x965f4a, 0x3a5a5b, 0x141517, 0x2d273f};
    for (int i = 0; i < 9; i++) m.cap[i] = w(caps[i], .42f, 0, PLAIN, .15f);
    const unsigned prints[10] = {0xef8a34, 0x54309a, 0x2a63b8, 0xf0dc2c, 0x35c9ae, 0xeb93b4, 0x6cc4ea, 0xe8eaea, 0xc8242e, 0x0f6b45};
    for (int i = 0; i < 10; i++) { const V c = rgb(prints[i]), grey = V{1, 1, 1} * (.2126f * c.x + .7152f * c.y + .0722f * c.z); m.print[i] = s.mat(mix(grey, c, .72f) * .80f, .50f, 0, PLAIN, 0, {}, -2); }
    const unsigned rolls[6] = {0x84242b, 0x27507f, 0xa66c2a, 0xa3875a, 0xa9adb0, 0x1f4b38};
    for (int i = 0; i < 6; i++) m.roll[i] = w(rolls[i], .26f, .85f, STEEL);
    auto em = [&](V c, float k) { return s.mat(c * .05f, .4f, 0, PLAIN, 0, c * k); };
    m.lcd = s.mat({.0035f, .004f, .007f}, .10f, 0, PLAIN, .55f, V{.005f, .006f, .016f});
    m.lcdNavy = em({.009f, .013f, .042f}, LCD_LEVEL); m.lcdGrid = em({.30f, .32f, .46f}, LCD_LEVEL * .30f); m.lcdWhite = em({.55f, .78f, 1.10f}, LCD_LEVEL * .62f); m.lcdDim = em({.42f, .50f, .68f}, LCD_LEVEL * .22f);
    m.lcdPale = em({.36f, .70f, .95f}, LCD_LEVEL * .34f); m.lcdCyan = em({.20f, .55f, 1}, LCD_LEVEL * .40f); m.lcdGreen = em({.22f, .72f, .44f}, LCD_LEVEL * .34f); m.lcdMint = em({.03f, .66f, .44f}, LCD_LEVEL * .56f);
    m.lcdPurple = em({.05f, .08f, .92f}, LCD_LEVEL); m.lcdDull = em({.26f, .035f, .09f}, LCD_LEVEL * .45f);
    m.ledOff = s.mat({.20f, .20f, .20f}, .24f, 0, PLAIN, .6f);
    m.ledRed = s.mat({.12f, .006f, .010f}, .2f, 0, PLAIN, .5f, V{1, .05f, .08f} * .10f); m.ledBlue = s.mat({.010f, .016f, .12f}, .2f, 0, PLAIN, .5f, V{.045f, .055f, 1} * .85f);
    m.haloBlack = s.mat(rgb(0x08090a), .24f, 0, PAINT, .55f); m.haloWeave = s.mat(rgb(0x16140f), .54f, 0, CARBON, .08f); m.haloInner = s.mat(rgb(0x08090a), .34f, 0, PAINT, .28f);
    m.dash = s.mat(rgb(0x070809), .46f, 0, PAINT, .15f); m.dashTrim = s.mat(rgb(0x121315), .50f, 0, PLAIN); m.glass = s.mat({.86f, .89f, .93f}, .05f, 1, STEEL); m.mirrorTeal = s.mat(rgb(0x00a399), .22f, .45f, PAINT, .95f);
    for (size_t i = 0; i < m.fade.size(); i++) { const float t = smoothstep(0, 1, (float(i) + .5f) / float(m.fade.size())); m.last = m.fade[i] = s.mat(mix(rgb(0x8f989f), rgb(0x08090a), t), .25f - .01f * t, .85f - .85f * t, PAINT, .95f - .40f * t); }
    return m;
}

// ---------------------------------------------------------------- steering wheel
// Wheel-local axes seen by the driver: x right, y up, z out of the face toward the driver.
// Outline and control positions are scaled from a 2018 studio photograph on the assumption of a
// 95 x 54 mm display. Button order and knob colours follow the team's 2018 control diagram, which
// matches the colours visible in onboard stills of this lap. Rotary positions are not evidenced.
constexpr float LCD_Y = .030f, LCD_Z = .0103f, LCD_HX = .0475f, LCD_HY = .0269f, LED_Y = .0645f, FACE = .0070f;
static Frame wheelFrame(float steer) {
    const float a = wheel_mount::RAKE; const V n{-std::cos(a), 0, std::sin(a)};
    return {wheel_mount::centre(), rot({0, -1, 0}, n, steer), rot({std::sin(a), 0, std::cos(a)}, n, steer), n};
}
static void screw(Scene& s, const Frame& f, float r, int body, int recess) {
    lathe(s, f, {{r, 0}, {r, r * .30f}, {r * .82f, r * .46f}, {0, r * .46f}}, body, 24);
    Loop hex; for (int i = 0; i < 6; i++) hex.push_back({r * .46f * std::cos(TAU * i / 6), r * .46f * std::sin(TAU * i / 6)});
    fill(s, f, hex, r * .46f + .00006f, true, recess);
}
static Frame turned(const Frame& f, float x, float y, float z, float a) {
    return {f.p(x, y, z), f.d(std::cos(a), std::sin(a)), f.d(-std::sin(a), std::cos(a)), f.z};
}
// Printed label: a coloured patch with lettering, or lettering alone when patch < 0.
static void tag(Scene& s, const Frame& f, float w, float h, int patch, const std::string& t, float th, int ink) {
    if (patch >= 0) fill(s, f, rrect(w / 2, h / 2, .0004f, 2), .00010f, true, patch);
    text(s, t, 0, 0, th, .19f, 0, ink, Flat{f, .00022f}, 1e9f, .13f);
}
// Annular sector, angles clockwise from the top.
static void sector(Scene& s, const Frame& f, float r0, float r1, float a0, float a1, float z, int m, int n) {
    auto p = [&](float a, float r) { return f.p(r * std::sin(a), r * std::cos(a), z); };
    for (int i = 0; i < n; i++) { float a = a0 + (a1 - a0) * i / n, b = a0 + (a1 - a0) * (i + 1) / n; s.quad(p(b, r0), p(b, r1), p(a, r1), p(a, r0), m); }
}
static void arcText(Scene& s, const Frame& f, const std::string& t, float R, float centre, float h, int ink) {
    text(s, t, 0, 0, h, .19f, 0, ink, [&](float x, float y) { float a = centre + x / R, r = R + y; return Vert{f.p(r * std::sin(a), r * std::cos(a), .00022f), f.z, {x, y}}; }, .0008f, .15f);
}
static void button(Scene& s, const Mats& m, const Frame& f, int cap, const std::string& name, int ink, float th) {
    const float r = .0063f;
    lathe(s, f, {{r + .0021f, -.0010f}, {r + .0021f, .0012f}, {r + .0015f, .0018f}, {r + .0007f, .0018f}, {r + .0003f, .0013f}, {r + .0003f, -.0008f}}, m.wBezel, 48);
    lathe(s, f, {{r, -.0008f}, {r, .0024f}, {r - .0002f, .0029f}, {r - .0007f, .0032f}, {r * .6f, .0034f}, {0, .0034f}}, m.cap[cap], 48);
    text(s, name, 0, 0, th, .20f, 0, ink, Flat{f, .00352f}, 1e9f, .10f);
}
// Black moulded surround joining a run of buttons.
static void pod(Scene& s, const Mats& m, const Frame& w, const std::vector<P2>& c, float r) {
    for (size_t i = 0; i < c.size(); i++) {
        slab(s, w.at(c[i].x, c[i].y), circle(r, 48), FACE - .0010f, .0084f, .0009f, m.wPlastic, 3);
        if (i + 1 == c.size()) break;
        const P2 a = c[i], b = c[i + 1]; const float dx = b.x - a.x, dy = b.y - a.y;
        slab(s, turned(w, (a.x + b.x) / 2, (a.y + b.y) / 2, 0, std::atan2(dy, dx)), rrect(std::hypot(dx, dy) / 2, r * .86f, .0010f, 2), FACE - .0010f, .00830f, .0008f, m.wPlastic, 3);
    }
}
static void rotary(Scene& s, const Mats& m, const Frame& f, const int (&col)[16], int sel, int knob) {
    const float r = .0094f, in = .0098f, out = .0139f, step = TAU / 16, first = 14 * PI / 180;
    fill(s, f, circle(out + .0004f, 64), .00006f, true, m.wPlastic);
    for (int k = 1; k <= 16; k++) {
        const float a = first + step * k; const int c = col[k - 1];
        sector(s, f, in, out, a - step * .485f, a + step * .485f, .00014f, m.print[c], 4);
        const float R = (in + out) / 2; text(s, std::to_string(k), R * std::sin(a), R * std::cos(a), .0026f, .18f, 0, (c == 1 || c == 2 || c == 8) ? m.wWhite : m.wInk, Flat{f, .00026f}, 1e9f, .11f);
    }
    // Scalloped black knob, coloured top and raised finger blade.
    Loop kn; for (int i = 0; i < 96; i++) { float a = TAU * i / 96; float q = 1 - .085f * std::pow(.5f + .5f * std::cos(8 * a), 3.f); kn.push_back({r * q * std::cos(a), r * q * std::sin(a)}); }
    slab(s, f, kn, .0003f, .0076f, .0011f, m.wPlastic, 4);
    lathe(s, f, {{.0072f, .0074f}, {.0072f, .0080f}, {.0068f, .0083f}, {0, .0083f}}, m.cap[knob], 48);
    const float a = first + step * sel; const Frame t{f.o, f.d(std::sin(a), std::cos(a)), f.d(-std::cos(a), std::sin(a)), f.z};
    slab(s, t, rrect(.0090f, .0031f, .0030f, 8), .0080f, .0094f, .0004f, m.wPlastic, 3);
    slab(s, t, rrect(.0085f, .0025f, .0024f, 8), .0092f, .0112f, .0008f, m.cap[knob], 4);
    slab(s, t.at(.0062f, 0), rrect(.0020f, .00045f, .0003f, 2), .0111f, .0114f, .0001f, knob == 8 ? m.wWhite : m.wInk, 1);
}
// Fluted thumb drum in a window. `a` is the rolling direction; digits read across or along it.
static void roller(Scene& s, const Mats& m, const Frame& w, P2 c, float a, float halfLong, float halfAxis, int mat, const char* digits, bool along) {
    const Frame q = turned(w, c.x, c.y, 0, a);
    ring(s, q, rrect(halfLong + .0016f, halfAxis + .0016f, .0016f, 5), .0015f, FACE - .0010f, .0090f, .0006f, m.wPlastic, 3);
    fill(s, q, rrect(halfLong, halfAxis, .0006f, 3), FACE + .00015f, true, m.wInk);
    const float R = .0108f, cz = .0021f; Loop cog;
    for (int i = 0; i < 140; i++) { float t = TAU * i / 140, v = .5f + .5f * std::cos(14 * t); float rr = R - .0011f * std::pow(v, 5.f); cog.push_back({rr * std::cos(t), rr * std::sin(t)}); }
    slab(s, {q.p(0, 0, cz), q.x, q.z, -q.y}, cog, -halfAxis + .0004f, halfAxis - .0004f, .0004f, mat, 2);
    for (int i = 0; digits[i]; i++) {
        const float t0 = (i - 1) * TAU / 7 * .5f; const char one[2] = {digits[i], 0};
        text(s, one, 0, 0, .0030f, .17f, 0, m.wWhite, [&](float x, float y) {
            const float lng = along ? x : y, ax = along ? y : -x; const float t = (along ? t0 : -t0) + lng / R; const V n = q.x * std::sin(t) + q.z * std::cos(t);
            return Vert{q.p(0, 0, cz) + n * (R + .00012f) + q.y * ax, n, {x, y}}; }, .0008f);
    }
}
static void gripSide(Scene& s, const Mats& m, float side) {   // side +1 = driver's right
    // Centreline and half width follow both edges of the grip in the 2018 studio photograph, scaled from the
    // display; depth is authored. The lower end is open and cut on a slant.
    std::vector<V> c = spline({{side * .1080f, .0650f, -.0010f}, {side * .1145f, .0530f, .0005f}, {side * .1170f, .0430f, .0013f}, {side * .1182f, .0340f, .0020f}, {side * .1213f, .0240f, .0026f}, {side * .1237f, .0100f, .0035f}, {side * .1246f, -.0040f, .0042f},
                               {side * .1250f, -.0180f, .0047f}, {side * .1247f, -.0320f, .0050f}, {side * .1228f, -.0460f, .0050f}, {side * .1193f, -.0590f, .0046f}, {side * .1172f, -.0680f, .0043f}, {side * .1160f, -.0760f, .0040f}}, 14);
    static const std::vector<P2> half{{-.0720f, .0102f}, {-.0600f, .0113f}, {-.0480f, .0119f}, {-.0360f, .0128f}, {-.0240f, .0143f}, {-.0120f, .0155f}, {.0120f, .0160f}, {.0300f, .0161f}, {.0400f, .0157f}, {.0480f, .0132f}, {.0540f, .0100f}, {.0650f, .0092f}};
    constexpr float KEEP = -.060f, END = -.0695f, CUT = .20f, EDGE = .0022f;
    const float squeeze = (END - KEEP) / (c.back().y - KEEP); for (V& p : c) if (p.y < KEEP) p.y = KEEP + (p.y - KEEP) * squeeze;
    const int n = int(c.size()), J = 56; std::vector<Row> g;
    auto row = [&](int i, float k, float push) {
        const V p = c[size_t(i)], t = unit(c[size_t(std::min(i + 1, n - 1))] - c[size_t(std::max(i - 1, 0))]), z = unit(V{0, 0, 1} - t * t.z), x = cross(t, z);
        // Slimmer inside the upper pod and toward the open lower end.
        const float top = smoothstep(.054f, .036f, p.y), low = smoothstep(-.076f, -.040f, p.y);
        const float a = table(half, p.y), b = (.0070f + .0105f * top) * (.80f + .20f * low), q = float(i) / float(n - 1); Row r;
        for (int j = 0; j < J; j++) {
            const float th = TAU * j / J, back = std::max(0.f, -std::sin(th)), fl = 1 - .045f * back * top * low * (.5f + .5f * std::cos(TAU * (q - .5f) * 6.2f));
            const V q2 = x * (a * fl * k * spow(std::cos(th), .88f)) + z * (b * fl * k * spow(std::sin(th), .92f));
            r.push_back(p + q2 + t * (push + CUT * side * q2.x * smoothstep(KEEP, END, p.y)));   // slanted cut
        }
        g.push_back(r);
    };
    row(0, .0005f, 0); for (int i = 0; i < n; i++) row(i, 1, 0);
    for (int e = 1; e <= 4; e++) { float a = PI / 2 * e / 4; row(n - 1, 1 - .17f * (1 - std::cos(a)), EDGE * std::sin(a)); }
    for (float k : {.55f, .20f, .0005f}) row(n - 1, k, EDGE);   // flat end face
    grid(s, g, m.wGrip, true, OUTWARD);
    // The moulding runs on over the outer spoke and meets the grip in open curves, above and below.
    { Loop o; for (P2 q : {P2{.0905f, -.0040f}, P2{.0920f, -.0090f}, P2{.0962f, -.0121f}, P2{.1015f, -.0131f}, P2{.1075f, -.0160f}, P2{.1105f, -.0215f}, P2{.1140f, -.0280f}, P2{.1205f, -.0305f}, P2{.1265f, -.0240f}, P2{.1290f, 0}, P2{.1262f, .0225f}, P2{.1200f, .0300f}, P2{.1115f, .0280f}, P2{.1065f, .0215f}, P2{.1020f, .0150f}, P2{.0967f, .0116f}, P2{.0922f, .0088f}, P2{.0905f, .0040f}}) o.push_back(q);
      o = smoothLoop(o, 5); if (side < 0) o = mirrored(o); slab(s, Frame{}, o, -.0103f, .0080f, .0034f, m.wGrip, 6); }
    // Moulding seam round the outside edge.
    std::vector<V> seam; const int outer = side > 0 ? 0 : J / 2; int pick = outer; if ((g[60][size_t(outer)].x - c[59].x) * side < 0) pick = (outer + J / 2) % J;
    for (int i = 40; i < n - 2; i++) seam.push_back(g[size_t(i)][size_t(pick)] - V{side * .00035f, 0, 0});
    s.tube(seam, .0006f, m.wGripSeam, 8);
}
static Loop mm(const std::vector<P2>& p, float side = 1) {
    Loop o; for (P2 q : p) o.push_back({q.x * .001f, q.y * .001f}); return side < 0 ? mirrored(o) : o;
}
static Loop housing() {
    // Right half from bottom centre to top centre, millimetres. Rounded by subdivision.
    const std::vector<P2> r{{28, -51.4f}, {56.5f, -50.8f}, {70, -48.5f}, {78.5f, -42.5f}, {81.2f, -34}, {80.8f, -20}, {83.0f, -14.0f}, {91, -12.6f}, {106, -12.6f}, {121, -12.0f},
                            {123, 0}, {121, 11.0f}, {106, 11.8f}, {91, 11.8f}, {82, 13.2f}, {79.6f, 20}, {79.5f, 36}, {82.0f, 43.5f}, {89.5f, 46.4f}, {96, 43.5f}, {99.8f, 37.0f}, {104.5f, 32.0f}, {114, 33.0f}, {124.6f, 46.5f},
                            {123.4f, 57.6f}, {121.8f, 66.4f}, {115.0f, 76.0f}, {105.6f, 83.2f}, {96, 85.6f}, {70, 83.4f}, {35, 80}};
    std::vector<P2> o{{0, -51.6f}}; o.insert(o.end(), r.begin(), r.end()); o.push_back({0, 78.5f});
    for (size_t i = r.size(); i-- > 0;) o.push_back({-r[i].x, r[i].y});
    return smoothLoop(mm(o), 6);
}
static Loop bezel() {
    const std::vector<P2> r{{40, -37}, {50.5f, -36.6f}, {53, -33.5f}, {53, 0}, {54, 6.5f}, {60, 9.0f}, {62, 12}, {62, 27}, {60, 30}, {55, 32}, {52.4f, 36}, {48, 38.6f}, {30, 39}};
    std::vector<P2> o{{0, -37}}; o.insert(o.end(), r.begin(), r.end()); o.push_back({0, 39}); for (size_t i = r.size(); i-- > 0;) o.push_back({-r[i].x, r[i].y});
    return smoothLoop(mm(o), 4);
}
// Shift paddle on its own, hinged about |x| = .045, z = -.0515 (agreed with the pilot rig).
constexpr float HINGE_X = .045f, HINGE_Z = -.0515f, PULL = .115f;
static void shiftPaddle(Scene& s, const Mats& m, float side) {
    const Frame w; Loop o = smoothLoop({{.047f, -.008f}, {.070f, -.0098f}, {.096f, -.0092f}, {.1045f, -.0010f}, {.1048f, .020f}, {.1010f, .036f}, {.088f, .0415f}, {.066f, .040f}, {.049f, .030f}, {.0455f, .010f}}, 6);
    if (side < 0) o = mirrored(o);
    slab(s, w, o, -.053f, -.050f, .0011f, m.wCarbon, 3);
    for (float y : {.004f, .026f}) { const Frame back{w.p(side * .050f, y, -.0530f), w.x * -1, w.y, w.z * -1}; screw(s, back, .0031f, m.wTitanium, m.wPlastic); }
}
static void paddleFixed(Scene& s, const Mats& m, float side) {
    const Frame w; Loop o = smoothLoop({{.053f, -.0600f}, {.074f, -.0632f}, {.100f, -.0610f}, {.1095f, -.0525f}, {.1115f, -.0300f}, {.1060f, -.0195f}, {.082f, -.0168f}, {.057f, -.0195f}, {.0503f, -.038f}}, 6);
    if (side < 0) o = mirrored(o);
    slab(s, w, o, -.0540f, -.0510f, .0011f, m.wCarbon, 3);   // clutch paddle
    // Pivot blocks and return springs between the housing and each paddle.
    for (float y : {.004f, .026f}) slab(s, w.at(side * .050f, y), rrect(.0055f, .0052f, .0014f, 4), -.0502f, -.0290f, .0008f, m.wAlu, 3);
    slab(s, w.at(side * .056f, -.0385f), rrect(.0050f, .0060f, .0014f, 4), -.0515f, -.0290f, .0008f, m.wAlu, 3);
    std::vector<V> coil; for (int i = 0; i <= 150; i++) { float t = TAU * 7 * i / 150.f; coil.push_back(w.p(side * .066f + .0027f * std::cos(t), .015f + .0027f * std::sin(t), -.0295f - .0205f * i / 150.f)); }
    s.tube(coil, .00042f, m.wTitanium, 7);
}
static void wheelStatic(Scene& s, const Mats& m) {
    const Frame w; const Loop o = housing();
    slab(s, w, o, -.0095f, FACE, .0030f, m.wCarbon, 6);
    // Rear shell stays inboard of the fingers.
    slab(s, w, smoothLoop(mm({{0, -48}, {50, -47.5f}, {68, -44}, {74, -36}, {75, -10}, {75, 40}, {74, 62}, {66, 74}, {40, 76.6f}, {0, 76.4f}, {-40, 76.6f}, {-66, 74}, {-74, 62}, {-75, 40}, {-75, -10}, {-74, -36}, {-68, -44}, {-50, -47.5f}}), 4), -.0300f, -.0085f, .0050f, m.wBack, 5);
    slab(s, w, smoothLoop(mm({{-46, 50}, {46, 50}, {50, 60}, {47, 74}, {30, 77.0f}, {-30, 77.0f}, {-47, 74}, {-50, 60}}), 5), -.0370f, -.0280f, .0022f, m.wBack, 4);
    slab(s, w, smoothLoop(mm({{-41.5f, -54.5f}, {-36, -58.5f}, {-25, -58.2f}, {-17, -55.2f}, {17, -55.2f}, {25, -58.2f}, {36, -58.5f}, {41.5f, -54.5f}, {40, -46}, {-40, -46}}), 5), -.0270f, -.0180f, .0012f, m.wBack, 4);
    // Broad flat top running well back from the face, as seen from above in the stills. Depth is scaled from the label.
    { const std::vector<P2> q{{45, 58.0f}, {80, 57.0f}, {101, 59.0f}, {110.5f, 67.0f}, {109.4f, 75.4f}, {103.4f, 82.6f}, {95.7f, 85.1f}, {70, 83.0f}, {35, 79.6f}}; std::vector<P2> o2{{0, 58.0f}}; o2.insert(o2.end(), q.begin(), q.end()); o2.push_back({0, 78.4f}); for (size_t i = q.size(); i-- > 0;) o2.push_back({-q[i].x, q[i].y});
      slab(s, w, smoothLoop(mm(o2), 6), -.0395f, -.0085f, .0038f, m.wCarbon, 6); }
    for (float k : {-1.f, 1.f}) { gripSide(s, m, k); paddleFixed(s, m, k); }

    // Raised carbon brow over the display and the rotary bay with its black surround.
    { std::vector<V> brow; for (int i = 0; i <= 80; i++) { float x = -1 + i / 40.f; brow.push_back({.066f * x, .0722f + .0030f * x * x - .0095f * smoothstep(.86f, 1, std::abs(x)), FACE - .0016f}); } s.tube(brow, .0036f, m.wCarbon, 20); }
    { std::vector<V> bay = spline({{-.0565f, -.0500f, 0}, {-.0550f, -.0330f, 0}, {-.0520f, -.0190f, 0}, {-.0440f, -.0125f, 0}, {-.0220f, -.0098f, 0}, {0, -.0092f, 0}, {.0220f, -.0098f, 0}, {.0440f, -.0125f, 0}, {.0520f, -.0190f, 0}, {.0550f, -.0330f, 0}, {.0565f, -.0500f, 0}}, 12);
      for (V& p : bay) p.z = FACE - .0004f;
      s.tube(bay, .0011f, m.wPlastic, 12); }

    // Display bezel, recessed panel and lamp strips.
    const Frame d = w.at(0, LCD_Y);
    slab(s, d, bezel(), FACE - .0010f, .0100f, .0011f, m.wBezel, 4);
    ring(s, d, rrect(.0492f, .0286f, .0022f), .0014f, .0098f, .0112f, .0005f, m.wPlastic, 3);
    fill(s, d, rrect(LCD_HX + .0003f, LCD_HY + .0003f, .0010f, 3), LCD_Z, true, m.lcd);
    slab(s, w.at(0, LED_Y), rrect(.0474f, .0031f, .0030f), .0096f, .0104f, .0003f, m.wPlastic, 2);
    for (float k : {-1.f, 1.f}) {
        slab(s, d.at(k * .0567f, .0195f), rrect(.0030f, .0098f, .0029f), .0096f, .0104f, .0003f, m.wPlastic, 2);
        for (float y : {.013f, .0195f, .026f}) lathe(s, d.at(k * .0567f, y, .0100f), {{.0018f, 0}, {.0018f, .0003f}, {.0015f, .0008f}, {.0008f, .0011f}, {0, .0012f}}, m.ledOff, 24);   // marshalling lamps, unlit
        for (float y : {-1.f, 1.f}) screw(s, d.at(k * .0506f, y < 0 ? -.0340f : .0325f, .0099f), .0011f, m.wTitanium, m.wPlastic);
    }

    // Buttons: cap colours 0 red 1 green 2 yellow 3 blue 4 white 5 orange 6 cyan 7 black 8 purple.
    struct B { float x, y; int c; const char* t; float h; };
    const std::vector<std::vector<B>> groups{
        {{-112.8f, 64.6f, 2, "DRS", .0033f}, {-95.2f, 60.6f, 8, "+10", .0036f}, {-78.8f, 51.6f, 6, "N", .0058f}},
        {{72.2f, 51.2f, 2, "PL", .0046f}, {90.6f, 60.2f, 8, "+1", .0044f}, {109.8f, 64.2f, 5, "PC", .0046f}},
        {{-65.3f, 6.4f, 7, "MARK", .0027f}, {-67.7f, -14, 0, "OK", .0046f}, {-71.4f, -33.4f, 4, "BB-", .0036f}},
        {{64.9f, 5.5f, 3, "RS", .0044f}, {66.9f, -15, 7, "TALK", .0028f}, {69.8f, -33.8f, 4, "BB+", .0036f}}};
    for (const auto& g : groups) {
        std::vector<P2> c; for (const B& b : g) c.push_back({b.x * .001f, b.y * .001f}); pod(s, m, w, c, .0091f);
        for (const B& b : g) button(s, m, w.at(b.x * .001f, b.y * .001f, .0082f), b.c, b.t, (b.c == 2 || b.c == 4 || b.c == 5 || b.c == 6) ? m.wInk : m.wWhite, b.h);
    }
    for (float k : {-1.f, 1.f}) {   // bronze brackets with paired lenses
        slab(s, w, smoothLoop(mm({{82, 72}, {76, 78}, {70, 74}, {67, 67.5f}, {58, 64.5f}, {56.5f, 61.5f}, {63, 58.5f}, {71, 59.5f}, {77, 60}, {83, 66}}, k), 4), FACE - .0008f, .0082f, .0006f, m.wBronze, 3);
        for (P2 p : {P2{.0762f, .0655f}, P2{.0690f, .0628f}}) { lathe(s, w.at(k * p.x, p.y, .0080f), {{.0024f, 0}, {.0024f, .0007f}, {.0018f, .0009f}}, m.wBezel, 28); lathe(s, w.at(k * p.x, p.y, .0082f), {{.0018f, 0}, {.0014f, .0007f}, {0, .0010f}}, m.ledOff, 24); }
    }
    // Thumb rollers and their printed names.
    roller(s, m, w, {-.1127f, .0500f}, -27 * PI / 180, .0098f, .0040f, m.roll[0], "456", true);
    roller(s, m, w, {.1127f, .0500f}, 27 * PI / 180, .0098f, .0040f, m.roll[1], "432", true);
    roller(s, m, w, {-.0732f, .0260f}, PI / 2, .0085f, .0040f, m.roll[2], "123", false);
    roller(s, m, w, {.0734f, .0253f}, PI / 2, .0085f, .0040f, m.roll[3], "456", false);
    roller(s, m, w, {-.0815f, -.0010f}, PI / 2, .0088f, .0037f, m.roll[4], "345", false);
    roller(s, m, w, {.0815f, -.0010f}, PI / 2, .0088f, .0037f, m.roll[5], "234", false);
    const Frame f = w.at(0, 0, FACE);
    tag(s, turned(f, -.1160f, .0435f, 0, -27 * PI / 180), 0, 0, -1, "ENTRY", .0027f, m.wWhite); tag(s, turned(f, .1160f, .0435f, 0, 27 * PI / 180), 0, 0, -1, "MID", .0027f, m.wWhite);
    tag(s, f.at(-.0651f, .0262f), 0, 0, -1, "EB", .0030f, m.wWhite); tag(s, f.at(.0663f, .0375f), 0, 0, -1, "BB+", .0027f, m.wWhite);
    tag(s, turned(f, .0657f, .0255f, 0, PI / 2), 0, 0, -1, "BBAL", .0027f, m.wWhite);
    tag(s, w.at(-.0663f, -.0040f, .0084f), .0104f, .0033f, m.print[7], "HISPD", .0021f, m.wInk); tag(s, w.at(.0657f, -.0045f, .0084f), .0098f, .0033f, m.print[9], "BMIG", .0022f, m.wWhite);

    const int strat[16] = {0, 1, 2, 2, 2, 3, 3, 3, 4, 4, 4, 5, 6, 7, 7, 0}, menu[16] = {8, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 6, 6, 8}, hpp[16] = {4, 4, 4, 1, 8, 4, 4, 4, 4, 4, 4, 4, 3, 8, 8, 4};
    const Frame rs = f.at(-.0376f, -.0325f), rm = f.at(0, -.0307f), rh = f.at(.0363f, -.0322f);
    rotary(s, m, rs, strat, 1, 2); rotary(s, m, rm, menu, 3, 8); rotary(s, m, rh, hpp, 4, 6);
    const float dg = PI / 180;
    sector(s, rs, .0146f, .0181f, -60 * dg, -8 * dg, .00012f, m.print[3], 12); arcText(s, rs, "STRAT", .01635f, -34 * dg, .0025f, m.wInk);
    sector(s, rh, .0146f, .0181f, 14 * dg, 56 * dg, .00012f, m.print[4], 12); arcText(s, rh, "HPP", .01635f, 35 * dg, .0025f, m.wInk);
    const char* names[17] = {"", "DEF", "BITE", "EXIT", "INIT", "RADIO", "TRQ", "CRUZ", "VOL", "REVS", "DASH", "DISP", "BRIG", "IC", "WET", "", ""};
    auto flag = [&](const Frame& c, int k, const char* t, int col, int ink) {
        const float a = 14 * dg + TAU / 16 * k, th = .0018f, wd = textWidth(t, th, th * .19f, .13f) + .0011f, sx = std::sin(a), cy = std::cos(a), R = .0144f; const bool pole = std::abs(sx) < .55f;
        const float x = pole ? R * sx + (sx < 0 ? -.35f : .35f) * wd : R * sx + (sx < 0 ? -.5f : .5f) * wd, y = pole ? (cy < 0 ? -1 : 1) * (R + .0012f) : R * cy; tag(s, c.at(x, y), wd, .0025f, m.print[col], t, th, ink);
    };
    for (int k = 1; k <= 14; k++) flag(rm, k, names[k], k == 1 ? 8 : k == 14 ? 6 : 1, k == 14 ? m.wInk : m.wWhite);
    flag(rh, 13, "SHIFT", 3, m.wInk); flag(rh, 14, "DEF", 8, m.wWhite); flag(rh, 4, "BW", 1, m.wWhite);
    for (float k : {-1.f, 1.f}) for (P2 p : {P2{.0400f, .0765f}, P2{.0920f, .0745f}, P2{.0905f, .0010f}, P2{.0600f, -.0455f}}) screw(s, w.at(k * p.x, p.y, FACE), .0017f, m.wTitanium, m.wPlastic);

    // Identification label on the upper edge, seen from above in the stills. Its text is not legible there.
    { const Frame t{w.p(0, .07865f, -.0186f), w.x, -w.z, w.y}; fill(s, t, rrect(.0071f, .0168f, .0006f, 2), .00010f, true, m.print[2]); fill(s, t, rrect(.0059f, .0156f, .0004f, 2), .00022f, true, m.wTag);
      for (int i = 0; i < 7; i++) { const float y = -.0116f + .0034f * i, r = .0034f - .0012f * (i % 3); s.quad(t.p(-.0034f, y, .00034f), t.p(r, y, .00034f), t.p(r, y + .0014f, .00034f), t.p(-.0034f, y + .0014f, .00034f), m.wGrey); } }

    // Quick release and column, which turn with the wheel.
    const Frame b{{}, V{-1, 0, 0}, {0, 1, 0}, {0, 0, -1}};   // looking at the back, z forward
    lathe(s, b, {{.0330f, .0280f}, {.0330f, .0360f}, {.0318f, .0372f}, {.0290f, .0374f}, {.0290f, .0420f}}, m.wTitanium, 72);
    Loop kn; for (int i = 0; i < 60; i++) { const float t[4] = {.1f, .4f, .6f, .9f}, q[4] = {.968f, 1, 1, .968f}; for (int j = 0; j < 4; j++) { float a = TAU * (i + t[j]) / 60; kn.push_back({.0312f * q[j] * std::cos(a), .0312f * q[j] * std::sin(a)}); } }
    slab(s, b, kn, .0410f, .0600f, .0004f, m.wAlu, 3);
    lathe(s, b, {{.0268f, .0590f}, {.0268f, .0640f}, {.0252f, .0656f}, {.0205f, .0660f}, {.0205f, .0790f}, {.0190f, .0805f}, {.0135f, .0810f}, {.0135f, .0930f}, {0, .0930f}}, m.wTitanium, 60);   // the stub ends inside the fixed bearing housing
    for (int i = 0; i < 24; i++) { float a = TAU * i / 24; s.obox(b.p(.0205f * std::cos(a), .0205f * std::sin(a), .0725f), b.d(std::cos(a), std::sin(a)) * .0011f, b.d(-std::sin(a), std::cos(a)) * .0013f, b.z * .0060f, m.wTitanium); }
}

// ---------------------------------------------------------------- live display and lights
// The display follows the two pages seen in the onboard replay: where each figure sits, its size and its colour.
// What the real figures mean is not identified, so none of them is copied. Every figure here is live from the pose,
// which is itself modelled: speed, engine speed, gear, throttle, brake and longitudinal acceleration.
// One pose per exposure gives one set of digits.
// Every possible character sits in its slot; the active one is in front of the panel and the rest
// are behind it. That keeps topology fixed and avoids digits morphing inside a shutter interval.
static float lay(bool on, float k = 0) { return on ? LCD_Z + .00030f + k : LCD_Z - .00090f - k * .3f; }
static void slot(Scene& s, const Frame& d, const char* set, char c0, bool on, float x, float y, float h, float weight, int m, float k = 0) {
    for (const char* c = set; *c; c++) drawGlyph(s, *c, x - glyphWidth(*c, h, weight * h) / 2, y - h / 2, h, weight * h, m, Flat{d, lay(on && *c == c0, k)});
}
// A reading with fixed columns, right edge at x. form: 0 digit, + sign, . or : itself. A blank in v leaves its column empty.
static float columnWidth(char f, float h) { return (f == '0' ? .70f : f == '+' ? .62f : .32f) * h; }
static void reading(Scene& s, const Frame& d, const char* form, const char* v, float x, float y, float h, int m, bool on = true, float k = 0) {
    for (size_t i = std::strlen(form); i-- > 0;) {
        const char own[2] = {form[i], 0}; const float a = columnWidth(form[i], h); x -= a;
        slot(s, d, form[i] == '0' ? "0123456789" : form[i] == '+' ? "+-" : own, v[i], on, x + a / 2, y, h, .165f, m, k);
    }
}
// Shift lamps as {red, blue}, read frame by frame from the replay. They change with the gear, not with engine speed: none in
// seventh, three or four red in sixth and fifth, everything from fourth down, held from 9400 to 11800 rpm. In eighth only the
// two outer blue ones are lit, and only on full throttle. Accelerating in the lower gears is never in view, so it is assumed equal.
static std::pair<int, int> shiftLamps(int gear, bool full) { return gear >= 8 ? std::pair{0, full ? 2 : 0} : gear == 7 || gear < 1 ? std::pair{0, 0} : gear == 6 ? std::pair{3, 0} : gear == 5 ? std::pair{4, 0} : std::pair{5, 5}; }
// Page change, read from replay frames 1299 to 1303 and put on the shared clock. The figures go first, then the mint
// blocks. The panel keeps its glow while it is empty, and the second page follows two frames later.
static const double PAGE_FIGURES = bh::raceTime(1299.5, true), PAGE_BLOCKS = bh::raceTime(1300.5, true), PAGE_NEXT = bh::raceTime(1302.5, true);
static void wheelLive(Scene& s, const Mats& m, const Pose& p) {
    const Frame w, d = w.at(0, LCD_Y);
    const bool one = p.t < PAGE_FIGURES, blocks = p.t < PAGE_BLOCKS, two = p.t >= PAGE_NEXT;
    const float throttle = std::clamp(p.throttle, 0.f, 1.f), brake = std::clamp(p.brake, 0.f, 1.f);
    const bool full = throttle >= .98f, braking = brake > .004f;
    auto rect = [&](float x0, float y0, float x1, float y1, int mat, bool on, float k = 0) { const float z = lay(on, k); s.quad(d.p(x0, y0, z), d.p(x1, y0, z), d.p(x1, y1, z), d.p(x0, y1, z), mat); };
    auto print = [&](const char* v, float x, float y, float h, int mat, bool on, float k = 0) { text(s, v, x, y, h, .165f, 0, mat, Flat{d, lay(on, k)}, 1e9f, .12f); };
    char kmh[16], krpm[16], pedal[16], stop[16], accel[16];
    std::snprintf(kmh, sizeof kmh, "%3ld", std::clamp(std::lround(3.6f * p.speed), 0L, 999L));
    std::snprintf(krpm, sizeof krpm, "%5.2f", double(std::clamp(std::lround(p.rpm / 10), 0L, 9999L)) / 100);
    std::snprintf(pedal, sizeof pedal, "%3ld", std::lround(100 * throttle)); std::snprintf(stop, sizeof stop, "%3ld", std::lround(100 * brake));
    { const long g = std::clamp(std::lround(100 * p.ax / 9.81f), -999L, 999L); std::snprintf(accel, sizeof accel, "%c%.2f", g < 0 ? '-' : ' ', double(std::labs(g)) / 100); }
    const char g = p.gear > 0 ? char('0' + std::min(p.gear, 8)) : p.gear < 0 ? 'R' : 'N';
    // Both pages: gear in the middle and a narrow scale at the right edge with a block that follows engine speed.
    rect(-.0112f, .0040f, .0112f, .0226f, m.lcdNavy, one || two, -.0001f);
    slot(s, d, "N12345678R", g, one || two, 0, .0131f, .0152f, .165f, m.lcdWhite);
    rect(.0424f, -.0262f, .0426f, .0222f, m.lcdGrid, one || two); rect(.0464f, -.0262f, .0466f, .0222f, m.lcdGrid, one || two);
    { const float top = .0218f - .0350f * (1 - std::clamp((p.rpm - 4000) / 8000, 0.f, 1.f)); rect(.0428f, top - .0125f, .0462f, top, m.lcdPale, one || two); }
    // Page one, on the straight: speed, acceleration, and two blocks at full throttle.
    print("KM/H", -.0390f, .0207f, .0034f, m.lcdPale, one); reading(s, d, "000", kmh, -.0190f, .0125f, .0092f, m.lcdCyan, one);
    print("G", 0, -.0032f, .0034f, m.lcdPale, one); reading(s, d, "+0.00", accel, .0128f, -.0120f, .0100f, m.lcdPale, one);
    rect(-.0470f, -.0216f, -.0236f, .0006f, m.lcdMint, blocks && full); rect(.0180f, -.0216f, .0408f, .0006f, m.lcdMint, blocks && full);
    // Page two, for the corners: speed at the left; throttle, acceleration and engine speed in thousands at the right;
    // under the gear a violet tile with one bar per pedal over a box with the brake in percent.
    rect(-.0470f, -.0262f, -.0132f, .0062f, m.lcdNavy, two, -.0001f); rect(-.0470f, -.0262f, -.0468f, .0215f, m.lcdGrid, two);
    print("KM/H", -.0390f, .0222f, .0034f, m.lcdPale, two); reading(s, d, "000", kmh, -.0168f, .0136f, .0080f, m.lcdGreen, two);
    rect(-.0116f, -.0112f, .0112f, .0020f, m.lcdPurple, two);
    { const float x = -.0104f, l = .0204f; rect(x, -.0032f, x + l * std::max(throttle, .01f), -.0016f, m.lcdWhite, two && throttle >= .005f, .0002f); rect(x, -.0076f, x + l * std::max(brake, .01f), -.0060f, m.lcdWhite, two && braking, .0002f); }
    rect(-.0116f, -.0262f, -.0114f, -.0112f, m.lcdGrid, two); rect(.0110f, -.0262f, .0112f, -.0112f, m.lcdGrid, two); rect(-.0116f, -.0264f, .0112f, -.0262f, m.lcdGrid, two);
    reading(s, d, "000", stop, .0045f, -.0160f, .0050f, m.lcdPale, two); print("BRK", 0, -.0226f, .0030f, m.lcdDim, two);
    print("THR", .0205f, .0186f, .0030f, m.lcdDim, two); reading(s, d, "000", pedal, .0398f, .0116f, .0076f, m.lcdPale, two);
    print("G", .0158f, .0010f, .0030f, m.lcdDim, two); reading(s, d, "+0.00", accel, .0398f, .0010f, .0074f, m.lcdGreen, two);
    rect(.0190f, -.0134f, .0398f, -.0088f, m.lcdDull, two && braking);
    print("KRPM", .0166f, -.0152f, .0026f, m.lcdDim, two); reading(s, d, "00.00", krpm, .0398f, -.0212f, .0074f, m.lcdCyan, two);
    const auto [red, blue] = shiftLamps(p.gear, full);
    for (int i = 0; i < 15; i++) {
        const bool on = i >= 10 ? i >= 15 - blue : i >= 5 && i - 5 < red;
        lathe(s, w.at(.0062f * float(i - 7), LED_Y, .0100f), {{.0019f, 0}, {.0019f, .0003f}, {.0016f, .0009f}, {.0009f, .0013f}, {0, .0014f}}, !on ? m.ledOff : i >= 10 ? m.ledBlue : m.ledRed, 24);
    }
}

// ---------------------------------------------------------------- body-fixed parts
// Chassis top at y = 0. Targets from the bodywork module.
static float shoulderLift(float x) { return .128f * smoothstep(-1.58f, -2.04f, x); }
// Inside half-width of the survival cell below the rim, its floor height, and the radius of its lower corners.
// The floor and corners stay at least 8 mm inside the bodywork.
static float cellHalf(float x) {
    return table({{-1.580f, .2720f}, {-1.540f, .2660f}, {-1.500f, .2450f}, {-1.460f, .2170f}, {-1.420f, .1990f}, {-1.320f, .1870f}, {-1.280f, .1765f}, {-1.200f, .1700f}, {-1.120f, .1680f}, {-1.020f, .1580f}, {-.920f, .1480f}}, x);
}
static float cellFloor(float x) { return table({{-1.620f, .1050f}, {-1.520f, .1060f}, {-1.420f, .1120f}, {-1.370f, .1180f}, {-1.320f, .1280f}, {-1.220f, .1580f}, {-1.120f, .1930f}, {-1.020f, .2280f}, {-.920f, .2620f}}, x); }

// Rim of the opening. Half plan from the front centre round the driver's left to the rear centre.
// a is the inner edge of the rim, k the edge of the bodywork (kz its measured height, kd how far the
// bodywork has dropped 6 mm further out), dash = 1 where the black instrument panel hangs from the rim
// and 0 where the side wall does.
struct Station { float ax, ay, az, kx, ky, kz, kd, dash; };
static const std::vector<Station>& stations() {
    static const std::vector<Station> t{
        {-1.2010f, 0, .6385f, -1.1900f, 0, .6359f, .0008f, 1}, {-1.2015f, .0500f, .6384f, -1.1905f, .0500f, .6359f, .0008f, 1}, {-1.2050f, .1000f, .6379f, -1.1950f, .1000f, .6353f, .0008f, 1}, {-1.2140f, .1330f, .6366f, -1.2050f, .1450f, .6333f, .0008f, 1},
        {-1.2280f, .1510f, .6353f, -1.2160f, .1600f, .6322f, .0007f, .78f}, {-1.2480f, .1640f, .6342f, -1.2350f, .1732f, .6309f, .0007f, .35f}, {-1.2800f, .1780f, .6335f, -1.2800f, .1932f, .6296f, .0011f, 0}, {-1.3200f, .1890f, .6350f, -1.3200f, .2012f, .6314f, .0010f, 0},
        {-1.3700f, .1950f, .6398f, -1.3700f, .2080f, .6368f, .0010f, 0}, {-1.4200f, .2000f, .6463f, -1.4200f, .2144f, .6435f, .0010f, 0}, {-1.4600f, .2055f, .6513f, -1.4600f, .2204f, .6485f, .0010f, 0}, {-1.5200f, .2200f, .6566f, -1.5200f, .2364f, .6538f, .0010f, 0},
        {-1.5700f, .2370f, .6590f, -1.5700f, .2536f, .6561f, .0013f, 0}, {-1.6200f, .2540f, .6594f, -1.6200f, .2724f, .6559f, .0018f, 0}, {-1.6800f, .2640f, .6555f, -1.6800f, .3040f, .6472f, .0036f, 0}, {-1.7400f, .2710f, .6500f, -1.7400f, .3300f, .6291f, .0080f, 0},
        {-1.8200f, .2800f, .6450f, -1.8200f, .3352f, .6248f, .0097f, 0}, {-1.9200f, .2830f, .6430f, -1.9200f, .3352f, .6254f, .0094f, 0}, {-2.0200f, .2830f, .6425f, -2.0200f, .3352f, .6244f, .0054f, 0}, {-2.1100f, .2820f, .6425f, -2.1100f, .3345f, .6225f, .0036f, 0},
        {-2.1620f, .2660f, .6425f, -2.1880f, .3140f, .6200f, .0020f, 0}, {-2.1900f, .2290f, .6425f, -2.2230f, .2640f, .6240f, .0010f, 0}, {-2.1980f, .1600f, .6425f, -2.2380f, .1800f, .6220f, .0010f, 0}, {-2.1980f, .0800f, .6425f, -2.2400f, .0900f, .6200f, .0010f, 0}, {-2.1980f, 0, .6425f, -2.2400f, 0, .6200f, .0010f, 0}};
    return t;
}
struct Rim {
    static constexpr int SUB = 10, IN = 13, OUT = 14, SILVER = 3, PANEL = 5;   // inner rows, outer rows, last silver row on the sides, first panel row in front
    std::vector<V> a, k; std::vector<P2> in; std::vector<float> dash, drop; int n = 0;
    Rim() {
        const auto& t = stations(); std::vector<V> pa, pk, pd; const int N = int(t.size());
        auto add = [&](const Station& q, float y) { pa.push_back({q.ax, y * q.ay, q.az}); pk.push_back({q.kx, y * q.ky, q.kz}); pd.push_back({q.dash, q.kd, 0}); };
        for (int i = 0; i < N; i++) add(t[size_t(i)], 1);
        for (int i = N - 2; i > 0; i--) add(t[size_t(i)], -1);
        a = spline(pa, SUB, true); k = spline(pk, SUB, true); for (V v : spline(pd, SUB, true)) { dash.push_back(std::clamp(v.x, 0.f, 1.f)); drop.push_back(std::max(v.y, 0.f)); }
        n = int(a.size()); Loop l; for (V v : a) l.push_back({v.x, v.y});
        for (int i = 0; i < n; i++) { P2 q = mitre(l, i); float d = std::hypot(q.x, q.y); in.push_back({-q.x / d, -q.y / d}); }
    }
    int wrap(int i) const { return (i % n + n) % n; }
    // Inner surface, row j of IN: instrument panel in front, rolled edge and side wall elsewhere.
    V inner(int i, float j) const {
        static const P2 panel[IN] = {{0, 0}, {.0040f, -.0006f}, {.0085f, -.0022f}, {.0105f, -.0045f}, {.0125f, -.0085f}, {.0165f, -.0105f}, {.0300f, -.0185f}, {.0440f, -.0270f}, {.0500f, -.0310f}, {.0525f, -.0345f}, {.0520f, -.0390f}, {.0470f, -.0420f}, {.0360f, -.0440f}};
        static const P2 wall[IN] = {{0, 0}, {.0028f, -.0008f}, {.0055f, -.0035f}, {.0070f, -.0080f}, {.0078f, -.0160f}, {.0080f, -.0230f}, {.0080f, -.0330f}, {.0079f, -.0480f}, {.0076f, -.0650f}, {.0070f, -.0850f}, {.0060f, -.1050f}, {.0050f, -.1220f}, {.0045f, -.1360f}};
        static const float flare[IN] = {0, 0, 0, 0, 0, 0, 0, .18f, .52f, .82f, .96f, 1, 1}, lift[IN] = {1, 1, 1, 1, 1, 1, .7f, .4f, .15f, 0, 0, 0, 0};
        const int q = wrap(i), j0 = std::clamp(int(j), 0, IN - 2); const float f = j - float(j0), w = dash[size_t(q)]; const V p = a[size_t(q)];
        auto row = [&](int r) {
            const float out = p.x > -2.05f && std::abs(p.y) > .05f ? cellHalf(p.x) - .001f - std::abs(p.y) : -.012f;
            const float e = lerp(lerp(wall[r].x, -out, flare[r]), panel[r].x, w), z = lerp(wall[r].y, panel[r].y, w);
            return p + V{in[size_t(q)].x * e, in[size_t(q)].y * e, z + lift[r] * shoulderLift(p.x)};
        };
        return mix(row(j0), row(j0 + 1), f);
    }
    // Outer surface, row j of OUT. Ahead of the head surround it runs flat from the rolled edge into the
    // bodywork; further back it rises over a crown. The last row is tucked just under the bodywork.
    V outer(int i, int j) const {
        const int q = wrap(i); const V p = a[size_t(q)], c0 = k[size_t(q)]; const V d = unit(V{c0.x - p.x, c0.y - p.y, 0}); V e = c0 + d * .006f; e.z -= .0028f + drop[size_t(q)];
        const float t = std::sin(PI / 2 * j / float(OUT - 1)), c = std::pow(std::max(0.f, 1 - std::pow(t, 3.4f)), .55f), hump = .0050f * smoothstep(.012f, .060f, len(c0 - p));
        const V high{p.x + (e.x - p.x) * t, p.y + (e.y - p.y) * t, e.z + (p.z - e.z) * c + hump * 4 * t * (1 - t) + shoulderLift(p.x) * std::pow(std::max(0.f, 1 - std::pow(t, 9.f)), .8f)};
        constexpr int JOIN = OUT - 4; V flat = mix(p, c0 + V{0, 0, .0006f}, std::min(1.f, j / float(JOIN)));
        if (j > JOIN) { const float u = (j - JOIN) / float(OUT - 1 - JOIN); flat = c0 + d * (.006f * u); flat.z += .0006f - drop[size_t(q)] * u - .0026f * u * u; }
        return mix(flat, high, smoothstep(-1.56f, -1.68f, p.x));
    }
    // Column on the front edge at a given y.
    int front(float y) const { int best = 0; float d = 9; for (int i = 0; i < n; i++) if (a[size_t(i)].x > -1.30f && std::abs(a[size_t(i)].y - y) < d) { d = std::abs(a[size_t(i)].y - y); best = i; } return best; }
    // Point and frame on the instrument panel: y across the car, depth measured inward from the rim edge.
    Frame panelAt(float y, float depth) const {
        const int i = front(y); float j = 0; while (j < IN - 5 && std::hypot(inner(i, j).x - a[size_t(i)].x, inner(i, j).y - a[size_t(i)].y) < depth) j += .02f;
        const V p = inner(i, j), t = unit(inner(i + 1, j) - inner(i - 1, j)), u = unit(inner(i, j + .3f) - inner(i, j - .3f)); V z = unit(cross(t, u)); if (z.z < 0) z = -z;
        return {{p.x, y, p.z}, unit(cross(u, z)), u, z};
    }
};
static const Rim& rim() { static const Rim r; return r; }
// Grid whose normals face a given point.
static void gridTo(Scene& s, const std::vector<Row>& g, int m, V to, bool closed = false) {
    float sum = 0;
    for (size_t i = 0; i + 1 < g.size(); i++) for (size_t j = 0; j + 1 < g[0].size(); j++) { V n = cross(g[i + 1][j + 1] - g[i][j], g[i][j + 1] - g[i + 1][j]); sum += dot(n, unit(to - g[i][j])); }
    grid(s, g, m, closed, sum < 0 ? FLIP : AS_IS);
}
static void coaming(Scene& s, const Mats& m) {
    const Rim& r = rim(); const int c = 4 * Rim::SUB; const V above{-1.65f, 0, 1.6f}, middle{-1.62f, 0, .56f};   // c: column where black front meets silver side
    auto rows = [&](int i0, int i1, int j0, int j1, bool inside) { std::vector<Row> g; for (int j = j0; j <= j1; j++) { Row q; for (int i = i0; i <= i1; i++) q.push_back(inside ? r.inner(i, float(j)) : r.outer(i, j)); g.push_back(q); } return g; };
    gridTo(s, rows(-c, c, 0, Rim::OUT - 1, false), m.black, above); gridTo(s, rows(c, r.n - c, 0, Rim::OUT - 1, false), m.silver, above);
    gridTo(s, rows(-c, c, 0, Rim::PANEL, true), m.black, above); gridTo(s, rows(c, r.n - c, 0, Rim::SILVER, true), m.silver, middle);
    gridTo(s, rows(-c, c, Rim::PANEL, 8, true), m.dash, above); gridTo(s, rows(-c, c, 8, Rim::IN - 1, true), m.carbonMatte, middle);
    gridTo(s, rows(c, r.n - c, Rim::SILVER, Rim::IN - 1, true), m.carbonMatte, middle);
    // Bare edge where the painted side panel meets the liner, and along the front lip.
    std::vector<V> e; for (int i = c; i <= r.n - c; i++) { V p = r.inner(i, Rim::SILVER); if (p.x > -1.80f) e.push_back(p); else if (e.size() > 1) { s.tube(e, .0010f, m.alu, 8); e.clear(); } }
    if (e.size() > 1) s.tube(e, .0010f, m.alu, 8);
    e.clear(); for (int i = -c + 2; i <= c - 2; i++) e.push_back(r.outer(i, Rim::OUT - 4) + V{0, 0, .0002f}); s.tube(e, .0007f, m.alu, 8);
    // Raised edge of the panel. It steps back round the fasteners at |y| = .06 and at both corners.
    for (float k : {-1.f, 1.f}) {
        auto edge = [&](float y0, float y1, int n, const std::function<float(float)>& depth) { std::vector<V> l; for (int i = 0; i <= n; i++) { float y = y0 + (y1 - y0) * i / n; Frame f = r.panelAt(k * y, depth(y)); l.push_back(f.p(0, 0, .0004f)); } s.tube(spline(l, 3), .0009f, m.dashTrim, 8); };
        edge(.012f, .072f, 40, [](float y) { return .0195f + .0165f * smoothstep(.040f, .050f, y); });
        edge(.069f, .142f, 48, [](float y) { return .0360f - .0165f * smoothstep(.071f, .081f, y) + .0170f * smoothstep(.126f, .140f, y); });
        const Frame b = r.panelAt(k * .021f, .0390f);   // the two bright bolts beside the centre
        lathe(s, b, {{.0082f, -.0008f}, {.0082f, .0006f}, {.0076f, .0011f}, {.0062f, .0011f}, {.0062f, .0034f}, {.0052f, .0044f}, {0, .0044f}}, m.dashTrim, 40);
        fill(s, b, circle(.0027f, 6), .00446f, true, m.voidBlack);
        for (P2 q : {P2{.060f, .0225f}, P2{.139f, .0230f}, P2{.108f, .0330f}}) screw(s, r.panelAt(k * q.x, q.y), .0044f, m.dashTrim, m.voidBlack);
    }
}
static void tub(Scene& s, const Mats& m) {
    // Side walls and floor of the survival cell, forward to the bulkhead ahead of the shins.
    constexpr float FRONT = -.920f, BACK = -2.235f; const V middle{-1.60f, 0, .42f};
    auto topEdge = [](float x) { return x < -1.28f ? .512f : .512f + (x + 1.28f) / .36f * .058f; };
    std::vector<Row> g; const int NX = 88, C = 14;
    for (int i = 0; i <= NX; i++) {
        const float x = BACK + (FRONT - BACK) * i / NX, W = cellHalf(x), F = cellFloor(x), R = std::min(.100f, W * .62f), T = topEdge(x); Row half;
        for (int j = 0; j <= 10; j++) half.push_back({x, W, T + (F + R - T) * j / 10.f});
        for (int j = 1; j <= C; j++) { const float a = PI / 2 * j / C; half.push_back({x, W - R + R * std::cos(a), F + R - R * std::sin(a)}); }
        for (int j = 1; j <= 8; j++) half.push_back({x, (W - R) * (1 - j / 8.f), F});
        Row r = half; for (size_t j = half.size() - 1; j-- > 0;) r.push_back({half[j].x, -half[j].y, half[j].z});
        g.push_back(r);
    }
    gridTo(s, g, m.carbonMatte, middle);
    // Roof of the footwell, from the underside of the instrument panel to the bulkhead.
    const Rim& r = rim(); const int c = 6 * Rim::SUB; std::vector<Row> roof;
    for (int k = 0; k <= 10; k++) {
        const float t = k / 10.f; Row q;
        for (int i = -c; i <= c; i++) { const V p = r.inner(i, Rim::IN - 1); const float side = float(i) / c, y1 = (cellHalf(FRONT) + .002f) * side; q.push_back({p.x + (FRONT - p.x) * t, p.y + (y1 - p.y) * t + (i == c ? 1 : i == -c ? -1 : 0) * .003f * (1 - t), p.z + (.570f - p.z) * t}); }
        roof.push_back(q);
    }
    gridTo(s, roof, m.carbonMatte, middle);
    { const Row& e = g.back(); const V o{FRONT, 0, .42f}; for (size_t j = 0; j + 1 < e.size(); j++) s.tri(o, e[j + 1], e[j], m.carbonMatte); s.tri(o, e[0], e.back(), m.carbonMatte); }
    // Rear bulkhead behind the seat.
    s.quad({-2.226f, .250f, .130f}, {-2.226f, -.250f, .130f}, {-2.226f, -.268f, .64f}, {-2.226f, .268f, .64f}, m.carbonMatte);
    for (float k : {-1.f, 1.f}) {   // thin elbow pads bonded to the walls
        Frame w{{-1.690f, k * .2720f, .430f}, V{1, 0, 0}, {0, 0, 1}, {0, -k, 0}};
        slab(s, w, rrect(.095f, .050f, .020f), -.002f, .0050f, .0025f, m.foam, 4);
    }
    // Looms along the right wall, kept clear of the driver's elbow. Routing is authored.
    for (int i = 0; i < 4; i++) {
        const float rad = i ? .0032f : .0042f; std::vector<V> l;
        for (int k = 0; k <= 12; k++) { const float t = k / 12.f, x = -1.19f - .66f * t; l.push_back({x, -(cellHalf(x) - rad - .0004f), .492f - .0105f * i - .055f * t * t}); }
        s.tube(spline(l, 6), rad, i == 0 ? m.wireGrey : i == 1 ? m.wireRed : i == 2 ? m.wireBlue : m.rubber, 12);
    }
}
static void seat(Scene& s, const Mats& m) {
    std::vector<V> pr = spline({{-2.118f, 0, .716f}, {-2.114f, 0, .620f}, {-2.106f, 0, .500f}, {-2.092f, 0, .380f}, {-2.036f, 0, .245f}, {-1.925f, 0, .165f}, {-1.780f, 0, .135f}, {-1.620f, 0, .150f}, {-1.470f, 0, .190f}, {-1.360f, 0, .225f}}, 10);
    std::vector<Row> g; const int J = 48;
    for (size_t i = 0; i < pr.size(); i++) {
        V t = unit(pr[std::min(i + 1, pr.size() - 1)] - pr[i ? i - 1 : 0]), n = unit(cross(t, V{0, 1, 0})); if (dot(n, V{1, 0, 1}) < 0) n = -n;
        Row r; for (int j = 0; j <= J; j++) { float v = 2.f * j / J - 1, a = std::abs(v); r.push_back(pr[i] + V{0, .256f * v, 0} + n * (.082f * std::pow(a, 4.f))); }
        g.push_back(r);
    }
    grid(s, g, m.seatShell, false, FLIP);
    for (int e : {0, J}) { std::vector<V> r; for (Row& q : g) r.push_back(q[size_t(e)]); s.tube(r, .0032f, m.rubber, 10); }
    s.tube(g[0], .0032f, m.rubber, 10); s.tube(g.back(), .0032f, m.rubber, 10);
    // Belt slots agreed with the driver module at (-2.10, +-.075, .70).
    for (float k : {-1.f, 1.f}) {
        Frame f{{-2.1130f, k * .075f, .690f}, {0, 1, 0}, unit(V{-.04f, 0, 1}), unit(V{1, 0, .04f})};
        ring(s, f, rrect(.031f, .0085f, .006f, 5), .0032f, -.004f, .0024f, .001f, m.titanium, 3); fill(s, f, rrect(.0285f, .0060f, .004f, 4), .0004f, true, m.voidBlack);
    }
}
static void headrest(Scene& s, const Mats& m) {
    // One removable surround: a thick cushion behind the helmet and a bolster on each side. inner() is the
    // face toward the helmet, outer() the edge against the bodywork; both run from the left tip round the back.
    constexpr float TIP = -1.7000f, IN_Y = .1700f, IN_X = -2.0400f, IN_R = .1050f, OUT_Y = .2690f, OUT_X = -2.2360f, OUT_R = .1400f; constexpr int A = 44, B = 20, C = 12, J = 56;
    auto edge = [&](int i, float y, float x, float r) {
        const int half = A + B + C / 2, q = i <= half ? i : 2 * half - i; const float k = i <= half ? 1.f : -1.f; P2 p;
        if (q <= A) p = {TIP + (x + r - TIP) * q / A, y};
        else if (q <= A + B) { const float a = PI / 2 * (q - A) / B; p = {x + r - r * std::sin(a), y - r + r * std::cos(a)}; }
        else p = {x, (y - r) * (1 - 2.f * (q - A - B) / C)};
        return P2{p.x, k * p.y};
    };
    const int N = 2 * (A + B) + C + 1;
    auto section = [&](int i, float th, float grow) {
        const P2 u = edge(i, IN_Y, IN_X, IN_R), v = edge(i, OUT_Y, OUT_X, OUT_R), c{(u.x + v.x) / 2, (u.y + v.y) / 2}; const float w = std::hypot(v.x - u.x, v.y - u.y) / 2, ox = (v.x - u.x) / (2 * w), oy = (v.y - u.y) / (2 * w);
        const float f = std::clamp((TIP - c.x) / .045f, 0.f, 1.f), tip = std::sqrt(std::max(0.f, 1 - (1 - f) * (1 - f))), front = smoothstep(-2.02f, TIP, c.x);
        const float o = (std::max(.0004f, w * tip) + grow) * spow(std::cos(th), .36f), z = (std::max(.0004f, (.0390f - .0100f * front) * tip) + grow) * spow(std::sin(th), .40f);
        return V{c.x + ox * o, c.y + oy * o, .7650f - .0600f * front + z};
    };
    std::vector<Row> g; for (int i = 0; i < N; i++) { Row r; for (int j = 0; j < J; j++) r.push_back(section(i, TAU * j / J, 0)); g.push_back(r); }
    grid(s, g, m.silver, true, OUTWARD);
    // Joint between the painted shell and the padding on the inner face.
    { std::vector<V> l; for (int i = 6; i < N - 6; i++) l.push_back(section(i, PI - .30f, .0001f)); s.tube(l, .0011f, m.plastic, 8); }
    // Quarter-turn release at each front corner, ringed in red. The regulations ask for clearly marked releases here.
    for (int i : {8, N - 9}) {
        const V p = section(i, PI / 2, 0), u = unit(section(i + 1, PI / 2, 0) - section(i - 1, PI / 2, 0)); V n = unit(cross(u, V{0, 1, 0})); if (n.z < 0) n = -n;
        const Frame f{p, unit(cross(u, n)), u, n};
        lathe(s, f, {{.0100f, -.0020f}, {.0100f, .0006f}, {.0092f, .0012f}, {.0072f, .0012f}}, m.red, 40); lathe(s, f, {{.0072f, .0012f}, {.0068f, .0004f}, {0, .0004f}}, m.titanium, 40);
        s.obox(f.p(0, 0, .0005f), f.x * .0052f, f.y * .0009f, f.z * .0004f, m.voidBlack);
    }
}

// Exposed steering column from the bearing housing forward. It follows the wheel mounting and does not turn; the lower shaft ends at the front bulkhead.
static void cowl(Scene& s, const Mats& m) {
    const Frame w = wheelFrame(0), b{w.o, w.x * -1, w.y, w.z * -1};   // b.z runs forward along the column
    constexpr float JOINT = .1350f; const V j = b.p(0, 0, JOINT), foot{-.922f, 0, .468f}, axis = unit(foot - j);
    // Bearing housing round the turning stub, then the intermediate shaft. The quick release belongs to the wheel.
    lathe(s, b, {{.0142f, .0960f}, {.0142f, .0852f}, {.0150f, .0844f}, {.0232f, .0844f}, {.0245f, .0852f}, {.0252f, .0866f}, {.0252f, .1000f}, {.0245f, .1012f}, {.0155f, .1020f}}, m.black, 56);
    lathe(s, b, {{.0150f, .1020f}, {.0150f, .1160f}, {.0180f, .1172f}, {.0180f, .1212f}, {0, .1220f}}, m.steel, 48);
    // Universal joint: cross, yokes, lower shaft.
    s.sphere(j, {.0125f, .0125f, .0125f}, m.steel, 32, 20);
    for (float k : {-1.f, 1.f}) {
        slab(s, {j + b.x * (k * .0150f), b.z, b.y, cross(b.z, b.y)}, smoothLoop({{-.0150f, -.0085f}, {.0040f, -.0085f}, {.0090f, 0}, {.0040f, .0085f}, {-.0150f, .0085f}}, 5), -.0022f, .0022f, .0008f, m.steel, 3);
        const V u = unit(cross(axis, b.x)); slab(s, {j + u * (k * .0150f), axis, b.x, cross(axis, b.x)}, smoothLoop({{-.0090f, 0}, {-.0040f, -.0085f}, {.0170f, -.0085f}, {.0170f, .0085f}, {-.0040f, .0085f}}, 5), -.0022f, .0022f, .0008f, m.steel, 3);
    }
    s.cyl(j - b.x * .0185f, j + b.x * .0185f, .0042f, m.titanium, 24); { const V u = unit(cross(axis, b.x)); s.cyl(j - u * .0185f, j + u * .0185f, .0042f, m.titanium, 24); }
    s.cyl(j + axis * .0140f, j + axis * .0250f, .0190f, m.steel, 40); s.cyl(j + axis * .0240f, foot, .0140f, m.carbon, 40);
    s.cyl(foot - axis * .0220f, foot, .0260f, m.alu, 40);
    // Leads from the collar into the footwell. Routing is authored.
    for (float k : {-1.f, 1.f}) for (int i = 0; i < 2; i++) {
        const V a = b.p(k * (.0150f + .006f * i), -.0190f, .0940f); s.tube({a - V{0, 0, .002f}, a - V{0, 0, .010f}}, .0048f, m.titanium, 16);
        s.tube(spline({a - V{0, 0, .008f}, a + V{.012f, k * .006f, -.030f}, a + V{.060f, k * (.022f + .01f * i), -.052f}, a + V{.150f, k * (.034f + .012f * i), -.060f}, V{-.925f, k * (.050f + .014f * i), .440f}}, 10), .0030f, i ? m.wireGrey : m.rubber, 12);
    }
}
// ---------------------------------------------------------------- printed marks and painted splits
// Fills one outline from livery_art.h and lays it on a surface. h is the mark height; at() maps metres
// from the pen start to the surface. Horizontal strips with non-zero winding, cut to at most `step`.
static void art(Scene& s, const char* id, float h, const std::function<Vert(float, float)>& at, int m, float step = .004f, float grow = 0) {   // grow: widen a single convex-ish outline by this many metres
    const livery::TypeLine* l = livery::art(id); if (!l) return;
    std::vector<Loop> loops; const char* q = l->path; char c = 'M'; P2 pen{0, 0};
    auto num = [&] { while (*q == ' ' || *q == ',') q++; char* e; const float v = std::strtof(q, &e); q = e; return v; };
    auto pt = [&] { const float x = num(), y = num(); return P2{x, y}; };
    for (;;) {
        while (*q == ' ') q++;
        if (!*q) break;
        if (std::isalpha((unsigned char)*q)) c = *q++;
        if (c == 'Z') continue;
        if (c == 'M') { loops.push_back({}); pen = pt(); loops.back().push_back(pen); c = 'L'; continue; }
        const P2 a = pen; P2 b = pt(), d = c == 'L' ? b : pt(), e = c == 'C' ? pt() : d; pen = c == 'C' ? e : d;
        const int n = c == 'L' ? 1 : 10;
        for (int i = 1; i <= n; i++) {
            const float t = float(i) / n, u = 1 - t; if (c == 'L') { loops.back().push_back(b); break; }
            if (c == 'Q') loops.back().push_back({u * u * a.x + 2 * u * t * b.x + t * t * d.x, u * u * a.y + 2 * u * t * b.y + t * t * d.y});
            else loops.back().push_back({u * u * u * a.x + 3 * u * u * t * b.x + 3 * u * t * t * d.x + t * t * t * e.x, u * u * u * a.y + 3 * u * u * t * b.y + 3 * u * t * t * d.y + t * t * t * e.y});
        }
    }
    if (grow > 0) for (Loop& o : loops) {
        Loop q; for (P2 v : o) if (q.empty() || std::hypot(v.x - q.back().x, v.y - q.back().y) > 1e-4f) q.push_back(v);
        while (q.size() > 3 && std::hypot(q[0].x - q.back().x, q[0].y - q.back().y) < 1e-4f) q.pop_back();
        float area = 0; const size_t n = q.size(); for (size_t i = 0; i < n; i++) area += q[i].x * q[(i + 1) % n].y - q[(i + 1) % n].x * q[i].y;
        const float g = (area > 0 ? 1.f : -1.f) * grow / h; Loop w;
        for (size_t i = 0; i < n; i++) {   // mitred corners, capped so the sharp tip stays short
            const P2 a = q[(i + n - 1) % n], b = q[i], c = q[(i + 1) % n]; const float la = std::hypot(b.x - a.x, b.y - a.y), lc = std::hypot(c.x - b.x, c.y - b.y);
            const P2 na{(b.y - a.y) / la, (a.x - b.x) / la}, nc{(c.y - b.y) / lc, (b.x - c.x) / lc}; const float k = std::max(.45f, 1 + na.x * nc.x + na.y * nc.y); w.push_back({b.x + (na.x + nc.x) * g / k, b.y + (na.y + nc.y) * g / k});
        }
        o = w;
    }
    std::vector<float> lv; for (const Loop& o : loops) for (P2 v : o) lv.push_back(v.y);
    const auto [lo, hi] = std::minmax_element(lv.begin(), lv.end()); const float y0 = *lo, y1 = *hi; const int bands = std::max(1, int((y1 - y0) * h / step)); for (int i = 1; i < bands; i++) lv.push_back(y0 + (y1 - y0) * i / bands);
    std::sort(lv.begin(), lv.end()); lv.erase(std::unique(lv.begin(), lv.end(), [](float a, float b) { return b - a < 2e-4f; }), lv.end());
    struct Cross { float x, a, b; int dir; };
    for (size_t k = 0; k + 1 < lv.size(); k++) {
        const float a = lv[k], b = lv[k + 1], mid = (a + b) / 2; std::vector<Cross> r;
        for (const Loop& o : loops) for (size_t i = 0; i < o.size(); i++) {
            const P2 u = o[i], v = o[(i + 1) % o.size()]; if ((u.y > mid) == (v.y > mid)) continue;
            auto x = [&](float y) { return u.x + (v.x - u.x) * std::clamp((y - u.y) / (v.y - u.y), 0.f, 1.f); }; r.push_back({x(mid), x(a), x(b), v.y > u.y ? 1 : -1});
        }
        std::sort(r.begin(), r.end(), [](const Cross& u, const Cross& v) { return u.x < v.x; }); int w = 0; size_t from = 0;
        for (size_t i = 0; i < r.size(); i++) {
            const int was = w; w += r[i].dir; if (!was && w) { from = i; continue; }
            if (!was || w) continue;
            const Cross &L = r[from], &R = r[i]; const int n = std::max(1, int(std::ceil((R.x - L.x) * h / step)));
            for (int j = 0; j < n; j++) {
                const float t = float(j) / n, u = float(j + 1) / n; auto P = [&](float g, bool top) { return at(h * (top ? L.b + (R.b - L.b) * g : L.a + (R.a - L.a) * g), h * (top ? b : a)); };
                const Vert A = P(t, false), B = P(u, false), C = P(u, true), D = P(t, true); const bool ok = dot(cross(B.p - A.p, C.p - A.p) + cross(C.p - A.p, D.p - A.p), A.n) > 0;
                for (const auto& f : {std::array<Vert, 3>{A, B, C}, std::array<Vert, 3>{A, C, D}}) { if (len(cross(f[1].p - f[0].p, f[2].p - f[0].p)) < 1e-12f) continue; if (ok) s.smooth(f[0], f[1], f[2], m); else s.smooth(f[0], f[2], f[1], m); }
            }
        }
    }
}
// Copies triangles, cutting them where paint(p) changes sign: material a below zero, b above.
static void painted(Scene& s, const std::vector<Tri>& src, const std::function<float(V)>& paint, int a, int b) {
    auto mixed = [](const Vert& u, const Vert& v, float t) { return Vert{mix(u.p, v.p, t), unit(mix(u.n, v.n, t)), {u.uv.u + (v.uv.u - u.uv.u) * t, u.uv.v + (v.uv.v - u.uv.v) * t}}; };
    for (const Tri& t : src) {
        const Vert v[3] = {t.a, t.b, t.c}; const float f[3] = {paint(t.a.p), paint(t.b.p), paint(t.c.p)};
        for (int side = 0; side < 2; side++) {
            std::vector<Vert> o; for (int i = 0; i < 3; i++) { const int j = (i + 1) % 3; const bool in = (f[i] > 0) == (side == 1), next = (f[j] > 0) == (side == 1); if (in) o.push_back(v[i]); if (in != next) o.push_back(mixed(v[i], v[j], f[i] / (f[i] - f[j]))); }
            for (size_t i = 2; i < o.size(); i++) if (len(cross(o[i - 1].p - o[0].p, o[i].p - o[0].p)) > 1e-13f) s.smooth(o[0], o[i - 1], o[i], side ? b : a);
        }
    }
}

// ---------------------------------------------------------------- halo
struct HaloPath {
    static constexpr int SIDES = 72, CREASE = 34, UNDER = 60;   // columns round the section; bare weave from CREASE (innermost line) to UNDER (underside)
    std::vector<V> c, k;   // centre and (outward half-width, half-height, 0)
    HaloPath() {
        const std::vector<V> h{{-1.3250f, 0, .8600f}, {-1.3400f, .0850f, .8560f}, {-1.3820f, .1800f, .8430f}, {-1.4550f, .2550f, .8300f}, {-1.5700f, .3030f, .8200f}, {-1.7200f, .3165f, .8150f}, {-1.8800f, .3175f, .8110f},
                               {-2.0200f, .3170f, .7990f}, {-2.1400f, .3135f, .7680f}, {-2.2200f, .3080f, .7200f}, {-2.2550f, .3030f, .6700f}, {-2.2650f, .3000f, .6100f}};
        const std::vector<V> w{{.0530f, .0405f}, {.0500f, .0395f}, {.0450f, .0375f}, {.0400f, .0360f}, {.0355f, .0350f}, {.0325f, .0340f}, {.0310f, .0340f}, {.0300f, .0340f}, {.0295f, .0340f}, {.0290f, .0345f}, {.0290f, .0355f}, {.0300f, .0370f}};
        std::vector<V> a, b; for (size_t i = h.size(); i-- > 1;) { a.push_back(h[i]); b.push_back(w[i]); }
        for (size_t i = 0; i < h.size(); i++) { a.push_back({h[i].x, -h[i].y, h[i].z}); b.push_back(w[i]); }
        c = spline(a, 14); k = spline(b, 14);
    }
    int n() const { return int(c.size()); }
    // i is a fractional path index, th the angle in the section (0 = outward, PI/2 = up), off a normal offset.
    Vert at(float i, float th, float off = 0) const {
        i = std::clamp(i, 0.f, float(n() - 1)); int a = std::min(int(i), n() - 2); float f = i - a;
        V p = mix(c[size_t(a)], c[size_t(a + 1)], f), q = mix(k[size_t(a)], k[size_t(a + 1)], f);
        V t = mix(unit(c[size_t(std::min(a + 1, n() - 1))] - c[size_t(std::max(a - 1, 0))]), unit(c[size_t(std::min(a + 2, n() - 1))] - c[size_t(a)]), f); t = unit(t);
        V o{p.x + 1.76f, p.y * 1.7f, 0}; if (p.x < -1.76f) o.x *= .12f; o = unit(o - t * dot(o, t)); V b = unit(cross(t, o)); if (b.z < -.05f || (std::abs(b.z) <= .05f && b.x < 0)) b = -b;
        const float e = .80f, cs = std::cos(th), sn = std::sin(th); V r = o * (q.x * spow(cs, e)) + b * (q.y * spow(sn, e)); r += o * (.0085f * smoothstep(-1.47f, -1.36f, p.x) * smoothstep(-.1f, .9f, sn));   // fairing overhang on top of the front
        V nn = unit(o * (spow(cs, 2 - e) / q.x) + b * (spow(sn, 2 - e) / q.y));
        const float a0 = TAU * (CREASE - 1) / SIDES, a1 = TAU * CREASE / SIDES, b0 = TAU * UNDER / SIDES, b1 = TAU * (UNDER + 1) / SIDES;   // the inner lower face sits a little deeper
        off -= .0026f * std::clamp((th - a0) / (a1 - a0), 0.f, 1.f) * std::clamp((b1 - th) / (b1 - b0), 0.f, 1.f);
        return {p + r + nn * off, nn, {}};
    }
    float index(V near, bool left) const { float best = 1e9f; int at = 0; for (int i = 0; i < n(); i++) if ((c[size_t(i)].y >= 0) == left) { float d = len(c[size_t(i)] - near); if (d < best) { best = d; at = i; } } return float(at); }
};
static void halo(Scene& s, const Mats& m) {
    const HaloPath h; const int J = HaloPath::SIDES; std::vector<Row> g;
    for (int i = 0; i < h.n(); i++) { Row r; for (int j = 0; j < J; j++) r.push_back(h.at(float(i), TAU * j / J).p); g.push_back(r); }
    {   // the grid is written row by row, so the legs are its first and last rows
        const size_t first = s.tris.size(), perRow = 2 * size_t(J); int l = 0, r = h.n() - 1;
        while (h.c[size_t(l)].x < cockpit_parts::LEG_X) l++;
        while (h.c[size_t(r)].x < cockpit_parts::LEG_X) r--;
        marks().push_back({first, cockpit_parts::HALO_REAR_LEG}); marks().push_back({first + perRow * size_t(l), cockpit_parts::HALO_HOOP});
        marks().push_back({first + perRow * size_t(r), cockpit_parts::HALO_REAR_LEG});
    }
    {   // gloss black over the top and outside; the inner lower face is bare matte weave all round, seen in the onboard replay wherever a floodlight catches it
        const size_t first = s.tris.size(); grid(s, g, m.haloBlack, true, OUTWARD);
        for (size_t i = first; i < s.tris.size(); i++) { const int j = int((i - first) / 2 % size_t(J)); if (j >= HaloPath::CREASE && j < HaloPath::UNDER) s.tris[i].mat = m.haloWeave; }
    }
    mark(s, cockpit_parts::HALO_FITTING);
    auto patch = [&](float i0, float i1, float t0, float t1, float off, int mat, int ni, int nj) {
        std::vector<Row> q; for (int i = 0; i <= ni; i++) { Row r; for (int j = 0; j <= nj; j++) r.push_back(h.at(i0 + (i1 - i0) * i / ni, t0 + (t1 - t0) * j / nj, off).p); q.push_back(r); }
        V n; for (int i = 0; i + 1 <= ni; i++) n += cross(q[size_t(i + 1)][0] - q[size_t(i)][0], q[size_t(i)][1] - q[size_t(i)][0]) * dot(cross(q[size_t(i + 1)][0] - q[size_t(i)][0], q[size_t(i)][1] - q[size_t(i)][0]), h.at(i0, t0).n);
        const float o = dot(cross(q[1][0] - q[0][0], q[0][1] - q[0][0]), h.at(i0, t0).n); grid(s, q, mat, false, o > 0 ? AS_IS : FLIP);
    };
    for (int k = 0; k < 2; k++) {   // fairing joint on each flank, placed from the onboard replay
        const float c = h.index({-1.766f, k ? -.303f : .303f, .815f}, k == 0); patch(c - .18f, c + .18f, 0, TAU, .00030f, m.rubber, 2, 72);
        for (float th : {.95f, 2.1f, 4.2f, 5.3f}) for (float d : {-1.2f, 1.2f}) { Vert q = h.at(c + d, th, .0001f); V u = unit(cross(q.n, V{1, .2f, .1f})); screw(s, {q.p, u, cross(q.n, u), q.n}, .0030f, m.titanium, m.plastic); }
    }
    // Front post: a wide web under the hoop that narrows to a raked fin and ends in a long, thin foot plate.
    // Each station: leading x, trailing x, half thickness; height in the matching entry of pz.
    static const std::vector<V> ps{{-1.0330f, -1.1900f, .0250f}, {-1.0340f, -1.1890f, .0190f}, {-1.0380f, -1.1885f, .0165f}, {-1.0480f, -1.1870f, .0158f}, {-1.0580f, -1.1800f, .0152f}, {-1.0680f, -1.1600f, .0148f}, {-1.0830f, -1.1570f, .0145f},
                                   {-1.1080f, -1.1720f, .0145f}, {-1.1400f, -1.2010f, .0180f}, {-1.1690f, -1.2320f, .0275f}, {-1.1990f, -1.2660f, .0460f}, {-1.2330f, -1.3050f, .0720f}, {-1.2730f, -1.3300f, .0900f}};
    static const float pz[] = {.6260f, .6370f, .6460f, .6640f, .6800f, .6950f, .7140f, .7450f, .7800f, .8050f, .8250f, .8420f, .8560f};
    std::vector<V> pl; for (float z : pz) pl.push_back({z, 0, 0});
    const std::vector<V> pa = spline(ps, 8), pb = spline(pl, 8); std::vector<Row> post;
    for (size_t i = 0; i < pa.size(); i++) { const float cx = (pa[i].x + pa[i].y) / 2, ch = (pa[i].x - pa[i].y) / 2; Row r; for (int j = 0; j < 72; j++) { const float q = TAU * j / 72; r.push_back({cx + ch * spow(std::cos(q), .86f), pa[i].z * spow(std::sin(q), .62f), pb[i].x}); } post.push_back(r); }
    mark(s, cockpit_parts::HALO_POST);
    {   // silver to just under the hoop, then the paint fades to black over 40 mm in fine steps
        Scene tmp; tmp.mat({}); grid(tmp, post, 0, true, OUTWARD); std::vector<Tri> rest = tmp.tris; const int N = int(m.fade.size());
        for (int i = 0; i <= N; i++) {   // peel one strip at a time from the foot upward
            const float z = .7750f + .0400f * i / N; Scene low; low.mat({}); low.mat({}); painted(low, rest, [&](V p) { return p.z + .30f * (p.x + 1.11f) - z; }, 0, 1); rest.clear();
            for (Tri t : low.tris) { if (t.mat == 1) { rest.push_back(t); continue; } t.mat = i ? m.fade[size_t(i - 1)] : m.silver; s.tris.push_back(t); }
        }
        for (Tri t : rest) { t.mat = m.haloBlack; s.tris.push_back(t); }
    }
    mark(s, cockpit_parts::HALO_FITTING);
    for (P2 q : {P2{-1.1740f, .6560f}, P2{-1.0600f, .6450f}}) for (float k : {-1.f, 1.f}) {   // through bolts of the front mounting
        size_t i = 0; while (i + 1 < pb.size() && pb[i].x < q.y) i++;
        const float cx = (pa[i].x + pa[i].y) / 2, ch = (pa[i].x - pa[i].y) / 2, c = std::min(1.f, std::pow(std::abs(q.x - cx) / ch, 1 / .86f)), y = pa[i].z * std::pow(std::sqrt(std::max(0.f, 1 - c * c)), .62f);
        const Frame o{{q.x, k * (y - .0004f), q.y}, {-k, 0, 0}, {0, 0, 1}, {0, k, 0}};
        lathe(s, o, {{.0062f, -.0010f}, {.0062f, .0008f}, {.0055f, .0013f}, {.0046f, .0013f}, {.0046f, -.0006f}, {0, -.0006f}}, m.titanium, 32); fill(s, o, circle(.0046f, 24), .0004f, true, m.voidBlack);
    }
    // Rear feet. The plates reach below the sloping bodywork at all four corners.
    for (float k : {-1.f, 1.f}) {
        const Frame q{{-2.264f, k * .300f, .630f}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}}; slab(s, q, rrect(.0560f, .0400f, .0180f), -.022f, .0060f, .0022f, m.titanium, 4);
        for (float x : {-.046f, .046f}) for (float y : {-1.f, 1.f}) screw(s, q.at(x, y * .0290f, .0060f), .0046f, m.steel, m.plastic);
    }
}

// ---------------------------------------------------------------- mirrors
constexpr float MIRROR_X = -1.5156f, MIRROR_Y = .4247f, MIRROR_Z = .7791f, MIRROR_A = .0800f, MIRROR_B = .0252f, MIRROR_YAW = -7.7f * PI / 180;   // housing outline solved from both sides of the onboard replay
constexpr float MIRROR_BACK = -.030f, MIRROR_DEEP = .0945f, MIRROR_E = .22f, MIRROR_LEAN = .18f;   // glass-side edge, depth of the shell, squareness of its outline, how far the lower lip sits behind the top one per metre of height
constexpr float GLASS_YAW = MIRROR_YAW, GLASS_TILT = 5 * PI / 180;   // turned with the housing and half its lean; the tilt is a look choice, the replay does not show the real glass angle
static float mirrorTaper(float q) { return std::pow(std::max(0.f, 1 - std::pow(q, 2.5f)), .46f); }
// Rounded rectangle x = cos^E, y = sin^E with evenly spaced points for a given width to height ratio.
static Loop evenLozenge(int n, float e, float ratio) {
    const int D = 4096; Loop d; std::vector<float> at{0}; for (int i = 0; i <= D; i++) { const float t = TAU * i / D; d.push_back({spow(std::cos(t), e), spow(std::sin(t), e)}); if (i) at.push_back(at.back() + std::hypot((d[size_t(i)].x - d[size_t(i - 1)].x) * ratio, d[size_t(i)].y - d[size_t(i - 1)].y)); }
    Loop o; size_t k = 0; for (int i = 0; i < n; i++) { const float w = at.back() * i / n; while (at[k + 1] < w) k++; const float f = (w - at[k]) / std::max(1e-9f, at[k + 1] - at[k]); o.push_back({d[k].x + (d[k + 1].x - d[k].x) * f, d[k].y + (d[k + 1].y - d[k].y) * f}); }
    return o;
}
// Bent plate lofted between its leading and trailing edges, elliptical section.
struct Blade {
    std::vector<V> c, w, n; std::vector<float> half, run; float thick;
    Blade(const std::vector<V>& front, const std::vector<V>& back, float k, float th) : thick(th) {   // edge points for the left side; k mirrors them
        auto side = [&](std::vector<V> e) { for (V& p : e) p.y *= k; return spline(e, 14); };
        const std::vector<V> a = side(front), b = side(back); run.push_back(0);
        for (size_t i = 0; i < a.size(); i++) { c.push_back((a[i] + b[i]) * .5f); w.push_back(unit(b[i] - a[i])); half.push_back(len(b[i] - a[i]) / 2); if (i) run.push_back(run.back() + len(c[i] - c[i - 1])); }
        for (size_t i = 0; i < c.size(); i++) n.push_back(unit(cross(c[std::min(i + 1, c.size() - 1)] - c[i ? i - 1 : 0], w[i])));
    }
    void build(Scene& s, int m) const { std::vector<Row> g; for (size_t i = 0; i < c.size(); i++) { Row r; for (int j = 0; j < 48; j++) { const float a = TAU * j / 48; r.push_back(c[i] + w[i] * (half[i] * spow(std::cos(a), .75f)) + n[i] * (thick * spow(std::sin(a), .75f))); } g.push_back(r); } grid(s, g, m, true, OUTWARD); }
    // Point on the face turned towards `to`: d along the path, v across it.
    Vert face(float d, float v, V to, float off) const {
        size_t i = 0; while (i + 2 < run.size() && run[i + 1] < d) i++;
        const float f = (d - run[i]) / (run[i + 1] - run[i]); const V p = mix(c[i], c[i + 1], f), W = unit(mix(w[i], w[i + 1], f)), N0 = unit(mix(n[i], n[i + 1], f)), N = dot(N0, to) > 0 ? N0 : -N0; const float h = lerp(half[i], half[i + 1], f), q = std::min(.999f, std::abs(v) / h);
        return {p + W * v + N * (thick * std::pow(1 - std::pow(q, 2 / .75f), .375f) + off), N, {v, d}};
    }
};
static void mirror(Scene& s, const Mats& m, float k) {
    const V c{MIRROR_X, k * MIRROR_Y, MIRROR_Z};
    const V glassN = unit(V{-std::cos(GLASS_YAW), -k * std::sin(GLASS_YAW), std::sin(GLASS_TILT)});   // positive tilt faces up
    const V fw{std::cos(MIRROR_YAW), k * std::sin(MIRROR_YAW), 0}; const Frame f{c, fw, cross({0, 0, 1}, fw), {0, 0, 1}};
    const float A = MIRROR_A, B = MIRROR_B; const int J = 112; const Loop unitLoop = evenLozenge(J, MIRROR_E, A / B);
    auto sec = [&](float a, float b, float d) { Row r; for (P2 q : unitLoop) r.push_back(f.p(d + MIRROR_LEAN * b * q.y, a * q.x, b * q.y)); return r; };
    std::vector<Row> shell; for (int i = 0; i <= 34; i++) { float q = std::sin(PI / 2 * i / 34), e = mirrorTaper(q); shell.push_back(sec(std::max(1e-5f, A * e), std::max(1e-5f, B * e * (1 - .10f * q)), MIRROR_BACK + MIRROR_DEEP * q)); }
    std::reverse(shell.begin(), shell.end()); mark(s, cockpit_parts::MIRROR_SHELL);
    {   // silver on top as far as the replay shows it, and inboard; accent colour on the outer front
        Scene tmp; tmp.mat({}); grid(tmp, shell, 0, true, OUTWARD);
        painted(s, tmp.tris, [&](V p) { const V l = p - c; const float d = dot(l, f.x) - MIRROR_LEAN * l.z, y = k * dot(l, f.y), z = l.z / B; return std::min(d - .010f - .064f * smoothstep(.10f, .70f, z), y + .030f + .010f * z); }, m.silver, m.mirrorTeal);
    }
    mark(s, cockpit_parts::MIRROR_TRIM);
    std::vector<Row> lip; for (int i = 0; i <= 8; i++) { float a = PI * i / 8, r = .0021f; lip.push_back(sec(A - r + r * std::cos(a), B - r + r * std::cos(a), -.030f - r * std::sin(a))); }
    lip.push_back(sec(A - .0045f, B - .0045f, -.012f)); lip.push_back(sec(A - .0048f, B - .0048f, .000f));
    { const size_t first = s.tris.size(); grid(s, lip, m.black, true, FLIP); for (size_t i = first; i < s.tris.size(); i++) if (unitLoop[(i - first) / 2 % size_t(J)].y > .80f) s.tris[i].mat = m.silver; }   // the painted top runs straight into the glass; only the end and lower edge are dark
    { Row r = sec(A - .0045f, B - .0045f, -.0015f); V o = f.p(-.0015f, 0, 0); for (int j = 0; j < J; j++) s.tri(o, r[size_t(j)], r[size_t((j + 1) % J)], m.voidBlack); }
    // Slightly convex glass on its own aim axis.
    const V gy = unit(cross({0, 0, 1}, glassN)), gz = cross(glassN, gy); const Frame gf{f.p(-.0262f, 0, 0), gy, gz, glassN}; const float Rc = 1.2f; const int Rn = 14;
    auto gp = [&](float x, float y) { float r2 = x * x + y * y; return Vert{gf.p(x, y, -r2 / (2 * Rc)), unit(gf.d(x / Rc, y / Rc, 1)), {x, y}}; };
    auto rim = [&](int j, float q) { const P2 u = unitLoop[size_t(j % J)]; return gp(q * (A - .0046f) * u.x, q * (B - .0046f) * u.y); };
    mark(s, cockpit_parts::MIRROR_GLASS);
    for (int i = 0; i < Rn; i++) for (int j = 0; j < J; j++) { Vert a = rim(j, float(i) / Rn), b = rim(j + 1, float(i) / Rn), d = rim(j, (i + 1.f) / Rn), e = rim(j + 1, (i + 1.f) / Rn); s.smooth(a, d, e, m.glass); if (i) s.smooth(a, e, b, m.glass); }
    mark(s, cockpit_parts::MIRROR_TRIM);
    std::vector<V> bez; for (int j = J * 15 / 32; j <= J * 33 / 32; j++) bez.push_back(rim(j % J, 1.004f).p); s.tube(bez, .0007f, m.plastic, 8);   // lower half only
    // Two-line mark on the outer front.
    auto front = [&](float y, float z) {
        auto depth = [&](float Y, float Z) { float lo = 0, hi = 1; for (int i = 0; i < 24; i++) { const float q = (lo + hi) / 2, e = mirrorTaper(q), a = std::pow(std::abs(Y) / (A * e), 2 / MIRROR_E) + std::pow(std::abs(Z) / (B * e * (1 - .10f * q)), 2 / MIRROR_E); (a < 1 ? lo : hi) = q; } return MIRROR_BACK + MIRROR_DEEP * lo + MIRROR_LEAN * Z; };
        const float d = depth(y, z), h = .0008f; const V n = unit(f.d(1, (depth(y - h, z) - depth(y + h, z)) / (2 * h), (depth(y, z - h) - depth(y, z + h)) / (2 * h))); return Vert{f.p(d, y, z) + n * .00025f, n, {y, z}};
    };
    mark(s, cockpit_parts::OWN_PRINT);
    for (int i = 0; i < 2; i++) { const char* id = i ? "SYNTIUM" : "PETRONAS"; const float h = .0050f, w = h * livery::art(id)->width; art(s, id, h, [&](float x, float y) { return front(k * .0415f - w / 2 + x, (i ? -.0088f : .0020f) + y); }, m.white, .004f); }
    // Inner mounting, traced from both sides of the onboard replay: a fore-and-aft blade that leans outboard, curls over and
    // sweeps forward as a flat arm into the shell.
    mark(s, cockpit_parts::MIRROR_MOUNT);
    const Blade blade({{-1.4700f, .2215f, .5950f}, {-1.4621f, .2270f, .6158f}, {-1.4541f, .2322f, .6355f}, {-1.4450f, .2396f, .6625f}, {-1.4400f, .2452f, .6860f}, {-1.4410f, .2505f, .7040f}, {-1.4455f, .2585f, .7180f}, {-1.4470f, .2710f, .7250f},
                       {-1.4440f, .2890f, .7270f}, {-1.4370f, .3080f, .7265f}, {-1.4260f, .3260f, .7275f}, {-1.4120f, .3480f, .7320f}, {-1.4150f, .3700f, .7440f}, {-1.4490f, .3880f, .7580f}, {-1.4780f, .4090f, .7730f}},
                      {{-1.5660f, .2330f, .6050f}, {-1.5560f, .2372f, .6250f}, {-1.5450f, .2412f, .6460f}, {-1.5310f, .2465f, .6700f}, {-1.5225f, .2520f, .6900f}, {-1.5180f, .2568f, .7060f}, {-1.5160f, .2640f, .7190f}, {-1.5145f, .2750f, .7260f},
                       {-1.5120f, .2900f, .7270f}, {-1.5110f, .3080f, .7265f}, {-1.5060f, .3260f, .7275f}, {-1.4860f, .3480f, .7320f}, {-1.4800f, .3700f, .7440f}, {-1.4920f, .3880f, .7580f}, {-1.5040f, .4090f, .7730f}}, k, .0026f);
    blade.build(s, m.silver);
    // Drop mark on the inboard face, with the white border seen in the replay. It reads the same way round on both sides.
    const V mid{-1.4844f, k * .2468f, .6776f}, inboard{0, -k, 0}; size_t at = 0; for (size_t i = 0; i < blade.c.size(); i++) if (len(blade.c[i] - mid) < len(blade.c[at] - mid)) at = i;
    const float dh = .0568f, dw = dh * livery::art("DROP_FIELD")->width; int layer = 0; mark(s, cockpit_parts::OWN_PRINT);
    for (const char* id : {"DROP_FIELD", "DROP_LINE", "DROP_DOT"}) { const float off = .00018f + .00012f * float(layer++ > 0); art(s, id, dh, [&](float x, float y) { return blade.face(blade.run[at] - dh / 2 + y, k * (dw / 2 - x), inboard, off); }, layer == 1 ? m.white : m.tealPrint, .005f, layer == 1 ? .0026f : 0); }
    // Second blade further outboard: from under the arm down to the flank of the chassis.
    mark(s, cockpit_parts::MIRROR_MOUNT);
    const std::vector<V> lead{{-1.3920f, .2820f, .5860f}, {-1.3920f, .3020f, .6020f}, {-1.3920f, .3135f, .6200f}, {-1.3920f, .3180f, .6450f}, {-1.3930f, .3190f, .6700f}, {-1.3970f, .3225f, .6930f}, {-1.4060f, .3300f, .7100f}, {-1.4180f, .3410f, .7230f}};
    std::vector<V> trail = lead; for (V& p : trail) p.x -= .040f;
    const Blade brace(lead, trail, k, .0024f); brace.build(s, m.silver);
}

// ---------------------------------------------------------------- assembly
static void append(Scene& dst, const std::vector<Tri>& src, int shiftMat, const Frame* f) {
    for (Tri t : src) {
        if (f) for (Vert* v : {&t.a, &t.b, &t.c}) { v->p = f->p(v->p.x, v->p.y, v->p.z); v->n = unit(f->d(v->n.x, v->n.y, v->n.z)); }
        t.mat += shiftMat; dst.tris.push_back(t);
    }
}
struct Cache { Scene fixed, wheel, paddle[2]; int base = 0; std::vector<unsigned char> part; };
static const Cache& cache() {
    static const Cache built = [] {
        using namespace cockpit_parts;
        Cache c; Mats m = materials(c.fixed); c.base = m.first; materials(c.wheel); Scene& f = c.fixed;
        marks().clear(); mark(f, OTHER); coaming(f, m); tub(f, m); seat(f, m); headrest(f, m);
        mark(f, COLUMN_COWL); cowl(f, m); halo(f, m);
        for (float k : {-1.f, 1.f}) mirror(f, m, k);
        for (size_t i = 0; i < marks().size(); i++) c.part.resize(i + 1 < marks().size() ? marks()[i + 1].first : f.tris.size(), (unsigned char)marks()[i].part);
        wheelStatic(c.wheel, m);
        for (int i = 0; i < 2; i++) { materials(c.paddle[i]); shiftPaddle(c.paddle[i], m, i ? 1.f : -1.f); }   // left, right
        return c;
    }();
    return built;
}
}   // namespace cockpit_artist

const std::vector<unsigned char>& cockpit_parts::fixed() { return cockpit_artist::cache().part; }
const std::vector<cockpit_parts::HaloPoint>& cockpit_parts::haloLine() {
    static const std::vector<HaloPoint> line = [] {
        const cockpit_artist::HaloPath h; std::vector<HaloPoint> r;
        for (int i = 0; i < h.n(); i++) r.push_back({h.c[size_t(i)], h.at(float(i), 0).n, h.at(float(i), PI / 2).n, h.k[size_t(i)].x, h.k[size_t(i)].y});
        return r;
    }();
    return line;
}
cockpit_parts::MirrorPlace cockpit_parts::mirror(float side) {
    using namespace cockpit_artist;
    const float k = side < 0 ? -1.f : 1.f; const V fw{std::cos(MIRROR_YAW), k * std::sin(MIRROR_YAW), 0}, sw = cross({0, 0, 1}, fw), c{MIRROR_X, k * MIRROR_Y, MIRROR_Z};
    constexpr float q = .35f, a = -35 * PI / 180; const float e = mirrorTaper(q);
    const float up = MIRROR_B * e * (1 - .10f * q) * spow(std::sin(a), MIRROR_E); const V strut = c + fw * (MIRROR_BACK + MIRROR_DEEP * q + MIRROR_LEAN * up) + sw * (k * MIRROR_A * e * spow(std::cos(a), MIRROR_E)) + V{0, 0, up};
    return {c, fw, sw, {MIRROR_DEEP / 2, MIRROR_A, MIRROR_B}, strut};
}

void cockpit(Scene& s, const Pose& pose) {
    using namespace cockpit_artist;
    const Cache& c = cache();
    const Mats m = materials(s); const int d = m.first - c.base; const Frame w = wheelFrame(pose.steer);
    Scene live; Mats lm = materials(live); wheelLive(live, lm, pose);
    s.tris.reserve(s.tris.size() + c.fixed.tris.size() + c.wheel.tris.size() + c.paddle[0].tris.size() * 2 + live.tris.size());
    append(s, c.fixed.tris, d, nullptr); append(s, c.wheel.tris, d, &w);
    for (int i = 0; i < 2; i++) {   // the right paddle shifts up, the left shifts down
        const float side = i ? 1.f : -1.f, a = -side * PULL * std::clamp(i ? pose.paddleUp : pose.paddleDown, 0.f, 1.f);
        const V hinge = w.p(side * HINGE_X, 0, HINGE_Z), x = rot(w.x, w.y, a), z = rot(w.z, w.y, a);
        const Frame q{hinge - x * (side * HINGE_X) - z * HINGE_Z, x, w.y, z}; append(s, c.paddle[i].tris, d, &q);
    }
    append(s, live.tris, m.first - lm.first, &w);   // last: see cockpit_parts.h
}
