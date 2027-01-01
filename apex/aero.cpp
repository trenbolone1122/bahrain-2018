// Aerodynamic surfaces, car-local metres. Authored reconstruction from published 2018 regulation
// limits and written technical descriptions; section shapes are not measured from a real car.
#include "scene.h"
#include "aero_parts.h"
#include "aero_type.h"
#include "livery_art.h"
#include <cstdlib>
#include <cstring>
#include <functional>

namespace aerokit {

// Cloth UVs are in metres (material tex = -2), so the weave follows each part's layup.
constexpr float WEAVE = 1.f;
constexpr int CLOTH = -2;

// ---------------------------------------------------------------- small maths
inline float clamp01(float a) { return std::clamp(a, 0.f, 1.f); }
inline float lerp(float a, float b, float t) { return a + (b - a) * t; }
inline float ss(float a, float b, float x) { float t = clamp01((x - a) / (b - a)); return t * t * (3 - 2 * t); }
inline float rad(float d) { return d * PI / 180.f; }
inline float dome(float d, float r) { if (d >= r) return 1; float a = 1 - std::max(d, 0.f) / r; return std::sqrt(std::max(0.f, 1 - a * a)); }

struct K { float x, y; };
using Tab = std::vector<K>;
// Monotone cubic interpolation; clamps outside the table.
float pchip(const Tab& t, float x) {
    const int n = int(t.size());
    const bool up = t.back().x > t.front().x;
    auto X = [&](int i) { return up ? t[i].x : t[n - 1 - i].x; };
    auto Y = [&](int i) { return up ? t[i].y : t[n - 1 - i].y; };
    if (x <= X(0)) return Y(0);
    if (x >= X(n - 1)) return Y(n - 1);
    int i = 0; while (i < n - 2 && x > X(i + 1)) i++;
    auto sec = [&](int k) { return (Y(k + 1) - Y(k)) / (X(k + 1) - X(k)); };
    auto slope = [&](int k) {
        if (k == 0) return sec(0);
        if (k == n - 1) return sec(n - 2);
        float a = sec(k - 1), b = sec(k);
        if (a * b <= 0) return 0.f;
        float h0 = X(k) - X(k - 1), h1 = X(k + 1) - X(k), w0 = 2 * h1 + h0, w1 = h1 + 2 * h0;
        return (w0 + w1) / (w0 / a + w1 / b);
    };
    float h = X(i + 1) - X(i), s = (x - X(i)) / h, s2 = s * s, s3 = s2 * s;
    return (2 * s3 - 3 * s2 + 1) * Y(i) + (s3 - 2 * s2 + s) * h * slope(i) + (-2 * s3 + 3 * s2) * Y(i + 1) + (s3 - s2) * h * slope(i + 1);
}
// Centripetal-ish Catmull-Rom through points, t in 0..1 by arc length of the control polygon.
struct Curve {
    std::vector<V> p; std::vector<float> s;
    Curve(std::vector<V> q) : p(std::move(q)) { s.push_back(0); for (size_t i = 1; i < p.size(); i++) s.push_back(s.back() + len(p[i] - p[i - 1])); }
    float length() const { return s.back(); }
    V at(float t) const {
        float a = clamp01(t) * s.back(); int n = int(p.size()), i = 0;
        while (i < n - 2 && a > s[i + 1]) i++;
        float h = s[i + 1] - s[i], u = (a - s[i]) / h;
        auto tan = [&](int k) {
            if (k == 0) return (p[1] - p[0]) / (s[1] - s[0]);
            if (k == n - 1) return (p[n - 1] - p[n - 2]) / (s[n - 1] - s[n - 2]);
            float h0 = s[k] - s[k - 1], h1 = s[k + 1] - s[k];
            return ((p[k] - p[k - 1]) * (h1 / h0) + (p[k + 1] - p[k]) * (h0 / h1)) / (h0 + h1);
        };
        float u2 = u * u, u3 = u2 * u;
        return p[i] * (2 * u3 - 3 * u2 + 1) + tan(i) * (h * (u3 - 2 * u2 + u)) + p[i + 1] * (-2 * u3 + 3 * u2) + tan(i + 1) * (h * (u3 - u2));
    }
    V tan(float t) const { return unit(at(std::min(1.f, t + .004f)) - at(std::max(0.f, t - .004f))); }
};

// ---------------------------------------------------------------- output
struct Mats { int gloss, satin, matte, cut, teal, silver, metal, dark, white, blue, cyan, black; };
struct Kit {
    Scene& s; Mats m;
    bool mirror = true;
    std::vector<unsigned char> part{};   // one tag per triangle, see aero_parts.h
    void put(Vert a, Vert b, Vert c, int mat) {
        s.smooth(a, b, c, mat);
        if (!mirror) return;
        for (Vert* v : {&a, &b, &c}) { v->p.y = -v->p.y; v->n.y = -v->n.y; }
        s.smooth(a, b, c, mat);
    }
    void quad(Vert a, Vert b, Vert c, Vert d, int mat) { put(a, b, c, mat); put(a, c, d, mat); }
};
// Tags every triangle added while it lives, except those an inner scope has already tagged.
struct As { Kit& k; aero_parts::Part part; size_t from; static constexpr unsigned char NONE = 255;
    As(Kit& k, aero_parts::Part p) : k(k), part(p), from(k.s.tris.size()) {}
    ~As() { k.part.resize(k.s.tris.size(), NONE); for (size_t i = from; i < k.part.size(); i++) if (k.part[i] == NONE) k.part[i] = part; } };
struct One { Kit& k; bool was; One(Kit& k) : k(k), was(k.mirror) { k.mirror = false; } ~One() { k.mirror = was; } };

// ---------------------------------------------------------------- aerofoil loft
// n points to the pressure side; camber bulges toward -n.
struct Sec { V le, te, n; float cam, th; };
struct Wing {
    std::function<Sec(float)> sec;
    int nq = 22, nv = 72;
    bool round0 = true, round1 = true;
    std::function<V(V, float)> warp;
    float teT = .0011f;
    int wrap = 0;                     // chord columns of the upper finish carried round the nose
    float span = 0, r0 = 0, r1 = 0;   // filled by prepare()
    void prepare() {
        span = 0; V a = sec(0).le; for (int i = 1; i <= 64; i++) { V b = sec(i / 64.f).le; span += len(b - a); a = b; }
        r0 = std::max(.0012f, sec(.02f).th * .55f); r1 = std::max(.0012f, sec(.98f).th * .55f);
    }
    float tip(float v) const {
        float f = 1; if (round0) f = std::min(f, dome(v * span, r0)); if (round1) f = std::min(f, dome((1 - v) * span, r1)); return f;
    }
    V P(float q, float v) const {
        Sec s = sec(v); float a = std::abs(q), c = .5f * (1 - std::cos(PI * std::min(a, 1.f)));
        V ch = s.te - s.le; float L = std::max(1e-5f, len(ch)); V e = ch / L, n = unit(s.n - e * dot(s.n, e));
        float yc = s.cam * 4 * c * (1 - c), dy = s.cam * 4 * (1 - 2 * c) / L, r = std::sqrt(c), k = tip(v);
        float yt = k * (s.th * 5 * (.2969f * r - .126f * c - .3516f * c * c + .2843f * c * c * c - .1036f * c * c * c * c) + teT * .5f * c);
        V p = s.le + ch * c - n * yc + unit(n + e * dy) * (q < 0 ? -yt : yt);
        return warp ? warp(p, v) : p;
    }
    V N(float q, float v) const {
        float e = 2e-3f, q0 = std::max(-1.f, q - e), q1 = std::min(1.f, q + e), v0 = std::max(0.f, v - e), v1 = std::min(1.f, v + e);
        V n = unit(cross(P(q1, v) - P(q0, v), P(q, v1) - P(q, v0)));
        Sec s = sec(.5f); V up = unit(cross(P(.5f + e, .5f) - P(.5f - e, .5f), P(.5f, .5f + e) - P(.5f, .5f - e)));
        return dot(up, s.n) < 0 ? -n : n;
    }
};
std::vector<float> stationsV(const Wing& w) {
    std::vector<float> v; for (int i = 0; i <= w.nv; i++) v.push_back(i / float(w.nv));
    for (float f : {.03f, .12f, .30f, .60f, 1.f}) { if (w.round0) v.push_back(f * w.r0 / w.span); if (w.round1) v.push_back(1 - f * w.r1 / w.span); }
    std::sort(v.begin(), v.end());
    std::vector<float> o; for (float x : v) if (o.empty() || x - o.back() > 2e-5f) o.push_back(x);
    return o;
}
void emit(Kit& k, Wing& w, int mat, int under = -1) {
    w.prepare(); if (under < 0) under = mat;
    auto vs = stationsV(w); const int nv = int(vs.size()), nq = 2 * w.nq + 1;
    std::vector<Vert> g(size_t(nv) * nq); auto at = [&](int i, int j) -> Vert& { return g[size_t(i) * nq + j]; };
    float along = 0;
    for (int i = 0; i < nv; i++) {
        Sec s = w.sec(vs[i]); float L = len(s.te - s.le);
        if (i) along += len(s.le - w.sec(vs[i - 1]).le);
        for (int j = 0; j < nq; j++) {
            float q = -1 + j / float(w.nq), c = .5f * (1 - std::cos(PI * std::abs(q)));
            at(i, j).p = w.P(q, vs[i]); at(i, j).uv = {along / WEAVE, (q < 0 ? -1 : 1) * c * L / WEAVE};
        }
    }
    int im = nv / 2, jm = w.nq + w.nq / 2;
    V up = cross(at(im, jm + 1).p - at(im, jm - 1).p, at(im + 1, jm).p - at(im - 1, jm).p);
    float sg = dot(up, w.sec(vs[im]).n) < 0 ? -1.f : 1.f;
    for (int i = 0; i < nv; i++) for (int j = 0; j < nq; j++) {
        int a = std::max(0, i - 1), b = std::min(nv - 1, i + 1), c = std::max(0, j - 1), d = std::min(nq - 1, j + 1);
        V n = unit(cross(at(i, d).p - at(i, c).p, at(b, j).p - at(a, j).p)) * sg;
        if ((i == 0 && w.round0) || (i == nv - 1 && w.round1)) n = unit(at(i, j).p - at(i ? i - 6 : 6, j).p);
        at(i, j).n = n;
    }
    for (int i = 0; i + 1 < nv; i++) {
        for (int j = 0; j + 1 < nq; j++) k.quad(at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1), j < w.nq - w.wrap ? under : mat);
        Vert a = at(i, 0), b = at(i + 1, 0), c = at(i + 1, nq - 1), d = at(i, nq - 1);
        Sec s = w.sec(vs[i]); V n = unit(s.te - s.le); a.n = b.n = c.n = d.n = n; k.quad(a, b, c, d, k.m.cut);
    }
    for (int e = 0; e < 2; e++) if (e ? !w.round1 : !w.round0) {
        int i = e ? nv - 1 : 0; V n = unit(at(i, w.nq).p - at(e ? i - 1 : 1, w.nq).p);
        for (int j = 0; j < w.nq; j++) {
            Vert a = at(i, j), b = at(i, j + 1), c = at(i, nq - 2 - j), d = at(i, nq - 1 - j); a.n = b.n = c.n = d.n = n; k.quad(a, b, c, d, k.m.cut);
        }
    }
}
// Thin film laid on a wing surface: pinstripes, tape and additional plies. q limits vary along v.
void film(Kit& k, const Wing& w, std::function<float(float)> q0, std::function<float(float)> q1, float v0, float v1, int nq, int nv, int mat, float lift = .00016f, bool bias = false) {
    As tag(k, aero_parts::OVERLAY);
    std::vector<Vert> g((nq + 1) * (nv + 1));
    for (int i = 0; i <= nv; i++) for (int j = 0; j <= nq; j++) {
        float v = lerp(v0, v1, i / float(nv)), q = lerp(q0(v), q1(v), j / float(nq));
        V n = w.N(q, v), p = w.P(q, v); float a = v * w.span / WEAVE, b = len(p - w.P(0, v)) / WEAVE;
        g[i * (nq + 1) + j] = {p + n * lift, n, bias ? UV{(a + b) * .7071f, (b - a) * .7071f} : UV{a, b}};
    }
    for (int i = 0; i < nv; i++) for (int j = 0; j < nq; j++) { Vert* a = &g[i * (nq + 1) + j]; k.quad(a[0], a[nq + 1], a[nq + 2], a[1], mat); }
}

// ---------------------------------------------------------------- moulded sheet with real cut slots
struct Slot { float c, w, a, b; };       // centre and half width across the slot, extent along it (parameters)
struct Sheet {
    std::function<V(float, float)> f;    // mid surface
    std::function<float(float, float)> th;
    int nu = 60, nv = 24;
    std::vector<Slot> alongU, alongV;    // alongU: narrow in v; alongV: narrow in u
    int front, back, edge;               // front is the side of cross(df/du, df/dv)
    int proj = 0;                        // 0 = xy, 1 = xz, 2 = yz cloth direction
    int rim = 4;
};
struct Line { float at; int slot; int side; };
std::vector<Line> lines(int n, const std::vector<Slot>& sl) {
    std::vector<Line> l; float gap = .35f / n;
    for (int i = 0; i <= n; i++) {
        float x = i / float(n); bool ok = true;
        for (auto& s : sl) if (std::abs(x - s.c) < s.w + gap && i && i < n) ok = false;
        if (ok) l.push_back({x, -1, 0});
    }
    for (size_t i = 0; i < sl.size(); i++) { l.push_back({sl[i].c - sl[i].w, int(i), -1}); l.push_back({sl[i].c + sl[i].w, int(i), 1}); }
    std::sort(l.begin(), l.end(), [](const Line& a, const Line& b) { return a.at < b.at; });
    return l;
}
inline float slotOpen(const Slot& s, float x) {
    if (x <= s.a || x >= s.b) return 0;
    float r = std::min(.45f * (s.b - s.a), .12f * (s.b - s.a) + .004f);
    return std::min(dome(x - s.a, r), dome(s.b - x, r));
}
void emit(Kit& k, const Sheet& s) {
    auto lu = lines(s.nu, s.alongV), lv = lines(s.nv, s.alongU);
    // slot end stations so rounded ends are resolved
    auto addEnds = [](std::vector<Line>& l, const std::vector<Slot>& sl) {
        for (auto& t : sl) {   // a slot that runs past 0 or 1 is open at that edge
            float r = std::min(.45f * (t.b - t.a), .12f * (t.b - t.a) + .004f);
            for (float f : {0.f, .08f, .3f, .65f, 1.f}) for (float x : {t.a + r * f, t.b - r * f}) if (x > 0 && x < 1) l.push_back({x, -1, 0});
        }
        std::sort(l.begin(), l.end(), [](const Line& a, const Line& b) { return a.at < b.at; });
        std::vector<Line> o; for (auto& x : l) { if (!o.empty() && x.at - o.back().at < 1e-4f) { if (x.slot >= 0) o.back() = x; } else o.push_back(x); }
        l = o;
    };
    addEnds(lu, s.alongU); addEnds(lv, s.alongV);
    const int A = int(lu.size()), B = int(lv.size()); auto id = [&](int i, int j) { return size_t(i) * B + j; };
    std::vector<V> P(size_t(A) * B), N(P.size()), O(P.size()); std::vector<float> T(P.size()); std::vector<UV> W(P.size());
    for (int i = 0; i < A; i++) for (int j = 0; j < B; j++) {
        float u = lu[i].at, v = lv[j].at;
        if (lu[i].slot >= 0) { const Slot& t = s.alongV[lu[i].slot]; u = t.c + lu[i].side * t.w * slotOpen(t, lv[j].at); }
        if (lv[j].slot >= 0) { const Slot& t = s.alongU[lv[j].slot]; v = t.c + lv[j].side * t.w * slotOpen(t, lu[i].at); }
        const float e = 1.5e-3f; float u0 = std::max(0.f, u - e), u1 = std::min(1.f, u + e), v0 = std::max(0.f, v - e), v1 = std::min(1.f, v + e);
        size_t q = id(i, j); V p = s.f(u, v); P[q] = p; N[q] = unit(cross(s.f(u1, v) - s.f(u0, v), s.f(u, v1) - s.f(u, v0))); T[q] = s.th(u, v) * .5f;
        W[q] = s.proj == 0 ? UV{p.x / WEAVE, p.y / WEAVE} : s.proj == 1 ? UV{p.x / WEAVE, p.z / WEAVE} : UV{p.y / WEAVE, p.z / WEAVE};
    }
    auto isSlot = [&](const std::vector<Line>& l, int i) { return i >= 0 && i + 1 < int(l.size()) && l[i].slot >= 0 && l[i + 1].slot == l[i].slot && l[i].side < 0 && l[i + 1].side > 0; };
    auto cell = [&](int i, int j) -> int { // 0 solid, 1 void, 2 collapsed slot
        if (i < 0 || j < 0 || i + 1 >= A || j + 1 >= B) return 1;
        if (isSlot(lu, i)) { const Slot& t = s.alongV[lu[i].slot]; return slotOpen(t, lv[j].at) + slotOpen(t, lv[j + 1].at) > 0 ? 1 : 2; }
        if (isSlot(lv, j)) { const Slot& t = s.alongU[lv[j].slot]; return slotOpen(t, lu[i].at) + slotOpen(t, lu[i + 1].at) > 0 ? 1 : 2; }
        return 0;
    };
    struct Edge { size_t a, b; V o; }; std::vector<Edge> es;
    for (int i = 0; i + 1 < A; i++) for (int j = 0; j + 1 < B; j++) {
        if (cell(i, j)) continue;
        size_t q[4] = {id(i, j), id(i + 1, j), id(i + 1, j + 1), id(i, j + 1)};
        for (int side = 0; side < 2; side++) {
            Vert v[4]; for (int c = 0; c < 4; c++) { V n = side ? -N[q[c]] : N[q[c]]; v[c] = {P[q[c]] + n * T[q[c]], n, W[q[c]]}; }
            k.quad(v[0], v[1], v[2], v[3], side ? s.back : s.front);
        }
        V mid = (P[q[0]] + P[q[1]] + P[q[2]] + P[q[3]]) * .25f;
        int nb[4] = {cell(i, j - 1), cell(i + 1, j), cell(i, j + 1), cell(i - 1, j)};
        for (int c = 0; c < 4; c++) if (nb[c] == 1) {
            size_t a = q[c], b = q[(c + 1) % 4]; V d = P[b] - P[a]; if (len(d) < 1e-7f) continue;
            V o = unit(cross(N[a] + N[b], d)); if (dot(o, (P[a] + P[b]) * .5f - mid) < 0) o = -o;
            es.push_back({a, b, o}); O[a] += o; O[b] += o;
        }
    }
    for (auto& e : es) for (int r = 0; r < s.rim; r++) {
        auto pt = [&](size_t q, int h) { float a = PI * h / s.rim; V o = unit(O[q]); if (dot(o, e.o) < .2f) o = e.o; o = unit(o - N[q] * dot(o, N[q])); V n = unit(N[q] * std::cos(a) + o * std::sin(a)); return Vert{P[q] + n * T[q], n, W[q]}; };
        k.quad(pt(e.a, r), pt(e.b, r), pt(e.b, r + 1), pt(e.a, r + 1), s.edge);
    }
}
// Film on one face of a sheet, bounded by parameter functions.
void film(Kit& k, const Sheet& s, std::function<UV(float, float)> area, int nu, int nv, int mat, float sign = 1, float lift = .00016f) {
    As tag(k, aero_parts::OVERLAY);
    std::vector<Vert> g((nu + 1) * (nv + 1));
    for (int i = 0; i <= nu; i++) for (int j = 0; j <= nv; j++) {
        UV a = area(i / float(nu), j / float(nv)); const float e = 1.5e-3f;
        float u0 = std::max(0.f, a.u - e), u1 = std::min(1.f, a.u + e), v0 = std::max(0.f, a.v - e), v1 = std::min(1.f, a.v + e);
        V p = s.f(a.u, a.v), n = unit(cross(s.f(u1, a.v) - s.f(u0, a.v), s.f(a.u, v1) - s.f(a.u, v0))) * sign;
        g[i * (nv + 1) + j] = {p + n * (s.th(a.u, a.v) * .5f + lift), n, {p.x / WEAVE, (p.y + p.z) / WEAVE}};
    }
    for (int i = 0; i < nu; i++) for (int j = 0; j < nv; j++) { Vert* a = &g[i * (nv + 1) + j]; k.quad(a[0], a[nv + 1], a[nv + 2], a[1], mat); }
}

// ---------------------------------------------------------------- vector decals
// Outline paths use absolute M L Q C Z in cap heights, baseline y = 0 (same convention as branding_type.h).
using Loop = std::vector<UV>;
std::vector<Loop> outline(const char* d, float tol = .004f) {
    std::vector<Loop> out; UV at{}; char cmd = 0; const char* c = d;
    auto num = [&] { while (*c == ' ' || *c == ',') c++; char* e; float v = std::strtof(c, &e); c = e; return v; };
    auto add = [&](UV p) { if (out.back().empty() || std::hypot(p.u - out.back().back().u, p.v - out.back().back().v) > 1e-5f) out.back().push_back(p); at = p; };
    auto steps = [&](float l) { return std::clamp(int(std::ceil(std::sqrt(l / (8 * tol)) * 1.4f)), 2, 24); };
    while (*c) {
        while (*c == ' ' || *c == ',') c++;
        if (!*c) break;
        if (std::strchr("MLQCZ", *c)) cmd = *c++;
        if (cmd == 'Z') { cmd = 0; continue; }
        if (!cmd) break;
        UV p{num(), 0}; p.v = num();
        if (cmd == 'M') { out.push_back({}); add(p); cmd = 'L'; }
        else if (cmd == 'L') add(p);
        else if (cmd == 'Q') { UV b{num(), 0}; b.v = num(); UV a = at; int n = steps(std::hypot(a.u - 2 * p.u + b.u, a.v - 2 * p.v + b.v)); for (int i = 1; i <= n; i++) { float t = i / float(n), s = 1 - t; add({s * s * a.u + 2 * s * t * p.u + t * t * b.u, s * s * a.v + 2 * s * t * p.v + t * t * b.v}); } }
        else { UV q{num(), 0}; q.v = num(); UV b{num(), 0}; b.v = num(); UV a = at; int n = steps(1.5f * std::max(std::hypot(a.u - 2 * p.u + q.u, a.v - 2 * p.v + q.v), std::hypot(p.u - 2 * q.u + b.u, p.v - 2 * q.v + b.v)));
            for (int i = 1; i <= n; i++) { float t = i / float(n), s = 1 - t, A = s * s * s, B = 3 * s * s * t, C = 3 * s * t * t, D = t * t * t; add({A * a.u + B * p.u + C * q.u + D * b.u, A * a.v + B * p.v + C * q.v + D * b.v}); } }
    }
    return out;
}
// Fills the loops (non-zero winding) by exact trapezoids between vertex heights and drapes them on a surface.
// place(s, h) returns the lifted surface vertex for decal coordinates in cap heights.
void decal(Kit& k, const std::vector<Loop>& loops, const std::function<Vert(float, float)>& place, int mat, float cell) {
    struct E { float x0, y0, x1, y1; int w; }; std::vector<E> es; std::vector<float> ys;
    for (auto& l : loops) for (size_t i = 0; i < l.size(); i++) { UV a = l[i], b = l[(i + 1) % l.size()]; ys.push_back(a.v); if (std::abs(a.v - b.v) < 1e-6f) continue; if (a.v < b.v) es.push_back({a.u, a.v, b.u, b.v, 1}); else es.push_back({b.u, b.v, a.u, a.v, -1}); }
    if (ys.empty()) return;
    std::sort(ys.begin(), ys.end()); std::vector<float> lv{ys[0]};
    for (float y : ys) if (y - lv.back() > 2e-4f) { float a = lv.back(); int n = std::max(1, int(std::ceil((y - a) / cell))); for (int i = 1; i <= n; i++) lv.push_back(lerp(a, y, i / float(n))); }
    for (size_t r = 0; r + 1 < lv.size(); r++) {
        float y0 = lv[r], y1 = lv[r + 1], ym = .5f * (y0 + y1); struct X { float a, b, m; int w; }; std::vector<X> xs;
        for (auto& e : es) if (e.y0 <= ym && e.y1 > ym) { auto at = [&](float y) { return e.x0 + (e.x1 - e.x0) * clamp01((y - e.y0) / (e.y1 - e.y0)); }; xs.push_back({at(y0), at(y1), at(ym), e.w}); }
        std::sort(xs.begin(), xs.end(), [](const X& a, const X& b) { return a.m < b.m; });
        int w = 0; for (size_t i = 0; i + 1 < xs.size(); i++) { w += xs[i].w; if (!w) continue; const X &a = xs[i], &b = xs[i + 1]; int n = std::max(1, int(std::ceil((b.m - a.m) / cell)));
            for (int j = 0; j < n; j++) { float f = j / float(n), g = (j + 1) / float(n); k.quad(place(lerp(a.a, b.a, f), y0), place(lerp(a.a, b.a, g), y0), place(lerp(a.b, b.b, g), y1), place(lerp(a.b, b.b, f), y1), mat); } }
    }
}
// Surface point plus outward normal from any position function of two metric coordinates.
std::function<Vert(float, float)> drape(std::function<V(float, float)> f, V out, float lift = .00022f) {
    return [f, out, lift](float s, float h) { const float e = .0008f; V n = unit(cross(f(s + e, h) - f(s - e, h), f(s, h + e) - f(s, h - e))); if (dot(n, out) < 0) n = -n; return Vert{f(s, h) + n * lift, n, {s, h}}; };
}

// ---------------------------------------------------------------- paint and lettering
const char* art(const char* id) {
    for (const AeroType& a : AERO_TYPE) if (!std::strcmp(a.id, id)) return a.path;
    const livery::TypeLine* l = livery::art(id); return l ? l->path : "";
}
float artWidth(const char* id) { for (const AeroType& a : AERO_TYPE) if (!std::strcmp(a.id, id)) return a.width; const livery::TypeLine* l = livery::art(id); return l ? l->width : 0; }
using Place = std::function<Vert(float, float)>;   // metres along and above the baseline
void mark(Kit& k, const char* id, float cap, const Place& at, int mat, float wide = 1, float cell = .006f) {
    As tag(k, aero_parts::OVERLAY);
    decal(k, outline(art(id), std::clamp(.00012f / cap, .0012f, .006f)), [&](float s, float h) { return at(s * cap * wide, h * cap); }, mat, cell / cap);
}
Place raise(Place p, float d) { return [p, d](float s, float h) { Vert v = p(s, h); v.p = v.p + v.n * d; return v; }; }
// Strip between two height curves.
void ribbon(Kit& k, const Place& at, std::function<float(float)> lo, std::function<float(float)> hi, float s0, float s1, int n, int mat) {
    As tag(k, aero_parts::OVERLAY);
    for (int i = 0; i < n; i++) { float a = lerp(s0, s1, i / float(n)), b = lerp(s0, s1, (i + 1) / float(n)); k.quad(at(a, lo(a)), at(b, lo(b)), at(b, hi(b)), at(a, hi(a)), mat); }
}
// Paint on a wing: area maps the unit square to (q, v).
void skin(Kit& k, const Wing& w, const std::function<UV(float, float)>& area, int na, int nb, int mat, float lift = .00016f) {
    As tag(k, aero_parts::OVERLAY);
    std::vector<Vert> g; g.reserve(size_t(na + 1) * (nb + 1));
    for (int i = 0; i <= na; i++) for (int j = 0; j <= nb; j++) { UV a = area(i / float(na), j / float(nb)); V n = w.N(a.u, a.v), p = w.P(a.u, a.v); g.push_back({p + n * lift, n, {a.v * w.span / WEAVE, len(p - w.P(0, a.v)) / WEAVE}}); }
    for (int i = 0; i < na; i++) for (int j = 0; j < nb; j++) { Vert* a = &g[size_t(i) * (nb + 1) + j]; k.quad(a[0], a[nb + 1], a[nb + 2], a[1], mat); }
}
// Lettering frame on the upper face of a spanwise wing, read from ahead: along +Y, up toward the trailing edge.
// v = (|y| - y0) / dy; the far side is reflected in position only, so the text itself is never mirrored.
Place onWing(const Wing& w, float y0, float dy, float start, float c0, float lift, bool reflect = true) {
    return [=](float s, float h) {
        float y = start + s, v = ((reflect ? std::abs(y) : y) - y0) / dy; Sec e = w.sec(v); float c = clamp01(c0 + h / len(e.te - e.le)), q = std::acos(1 - 2 * c) / PI;
        Vert r{w.P(q, v), w.N(q, v), {s, h}}; if (reflect && y < 0) { r.p.y = -r.p.y; r.n.y = -r.n.y; } r.p = r.p + r.n * lift; return r; };
}

// ---------------------------------------------------------------- hardware
void lathe(Kit& k, V c, V axis, const std::vector<K>& prof, int sides, int mat) {
    As tag(k, aero_parts::OTHER); axis = unit(axis); V u = unit(cross(axis, std::abs(axis.z) < .8f ? V{0, 0, 1} : V{1, 0, 0})), v = cross(axis, u);
    for (size_t r = 0; r + 1 < prof.size(); r++) for (int i = 0; i < sides; i++) {
        auto pt = [&](int s, size_t q) { float a = TAU * s / sides; V d = u * std::cos(a) + v * std::sin(a); float dr = prof[r + 1].x - prof[r].x, dh = prof[r + 1].y - prof[r].y;
            return Vert{c + d * prof[q].x + axis * prof[q].y, unit(d * dh - axis * dr), {a / TAU, float(q)}}; };
        k.quad(pt(i, r), pt(i + 1, r), pt(i + 1, r + 1), pt(i, r + 1), mat);
    }
}
void bolt(Kit& k, V p, V n, float r = .0032f) {
    lathe(k, p, n, {{r * 1.35f, -.0002f}, {r * 1.35f, .0003f}, {r, .0004f}, {r, r * .42f}, {r * .86f, r * .56f}, {r * .5f, r * .58f}}, 16, k.m.metal);
    lathe(k, p, n, {{r * .5f, r * .58f}, {r * .5f, r * .1f}, {.00001f, r * .1f}}, 6, k.m.dark);
}
void ellipsoid(Kit& k, V c, V r, int mat, int n = 28, int m = 14) {
    auto pt = [&](int a, int b) { float p = TAU * a / n, t = PI * (b / float(m) - .5f); V d{std::cos(t) * std::cos(p), std::cos(t) * std::sin(p), std::sin(t)};
        return Vert{c + d * r, unit({d.x / r.x, d.y / r.y, d.z / r.z}), {a * .1f, b * .1f}}; };
    for (int i = 0; i < n; i++) for (int j = 0; j < m; j++) k.quad(pt(i, j), pt(i + 1, j), pt(i + 1, j + 1), pt(i, j + 1), mat);
}
// Smooth body of revolution: r(t) along the axis, wide scales it sideways. The tail is closed by a flat disc.
void body(Kit& k, V c, V axis, float L, const std::function<float(float)>& r, float wide, int mat, int n = 48, int m = 40) {
    axis = unit(axis); V u = unit(cross(axis, {0, 0, 1})), v = cross(u, axis);
    auto P = [&](float a, float t) { return c + axis * (L * t) + (u * (std::cos(a) * wide) + v * std::sin(a)) * r(t); };
    auto pt = [&](int i, int j) { float a = TAU * i / n, t = .5f * (1 - std::cos(PI * j / m)), e = .002f; V p = P(a, t);
        V o = j ? unit(cross(P(a + .01f, t) - P(a - .01f, t), P(a, std::min(1.f, t + e)) - P(a, std::max(0.f, t - e)))) : -axis; if (j && dot(o, p - c - axis * (L * t)) < 0) o = -o; return Vert{p, o, {a * .02f, t * L}}; };
    for (int i = 0; i < n; i++) { for (int j = 0; j < m; j++) k.quad(pt(i, j), pt(i + 1, j), pt(i + 1, j + 1), pt(i, j + 1), mat);
        Vert a = pt(i, m), b = pt(i + 1, m); a.n = b.n = axis; k.put(a, b, {c + axis * L, axis, {}}, k.m.dark); }
}
void rod(Kit& k, V a, V b, float r, int mat) { float L = len(b - a); lathe(k, a, b - a, {{.00001f, 0}, {r, 0}, {r, L}, {.00001f, L}}, 14, mat); }

// A wing that follows a 3D path (r-vanes, boomerangs, fences). flow = chord direction.
struct PathWing { Curve c; std::function<float(float)> chord{}, inc{}, th{}; V flow{-1, 0, 0}; float cam = .06f; float side = 1; int nq = 16, nv = 64; bool r0 = true, r1 = true; std::function<float(float)> anchor{}; std::function<float(float)> camV{}; };
Wing make(const PathWing& p) {
    Wing w; w.nq = p.nq; w.nv = p.nv; w.round0 = p.r0; w.round1 = p.r1;
    w.sec = [p](float v) {
        V o = p.c.at(v), t = p.c.tan(v); t = unit(V{0, t.y, t.z}); if (len(t) < .5f) t = {0, 1, 0};
        V n = unit(cross(p.flow, t)) * p.side; float a = p.inc(v); V d = unit(p.flow * std::cos(a) + n * std::sin(a)); V m = unit(n * std::cos(a) - p.flow * std::sin(a));
        float c = p.chord(v), h = p.anchor ? p.anchor(v) : 0.f; return Sec{o - p.flow * (c * h), o - p.flow * (c * h) + d * c, m, (p.camV ? p.camV(v) : p.cam) * c, p.th(v)};
    };
    return w;
}
auto constant(float a) { return [a](float) { return a; }; }

// ================================================================ FRONT WING
namespace fw {
constexpr float YREF = .845f;
constexpr float AHEAD = .062f;    // the assembly is laid out in its own frame, then moved this far ahead
// Leading edge fixed by the 2018 rules: 1200 mm ahead of the axle at the centre line to 1000 mm at 900 mm out, tip rounded at 500 mm.
float xl(float y) { float a = std::abs(y); return (a < .1085f ? 1.1879f - (.5f - std::sqrt(.25f - a * a)) : 1.2000f - .22222f * a) - .0015f - .009f * ss(.68f, .84f, a) - AHEAD; }
float zl(float y) { return pchip({{0, .106f}, {.25f, .106f}, {.36f, .094f}, {.50f, .087f}, {.66f, .090f}, {.76f, .102f}, {.83f, .116f}, {.88f, .118f}}, y) + .034f * std::pow(std::max(0.f, 1 - (y - .764f) * (y - .764f) / (.050f * .050f)), 2.f); }   // arched tunnel mouth beside the endplate
// The flap stack sweeps down to meet the neutral section at y = .262, read from the front-on photographs.
float xt(float y) { return pchip({{.25f, .745f}, {.28f, .705f}, {.32f, .655f}, {.38f, .605f}, {.46f, .562f}, {.60f, .520f}, {.75f, .492f}, {.88f, .466f}}, y); }
float zt(float y) { return pchip({{.25f, .118f}, {.262f, .128f}, {.28f, .150f}, {.30f, .175f}, {.33f, .205f}, {.38f, .237f}, {.45f, .262f}, {.55f, .283f}, {.70f, .296f}, {.80f, .290f}, {.88f, .272f}}, y); }
float ph(float y) { return rad(pchip({{.25f, 8}, {.28f, 26}, {.33f, 44}, {.42f, 52}, {.52f, 55}, {.74f, 52}, {.88f, 40}}, y)); }
float yPlate(float x) { return pchip({{.44f, .8915f}, {.47f, .8835f}, {.50f, .8700f}, {.57f, .8490f}, {.655f, .837f}, {.80f, .825f}, {.955f, .833f}}, x); }
float lobe(float t) { float a = std::max(0.f, 1 - t * t); return a * a; }
// Endplate mid surface: leans out with height, dished ahead of the rear flare.
float plateY(float x, float z) { return std::min(.8968f, yPlate(x) + .020f * (z - .07f) - .015f * lobe((x - .605f) / .135f) * lobe((z - .200f) / .125f)); }
struct Sp { V p, t, n; };
Sp spine(float y, float t) {
    float X = xl(y), Z = zl(y), x3 = xt(y), z3 = zt(y), d = X - x3, a = ph(y), l = .33f * d;
    V p0{X, 0, Z}, p1{X - .40f * d, 0, Z - .014f}, p3{x3, 0, z3}, p2{x3 + l * std::cos(a), 0, z3 - l * std::sin(a)};
    float s = 1 - t; V p = p0 * (s * s * s) + p1 * (3 * s * s * t) + p2 * (3 * s * t * t) + p3 * (t * t * t);
    V q = unit((p1 - p0) * (3 * s * s) + (p2 - p1) * (6 * s * t) + (p3 - p2) * (3 * t * t)); p.y = y;
    return {p, q, {q.z, 0, -q.x}};   // flow runs -x, n points up/forward (pressure side)
}
struct El { float t0, t1, y0, th, tip; };
const El els[7] = {{0, .212f, .345f, .0125f, 0}, {.196f, .412f, .345f, .0110f, 0}, {.398f, .566f, .262f, .0092f, .034f}, {.553f, .700f, .265f, .0084f, .034f},
                   {.687f, .812f, .268f, .0076f, .034f}, {.799f, .912f, .272f, .0068f, .034f}, {.899f, 1.f, .276f, .0062f, .034f}};
constexpr float GAP = .0138f;   // mid line to mid line; measured open slot is 6.0 to 6.7 mm outboard
Wing element(int i) {
    El e = els[i]; Wing w; w.nv = 116; w.nq = 20; w.wrap = 5; w.round0 = i > 1; w.round1 = false;
    w.sec = [e, i](float v) {
        float y = lerp(e.y0, YREF, v), g = i == 0 ? 0 : GAP * ss(e.y0, e.y0 + .05f, y);
        Sp a = spine(y, e.t0), b = spine(y, e.t1), m = spine(y, .5f * (e.t0 + e.t1)); V le = a.p + a.n * g, te = b.p; V c = te - le, d = unit(c), n = unit(V{d.z, 0, -d.x});
        float cam = std::max(.0f, -dot(m.p + m.n * (g * .35f) - (le + te) * .5f, n)) + .018f * len(c), th = e.th;
        if (e.tip > 0) { float k = .35f + .65f * dome(y - e.y0, e.tip); V an = mix(le, te, .72f); le = mix(an, le, k); te = mix(an, te, .35f + .65f * k); cam *= k; th *= .35f + .65f * k; }
        return Sec{le, te, n, cam, th};
    };
    w.warp = [](V p, float v) { p.y += (plateY(p.x, p.z) - YREF) * ss(.70f, 1.f, v); return p; };
    w.prepare(); return w;
}
void build(Kit& k) {
    const Mats& m = k.m;
    { // neutral centre section blending into the outboard main plane
        One o(k); Wing w; w.nv = 150; w.nq = 30; w.wrap = 8; w.round0 = w.round1 = false;
        w.sec = [](float v) {
            float y = lerp(-.347f, .347f, v), a = std::abs(y), b = ss(.235f, .345f, a); V le{xl(a), y, zl(a)};
            Sp e = spine(std::max(a, .25f), .412f); V te = mix(V{.772f, y, .1085f}, V{e.p.x, y, e.p.z}, b); V d = unit(te - le);
            V mid = spine(std::max(a, .25f), .206f).p; float cam = lerp(.0015f, std::max(0.f, -dot(mid - (le + te) * .5f, V{d.z, 0, -d.x})) + .004f, b);
            return Sec{le, te, {0, 0, 1}, cam, lerp(.0145f, .0135f, b)};
        };
        As tag(k, aero_parts::FRONT_NEUTRAL); emit(k, w, m.silver, m.satin);
    }
    // Silver inboard, a run of diagonal lines, bare carbon outboard. Edges are span positions at mid stack.
    struct Band { float a, b; int mat; };
    const std::vector<Band> bands{{.556f, .562f, m.blue}, {.572f, .624f, m.teal}, {.629f, .634f, m.cyan}, {.641f, .650f, m.blue}, {.662f, 2, m.gloss}};
    auto paint = [&](const Wing& w, const El& e) { for (const Band& b : bands) skin(k, w, [=](float u, float v) {
        float q = lerp(-.26f, .990f, v), c = q > 0 ? .5f * (1 - std::cos(PI * q)) : 0, d = .085f * (lerp(e.t0, e.t1, c) - .5f), y = lerp(b.a + d, b.b > 1 ? YREF - .0004f : b.b + d, u); return UV{q, (y - e.y0) / (YREF - e.y0)}; },
        b.b > 1 ? 36 : 4, 22, b.mat); };
    for (int i = 0; i < 7; i++) {
        Wing w = element(i); { As tag(k, i < 2 ? aero_parts::FRONT_MAIN : aero_parts::FRONT_FLAP); emit(k, w, m.silver, m.satin); } w.prepare(); paint(w, els[i]);
        if (i >= 5) { // fuel and lubricant marks on the last two flaps, the same way round on both sides
            One o(k); const char* id = i == 6 ? "PETRONAS" : "SYNTIUM"; float width = .150f, cap = i == 6 ? .0200f : .0360f, wide = width / (cap * artWidth(id));
            for (float c : {-.446f, .446f}) mark(k, id, cap, onWing(w, els[i].y0, YREF - els[i].y0, c - .5f * width, i == 6 ? .30f : .13f, .00034f), m.black, wide, .004f);
        }
        // reinforcing ply at the endplate root, cloth at 45 degrees
        film(k, w, [](float v) { return .12f + .10f * (1 - v) * 9; }, constant(.93f), .915f, .992f, 8, 8, m.matte, .00025f, true);
        if (i >= 2) for (float q : {.42f, .66f}) bolt(k, w.P(q, .965f), w.N(q, .965f), .0026f);
        if (i == 6) { // trailing-edge Gurney
            Sheet g; g.nu = 80; g.nv = 2; g.front = g.back = m.satin; g.edge = m.cut; g.proj = 2; g.rim = 3; g.th = [](float, float) { return .0011f; };
            Wing ww = w; g.f = [ww](float u, float v) { float y = lerp(.06f, .995f, u); Sec s = ww.sec(y); V p = ww.P(.995f, y); return p + unit(s.n) * (.0085f * v - .0005f); }; emit(k, g);
        }
    }
    // slot separators: thin tabs across each slot
    for (float y : {.352f, .535f, .627f, .735f}) for (int i = 1; i < 7; i++) {
        if (y < els[i].y0 + .05f) continue;
        Sheet t; t.nu = 6; t.nv = 4; t.front = t.back = m.satin; t.edge = m.cut; t.proj = 1; t.th = [](float, float) { return .0014f; }; float c = els[i].t0;
        t.f = [=](float u, float v) { Sp s = spine(y, c + lerp(-.030f, .045f, u)); float h = lerp(-.0015f, .0175f - .004f * std::abs(u - .4f), v); V p = s.p + s.n * h; return p; }; emit(k, t);
    }
    // flap adjuster housing and screw
    { Sp s = spine(.590f, .66f); V c = s.p + s.n * .020f; ellipsoid(k, c, {.050f, .0072f, .017f}, m.gloss); bolt(k, c + V{-.006f, 0, .0165f}, {0, 0, 1}, .0036f);
      Sp e = spine(.590f, .90f); rod(k, c + V{-.030f, 0, .004f}, e.p + e.n * .012f, .0026f, m.metal); }

    // endplate: lacquered panel, dished then flared toward the tyre, with a slot ahead of its upright rear strip
    Sheet a; a.nu = 160; a.nv = 76; a.front = m.gloss; a.back = m.gloss; a.edge = m.cut; a.proj = 1; a.th = [](float, float) { return .0044f; };
    a.alongV = {{.815f, .0073f, .17f, .89f}};
    a.f = [](float u, float v) {
        auto ends = [](float t) { return t - .80f * std::sin(TAU * t) / TAU; };   // finer grid toward the rounded corners
        float p = ends(u), x = lerp(.950f, .452f, p), d = std::min(.950f - x, x - .452f), z = lerp(.068f, lerp(.283f, .318f, std::sin(.5f * PI * std::min(1.f, p / .74f))) - .012f * ss(.74f, 1.f, p) - .016f * (1 - dome(d, .016f)), ends(v)); return V{x, plateY(x, z), z}; };
    { As tag(k, aero_parts::FRONT_PLATE); emit(k, a); }
    { One o(k); for (float side : {-1.f, 1.f}) { // outer faces, each reading correctly from its own side
        auto panel = [=](float front, float width, float base) { return drape([=](float s, float h) { float x = side > 0 ? front - s : front - width + s, z = base + h; return V{x, side * plateY(x, z), z}; }, {0, side, 0}, .0026f); };
        mark(k, "IWC", .054f, panel(.905f, .054f * artWidth("IWC"), .197f), m.white); mark(k, "SCHAFFHAUSEN", .0165f, panel(.925f, .0165f * artWidth("SCHAFFHAUSEN"), .163f), m.white); } }
    // low fin on the outer face, growing out of the plate toward the flare
    { Sheet n; n.nu = 60; n.nv = 14; n.front = n.back = m.gloss; n.edge = m.cut; n.th = [](float, float v) { return lerp(.0040f, .0016f, v); };
      n.f = [](float u, float v) { float x = lerp(.765f, .545f, u), z = .122f + .026f * u * u, w = .040f * std::pow(std::sin(PI * std::min(.5f, .04f + .60f * u)), 1.3f) * (.55f + .45f * dome(1 - u, .22f)); return V{x - .030f * v * v * u, plateY(x, z) + .0008f + w * v, z + .010f * v * v * u}; }; emit(k, n); }
    // joint strip along the foot and a row of fixings through it
    for (int s : {-1, 1}) film(k, a, [](float u, float v) { return UV{lerp(.03f, .97f, u), lerp(.13f, .24f, v)}; }, 80, 3, m.matte, s);
    for (int i = 0; i < 9; i++) { float x = .930f - .056f * i; bolt(k, {x, plateY(x, .083f) + .0024f, .083f}, {0, 1, 0}, .0021f); }
    // foot: open-ended tube along the lower edge, its outer lip rolled back underneath
    Sheet f; f.nu = 120; f.nv = 44; f.front = f.back = m.gloss; f.edge = m.cut; f.th = [](float, float) { return .0026f; };
    f.f = [](float u, float v) { float x = lerp(.944f, .436f, u), in = yPlate(x) - .001f, out = lerp(.862f, .8965f, ss(0, .30f, u)); float h = lerp(.020f, .033f, ss(0, .40f, u)) - .010f * ss(.70f, 1.f, u); out = std::max(out, in + .012f); out = std::min(out, .8972f);
        float t = PI * 1.38f * v, c = .5f * (in + out), r = .5f * (out - in), low = t > PI ? .42f : 1.f; return V{x, c - r * std::cos(t), .068f + h * low * std::sin(t)}; };
    { As tag(k, aero_parts::FRONT_PLATE); emit(k, f); }

    // upper cascade: two elements tied to the endplate, inner end rolling down to the main plane
    for (int e = 0; e < 2; e++) {
        float dx = e ? -.066f : 0, dz = e ? .034f : 0, dy = e ? .010f : 0;
        float top = .230f; std::vector<V> c;
        c.push_back({.905f + dx, .6190f + dy, spine(.619f, .16f + .15f * e).p.z + .004f}); c.push_back({.902f + dx, .6195f + dy, .148f}); c.push_back({.899f + dx, .622f + dy, top - .044f + dz * .5f});
        c.push_back({.895f + dx, .6345f + dy, top - .014f + dz}); c.push_back({.890f + dx, .658f + dy, top + dz}); c.push_back({.878f + dx, .717f, top + .006f + dz}); c.push_back({.862f + dx, .78f, top + .004f + dz}); c.push_back({.850f + dx, .829f, top - .002f + dz});
        PathWing p{Curve(c)}; p.chord = [e](float v) { return (e ? .058f : .072f) * (.48f + .42f * ss(0, .34f, v) + .16f * ss(.3f, .8f, v)); }; p.inc = [e](float v) { return rad(lerp(e ? 10.f : 5.f, e ? -27.f : -17.f, ss(.28f, .62f, v))); };   // outwash on the leg, trailing edge up on the span
        p.camV = [](float v) { return lerp(.06f, -.07f, ss(.28f, .62f, v)); };
        p.th = constant(e ? .0034f : .0040f); p.nv = 130; p.nq = 16; p.r0 = p.r1 = false; p.side = 1; Wing w = make(p); emit(k, w, m.gloss, m.satin);
    }
    // twin canards behind the cascade
    for (int e = 0; e < 2; e++) { float z = e ? .266f : .234f, x = e ? .708f : .720f; PathWing p{Curve({{x - .012f, .742f, z - .004f}, {x, .775f, z}, {x + .006f, .835f, z + .003f}})};
        p.chord = [](float v) { return .054f * (.40f + .60f * dome(v, .35f)); }; p.inc = constant(rad(24)); p.side = -1; p.th = constant(.0032f); p.r1 = false; p.nv = 36; Wing w = make(p); emit(k, w, m.gloss); }
    // inner r-vane
    { std::vector<V> c{{.900f, .4680f, spine(.468f, .20f).p.z + .004f}, {.896f, .4680f, .150f}, {.892f, .4665f, .195f}, {.888f, .461f, .222f}, {.884f, .450f, .237f}, {.878f, .434f, .242f}};
      PathWing p{Curve(c)}; p.chord = [](float v) { return .078f * (.52f + .48f * ss(0, .45f, v)) * (.40f + .60f * dome(1 - v, .34f)); }; p.inc = [](float v) { return rad(lerp(-9.f, -15.f, v)); }; p.th = constant(.0036f); p.side = -1; p.r0 = false; p.nv = 60; Wing w = make(p); emit(k, w, m.gloss, m.satin); }
    // upright vane between them, swept aft and stopping short of the flap tops
    { Wing w; w.nq = 16; w.nv = 60; w.round0 = false; const float z0 = spine(.538f, .20f).p.z + .003f;
      w.sec = [z0](float v) { float z = lerp(z0, .264f, v), c = .066f * (.60f + .40f * ss(0, .4f, v)) * (.34f + .66f * dome(1 - v, .30f)), x = .884f - .050f * std::pow(v, 1.6f); return Sec{{x, .538f + .008f * v * v, z}, {x - c, .551f + .012f * v, z}, {0, 1, 0}, .0045f, .0034f}; }; emit(k, w, m.gloss); }
    // strakes under the main plane
    for (int i = 0; i < 3; i++) { float y = .475f + .115f * i; Sheet s; s.nu = 36; s.nv = 10; s.front = s.back = m.satin; s.edge = m.cut; s.proj = 1; s.th = [](float, float) { return .0024f; };
        s.f = [y](float u, float v) { float yy = y + .055f * u * u, t = lerp(.05f, .50f, u); Sp q = spine(yy, t); float hi = q.p.z - .0035f, lo = std::max(.058f, hi - .002f - .032f * ss(0, .25f, u)); return V{q.p.x, yy, lerp(lo, hi, v)}; }; emit(k, s); }
    // pylons: slotted pair each side in body silver, outer faces near the nose sides, heads buried in the nose
    for (int e = 0; e < 2; e++) { Wing w; w.nq = 18; w.nv = 30; w.round0 = w.round1 = false; w.teT = .0016f;
        w.sec = [e](float v) { float z = lerp(.108f, .286f, v), sweep = .070f * v * v + AHEAD * v; float a = (e ? .905f : .992f) - sweep, b = (e ? .800f : .912f) - sweep - .007f * v * v; float y = .075f + .004f * (1 - v) * (1 - v) + .002f * e; return Sec{{a, y, z}, {b, y + .003f, z}, {0, 1, 0}, .0012f, e ? .0105f : .0125f}; };
        { As tag(k, aero_parts::FRONT_PYLON); emit(k, w, m.silver); } }
}
} // namespace fw

// ================================================================ NOSE CAPE
namespace cape {
void build(Kit& k) {
    One o(k); const Mats& m = k.m; Sheet s; s.nu = 90; s.nv = 80; s.front = m.satin; s.back = m.gloss; s.edge = m.cut; s.th = [](float, float) { return .0042f; };
    s.f = [](float u, float v) { float x = lerp(.795f, .240f, u), w = pchip({{.24f, .218f}, {.32f, .209f}, {.45f, .180f}, {.62f, .122f}, {.795f, .086f}}, x), q = 2 * v - 1, a = std::abs(q);
        float mid = pchip({{.24f, .216f}, {.40f, .212f}, {.62f, .204f}, {.795f, .188f}}, x), drop = pchip({{.24f, .090f}, {.40f, .074f}, {.62f, .038f}, {.795f, .010f}}, x);
        return V{x - .030f * std::pow(a, 3.f) * (1 - u), q * w, mid - drop * std::pow(a, 2.7f) + .010f * std::sin(PI * a)}; };
    for (float c : {.13f, .20f, .80f, .87f}) s.alongU.push_back({c, .011f, .36f, .86f});
    emit(k, s); for (int g : {0, 1}) film(k, s, [g](float u, float v) { float e = lerp(.010f, .034f, v); return UV{lerp(.05f, .97f, u), g ? 1 - e : e}; }, 70, 2, m.matte, -1);
    k.mirror = true;
    Sheet r; r.nu = 30; r.nv = 6; r.front = r.back = m.gloss; r.edge = m.cut; r.proj = 1; r.th = [](float, float) { return .0040f; };
    r.f = [](float u, float v) { float x = lerp(.735f, .330f, u); return V{x, lerp(.052f, .095f, u), lerp(pchip({{.24f, .220f}, {.40f, .218f}, {.62f, .208f}, {.795f, .190f}}, x), pchip({{.20f, .345f}, {.60f, .290f}, {.80f, .268f}}, x), v)}; };
    emit(k, r);
}
} // namespace cape

// ================================================================ FLOOR
float floorTop(float x) { return .091f + .012f * (-x - .6f); }
namespace diff { constexpr float HALF = .512f; }   // half width beside the rear tyre, whose inner wall is at .544
namespace flr {
float le(float y) { return pchip({{0, -1.105f}, {.26f, -1.110f}, {.40f, -1.165f}, {.55f, -1.255f}, {.70f, -1.365f}, {.76f, -1.425f}, {.80f, -1.520f}}, y); }
float mid(float x) { return floorTop(x) - .0026f; }
void build(Kit& k) {
    const Mats& m = k.m; One o(k); auto th = [](float, float) { return .0052f; };
    k.mirror = true;
    // forward floor with edge slots. u runs aft, v outboard.
    Sheet a; a.nu = 130; a.nv = 56; a.front = a.back = m.satin; a.edge = m.cut; a.th = th;
    a.f = [](float u, float v) { float y = .800f * v, x = lerp(le(y), -2.930f, u); float lip = .020f * ss(.955f, 1.f, v) * ss(.06f, .20f, u), roll = -.010f * std::pow(1 - std::min(1.f, u / .035f), 2.f); return V{x, y, mid(x) + lip + roll}; };
    a.alongU = {{.888f, .0055f, .10f, .34f}, {.888f, .0055f, .37f, .62f}, {.930f, .0050f, .06f, .30f}, {.930f, .0050f, .33f, .56f}, {.930f, .0050f, .59f, .90f}};
    // a repeated centre would duplicate grid lines, so each run of slots is offset slightly across the floor
    for (size_t i = 0; i < a.alongU.size(); i++) a.alongU[i].c += .0145f * (i == 1) - .0f + .0135f * (i == 3) - .0125f * (i == 4);
    emit(k, a); film(k, a, [](float u, float v) { return UV{lerp(.12f, .995f, u), lerp(.970f, .994f, v)}; }, 110, 2, m.matte);
    // rear quarter with raked slots ahead of the tyre
    Sheet b; b.nu = 70; b.nv = 40; b.front = b.back = m.satin; b.edge = m.cut; b.th = th;
    b.f = [](float u, float v) { float y = .800f * v, s = ss(.62f, 1.f, v); float x1 = -3.345f + .070f * ss(.90f, 1.f, v) * ss(.5f, 1.f, u); float x = lerp(-2.9315f, x1, u) + .055f * s * std::sin(PI * u); return V{x, y, mid(x) + .020f * ss(.955f, 1.f, v) * (1 - .4f * u)}; };
    for (int i = 0; i < 9; i++) b.alongV.push_back({.13f + .092f * i, .0135f, .745f + .004f * i, .950f - .006f * i});
    emit(k, b); film(k, b, [](float u, float v) { return UV{lerp(.005f, .93f, u), lerp(.970f, .994f, v)}; }, 40, 2, m.matte);
    // inboard of the tyre
    Sheet c; c.nu = 64; c.nv = 24; c.front = c.back = m.satin; c.edge = m.cut; c.th = th; c.f = [](float u, float v) { float x = lerp(-3.346f, -3.550f, u), y = v * lerp(.566f, diff::HALF, ss(0, .19f, u)); return V{x, y, mid(x)}; }; emit(k, c);
    // step and reference plank
    { One q(k); Sheet p; p.nu = 60; p.nv = 24; p.front = p.back = m.matte; p.edge = m.cut; p.th = [](float, float) { return .004f; };
      p.f = [](float u, float v) { float g = std::min(1.f, u / .55f), h = std::max(0.f, (u - .55f) / .45f), x = -.430f - .325f * g * g - 2.765f * h, w = .105f + .145f * std::pow(1 - std::pow(1 - std::min(1.f, .02f + .98f * g), 2.2f), .60f); return V{x, (2 * v - 1) * w, floorTop(x) - .043f}; }; emit(k, p);
      // plank: 300 mm wide and 10 mm thick in two pieces, 50 mm corner radii. Skid places are authored; sizes follow Article 3.7.11.
      const float FRONT = -.430f, JOIN = -1.340f, REAR = -3.520f; auto under = [](float x, float y) { return V{x, y, floorTop(x) - .050f}; };
      auto fore = [=](float u, float v) { float a = .5f * PI * std::min(1.f, u / .2f), x = u < .2f ? FRONT - .050f * (1 - std::cos(a)) : lerp(FRONT - .050f, JOIN, (u - .2f) / .8f); return under(x, (2 * v - 1) * (.100f + .050f * std::sin(a))); };
      auto aft = [=](float u, float v) { return under(lerp(JOIN - .0012f, REAR, u), (2 * v - 1) * .150f); };
      auto plank = [&](std::function<V(float, float)> f, int nu, float perMetre, float u0, std::vector<float> ys) {
          Sheet b; b.nu = nu; b.nv = 14; b.front = b.back = m.matte; b.edge = m.cut; b.th = [](float, float) { return .010f; }; b.f = f; for (float y : ys) b.alongU.push_back({.5f + y / .300f, .019f / .300f, u0, u0 + .100f * perMetre}); emit(k, b);
          for (const Slot& t : b.alongU) { float e = .04f * std::min(.45f * (t.b - t.a), .12f * (t.b - t.a) + .004f); Sheet c; c.nu = 44; c.nv = 4; c.front = c.back = c.edge = m.metal; c.th = b.th; c.f = [=](float u, float v) { float q = lerp(t.a + e, t.b - e, u); return f(q, t.c + (2 * v - 1) * (t.w * slotOpen(t, q) - .0017f)); }; emit(k, c);
              for (int i = 0; i < 4; i++) { V d = c.f((i + .5f) / 4, .5f); d.z -= .005f; lathe(k, d, {0, 0, -1}, {{.0052f, -.0002f}, {.0052f, .00008f}, {.0030f, .00008f}}, 20, m.dark); lathe(k, d, {0, 0, -1}, {{.0030f, .00008f}, {.00001f, .00008f}}, 6, m.metal); } } };
      plank(fore, 60, .8f / .860f, .238f, {-.080f, 0, .080f}); plank(aft, 60, 1 / 2.1788f, .930f, {-.080f, .080f}); }
    Sheet w; w.nu = 40; w.nv = 6; w.front = w.back = m.matte; w.edge = m.cut; w.proj = 1; w.th = [](float, float) { return .006f; }; w.f = [](float u, float v) { float x = lerp(-1.10f, -3.52f, u); return V{x, .246f, lerp(floorTop(x) - .044f, floorTop(x) - .004f, v)}; }; emit(k, w);
    // splitter stay
    { One q(k); Wing s; s.nv = 16; s.nq = 14; s.round0 = s.round1 = false; s.sec = [](float v) { float z = lerp(.045f, .315f, v); return Sec{{-.505f - .05f * v, 0, z}, {-.665f - .02f * v, 0, z}, {0, 1, 0}, 0, .014f}; }; emit(k, s, m.gloss); }
    // small fences on the floor ahead of the rear tyre
    for (int i = 0; i < 4; i++) { float y = .600f + .040f * i; Sheet f; f.nu = 26; f.nv = 8; f.front = f.back = m.gloss; f.edge = m.cut; f.proj = 1; f.th = [](float, float) { return .0024f; };
        f.f = [y, i](float u, float v) { float x = lerp(-2.975f - .020f * i, -3.215f + .012f * i, u), h = .046f * std::pow(std::sin(PI * (.10f + .80f * u)), .7f); return V{x, y + .040f * u * u, floorTop(x) - .001f + h * v}; }; emit(k, f); }
    for (float x : {-1.75f, -2.1f, -2.45f, -2.8f}) bolt(k, {x, .675f, floorTop(x)}, {0, 0, 1}, .0034f);
}
} // namespace flr

// ================================================================ DIFFUSER
namespace diff {
// 2018 limits: starts 175 mm ahead of the axle, ends 350 mm behind it, ceiling no more than 175 mm above the reference plane.
constexpr float END = -4.048f;
float roof(float x) { float u = clamp01((-3.550f - x) / (-3.550f - END)); return floorTop(-3.55f) - .0026f + .127f * (u * u * (1.55f - .55f * u)); }
void build(Kit& k) {
    const Mats& m = k.m; { One o(k); Sheet s; s.nu = 44; s.nv = 90; s.front = m.gloss; s.back = m.satin; s.edge = m.cut; s.th = [](float, float) { return .0050f; };   // front is the underside
        s.f = [](float u, float v) { float x = lerp(-3.5515f, END, u), q = 2 * v - 1, a = std::abs(q); float w = HALF; float r = roof(x), side = std::pow(a, 14.f); return V{x, q * w, r - side * (r - floorTop(x)) * .55f + .012f * u * (1 - ss(.16f, .24f, a))}; }; emit(k, s);
        // plies on the ceiling, a lapped trailing edge above, and the screws that hold the strakes
        for (float u : {.34f, .66f}) film(k, s, [u](float a, float b) { return UV{u + .045f * b, lerp(.03f, .97f, a)}; }, 80, 2, m.satin, 1);
        film(k, s, [](float a, float b) { return UV{lerp(.925f, .985f, b), lerp(.03f, .97f, a)}; }, 80, 2, m.gloss, -1);
        for (int i = 0; i < 4; i++) for (float u : {.30f, .58f, .86f}) for (float side : {-1.f, 1.f}) { float y0 = .115f + .088f * i, y1 = .140f + .100f * i, t = (lerp(-3.5515f, END, u) + 3.47f) / -(.586f + .004f * i), v = .5f + .5f * side * lerp(y0, y1, t * t) / HALF;
            V p = s.f(u, v), n = unit(cross(s.f(u, v + .01f) - s.f(u, v - .01f), s.f(u + .01f, v) - s.f(u - .01f, v))); if (n.z < 0) n = -n; bolt(k, p + n * .0025f, n, .0024f); }
        // twin trailing-edge flaps following the roof outline
        for (int e = 0; e < 2; e++) { std::vector<V> c; for (int i = 0; i <= 24; i++) { float q = -1 + i / 12.f, a = std::abs(q); c.push_back({-4.043f - .015f * e, q * .494f, roof(END) + .010f + .012f * e - .044f * std::pow(a, 9.f)}); }
            PathWing p{Curve(c)}; p.chord = constant(e ? .017f : .023f); p.inc = constant(rad(e ? 44 : 32)); p.side = -1; p.th = constant(.0030f); p.nq = 12; p.nv = 120; Wing w = make(p); emit(k, w, m.gloss); }
    }
    // side walls and strakes
    Sheet w; w.nu = 40; w.nv = 14; w.front = w.back = m.gloss; w.edge = m.cut; w.proj = 1; w.th = [](float, float) { return .0042f; };
    w.f = [](float u, float v) { float x = lerp(-3.52f, -4.071f, u), hi = roof(std::max(x, END)) - .030f * (1 - ss(-4.072f, -4.030f, x)) + .006f * ss(0, .5f, u), lo = floorTop(x) - .048f + .030f * ss(.75f, 1.f, u); return V{x, HALF + .004f * (v - .5f), lerp(lo, hi, v)}; }; emit(k, w);
    for (int i = 0; i < 4; i++) { float y0 = .115f + .088f * i, y1 = .140f + .100f * i; Sheet s = w; s.nu = 40;
        s.f = [=](float u, float v) { float x = lerp(-3.47f, -4.056f - .004f * i, u), hi = x > -3.55f ? floorTop(x) - .003f : roof(std::max(x, END)) - .002f, lo = floorTop(x) - .046f + .055f * std::pow(ss(.70f, 1.f, u), 2.f); return V{x, lerp(y0, y1, u * u), lerp(lo, hi, v)}; }; s.th = [](float, float) { return .0030f; }; emit(k, s);
        // turned-out foot along the lower edge of each strake
        Sheet t = s; t.nv = 4; t.proj = 0; t.th = [](float, float) { return .0022f; }; auto g = s.f; t.f = [g](float u, float v) { V p = g(lerp(.10f, .985f, u), 0); return V{p.x, p.y + (.0135f * ss(0, .12f, u) * v), p.z + .0010f + .0022f * v * v}; }; emit(k, t); }
    // short fences hung from the ceiling between the strakes
    for (int i = 0; i < 4; i++) { float y0 = .086f + .090f * i, y1 = .092f + .1000f * i; Sheet s; s.nu = 30; s.nv = 8; s.front = s.back = m.gloss; s.edge = m.cut; s.proj = 1; s.th = [](float, float) { return .0022f; };
        s.f = [=](float u, float v) { float x = lerp(-3.780f, -4.056f, u), hi = roof(std::max(x, END)) - .002f, h = .052f * std::pow(ss(-.05f, .55f, u), .8f) - .016f * ss(.80f, 1.f, u); return V{x, lerp(y0, y1, u * u), lerp(hi - h, hi, v)}; }; emit(k, s); }
    // three arched turning vanes in each outer bay, between the last strake and the side wall
    auto bay = [](float x) { float u = (x + 3.47f) / -.598f; return lerp(.379f, .440f, u * u) + .0008f; };   // outer face of the last strake
    for (int i = 0; i < 3; i++) { Wing t; t.nq = 10; t.nv = 30; t.round0 = t.round1 = false; t.teT = .0012f; t.sec = [bay, i](float v) {
        float x = -4.018f - .009f * i, a = rad(20 + 4 * i), c = .030f, x1 = x - c * std::cos(a), z = .137f + .021f * i + .012f * std::sin(PI * v) - .010f * v;
        return Sec{{x, lerp(bay(x), .5100f, v), z}, {x1, lerp(bay(x1), .5100f, v), z + c * std::sin(a)}, {0, 0, 1}, .0022f, .0030f}; }; emit(k, t, m.gloss); }
}
} // namespace diff

// ================================================================ BARGEBOARDS
namespace barge {
void build(Kit& k) {
    const Mats& m = k.m;
    // main board: curved plan, stepped top edge, vertical slots toward the rear
    Tab plan{{-.470f, .272f}, {-.60f, .282f}, {-.76f, .325f}, {-.90f, .392f}, {-1.03f, .478f}, {-1.14f, .575f}};
    Sheet a; a.nu = 90; a.nv = 40; a.front = a.back = m.gloss; a.edge = m.cut; a.proj = 1; a.th = [](float, float) { return .0030f; };
    a.f = [plan](float u, float v) { float x = lerp(-.470f - .030f * v, -1.140f + .035f * v, u); float top = pchip({{-1.14f, .262f}, {-.98f, .322f}, {-.80f, .368f}, {-.62f, .372f}, {-.47f, .300f}}, x); return V{x, pchip(plan, x) + .030f * v * v, lerp(.052f, top, v)}; };
    for (int i = 0; i < 5; i++) a.alongV.push_back({.52f + .085f * i, .0085f, .30f - .02f * i, .955f});
    emit(k, a);
    // crescent pre-boards
    for (int i = 0; i < 3; i++) { Wing w; w.nq = 14; w.nv = 34; w.round0 = false; w.sec = [i](float v) { float z = lerp(.050f, .215f - .028f * i, v), x = -.545f - .050f * i - .040f * v * v, y = .318f + .042f * i, c = (.125f - .008f * i) * (1 - .35f * v * v) * (.30f + .70f * dome(1 - v, .30f)); return Sec{{x, y, z}, {x - c, y + (.034f + .008f * i) * c / .12f, z}, {0, 1, 0}, .010f, .0030f}; }; emit(k, w, m.gloss); }
    // layered swept footplates with raised trailing edges
    for (int i = 0; i < 6; i++) { float x0 = -.560f - .088f * i; std::vector<V> c; float reach = .640f + .026f * i;
        for (int j = 0; j <= 10; j++) { float t = j / 10.f; c.push_back({x0 - .330f * std::pow(t, 1.45f), lerp(.245f, reach, t), .047f + .0065f * i + .012f * t * t}); }
        PathWing p{Curve(c)}; p.chord = [](float v) { return .076f * (.60f + .40f * dome(1 - v, .22f)); }; p.inc = [](float v) { return rad(lerp(7.f, 19.f, v)); }; p.th = constant(.0046f); p.cam = .085f; p.side = -1; p.r0 = false; p.nq = 14; p.nv = 60; Wing w = make(p); emit(k, w, i & 1 ? m.satin : m.gloss, m.satin); w.prepare();
        // swept blade at the outer end of the forward plates only; the vanes behind stand clear
        if (i > 3) continue;
        V tip = c.back(); Wing f; f.nq = 14; f.nv = 44; f.round0 = false; f.sec = [tip, i](float v) { float z = lerp(tip.z - .003f, tip.z + .074f - .005f * i, v), l = .076f * (1 - .42f * v) * (.24f + .76f * dome(1 - v, .42f)), x = tip.x + .016f - .046f * std::pow(v, 1.5f), y = tip.y + .001f + .016f * v * v; return Sec{{x, y, z}, {x - l, y + .20f * l, z}, {0, 1, 0}, .07f * l, .0022f}; }; emit(k, f, m.gloss); }
    // boomerang: high horizontal wing that turns down into the footplate
    { std::vector<V> c{{-.735f, .268f, .404f}, {-.800f, .360f, .409f}, {-.885f, .470f, .411f}, {-.975f, .580f, .408f}, {-1.030f, .640f, .399f}, {-1.060f, .672f, .377f}, {-1.076f, .686f, .340f}, {-1.090f, .690f, .260f}, {-1.105f, .690f, .170f}, {-1.115f, .690f, .085f}};
      PathWing p{Curve(c)}; p.chord = [](float v) { return .078f - .012f * ss(.5f, .8f, v); }; p.inc = [](float v) { return rad(lerp(-6.f, 4.f, ss(.4f, .7f, v))); }; p.th = constant(.0062f); p.cam = -.05f; p.side = 1; p.nv = 130; p.nq = 18; p.r0 = p.r1 = false; Wing w = make(p); emit(k, w, m.gloss, m.satin);
      // second, trailing boomerang element
      for (auto& q : c) { q.x -= .083f; q.z += .010f * ss(.2f, .4f, q.z); } PathWing r = p; r.c = Curve(c); r.chord = [](float v) { return .046f - .008f * v; }; r.inc = [](float v) { return rad(lerp(-13.f, 8.f, ss(.4f, .7f, v))); }; r.th = constant(.0044f); Wing x = make(r); emit(k, x, m.satin); }
    // chassis canard: delta shelf on the tub
    { Sheet d; d.nu = 50; d.nv = 16; d.front = d.back = m.gloss; d.edge = m.cut; d.th = [](float, float) { return .0042f; }; d.f = [](float u, float v) { float x = lerp(-.480f, -.960f, u), w = .012f + .125f * std::pow(u, 1.25f), root = pchip({{-1.02f, .322f}, {-.90f, .312f}, {-.81f, .305f}, {-.72f, .293f}, {-.63f, .268f}, {-.54f, .236f}, {-.45f, .210f}}, x); return V{x - .060f * v * u, root + w * v, .452f - .012f * u + .016f * v * v * u}; }; emit(k, d); }
}
// Slim slat, broad upright vane with a cut-back lower corner, then the vane that rolls over the sidepod shoulder.
void vanes(Kit& k) {
    const Mats& m = k.m;
    for (int e = 0; e < 2; e++) { Wing w; w.nq = 18; w.nv = 46; w.round0 = false; w.nv = 70; w.sec = [e](float v) {
        if (!e) { float z = lerp(.096f, .318f, v), x = -1.112f - .046f * std::pow(v, 1.5f), c = .050f * (.36f + .64f * dome(1 - v, .30f)); return Sec{{x, .700f + .008f * v, z}, {x - c, .700f + .008f * v + .18f * c, z}, {0, 1, 0}, .004f, .0030f}; }
        float z = lerp(.096f, .450f, v), x = -1.268f + .088f * ss(0, .44f, v) - .050f * (1 - dome(1 - v, .13f)), b = -1.384f + .010f * (1 - dome(1 - v, .06f)), y = .724f + .010f * std::sin(PI * v); return Sec{{x, y - .10f * (x + 1.268f), z}, {b, y + .028f, z}, {0, 1, 0}, .007f, .0040f}; }; emit(k, w, m.gloss); }
    std::vector<V> c{{-1.395f, .770f, .098f}, {-1.402f, .778f, .20f}, {-1.412f, .782f, .32f}, {-1.420f, .777f, .425f}, {-1.424f, .762f, .478f}, {-1.424f, .730f, .515f}, {-1.418f, .680f, .535f}, {-1.400f, .580f, .551f}, {-1.375f, .470f, .560f}, {-1.350f, .345f, .562f}};
    PathWing p{Curve(c)}; p.chord = [](float v) { return .165f - .093f * ss(.35f, .62f, v); }; p.inc = [](float v) { return rad(lerp(-5.f, -3.f, ss(.38f, .6f, v))); }; p.th = constant(.0066f); p.cam = -.02f; p.side = -1; p.nq = 20; p.nv = 140; p.r0 = p.r1 = false; Wing w = make(p); emit(k, w, m.gloss); w.prepare();
    // outer face of the broad vane: teal and blue lines sweeping down and aft, with the drop over them
    One o(k); const float face = w.N(.5f, .15f).y > 0 ? 1.f : -1.f;
    auto outer = [&](float side, float front, float width) -> Place { return [=](float s, float h) {
        float x = side > 0 ? front - s : front - width + s, a = 0, b = .45f; for (int i = 0; i < 22; i++) { float c = .5f * (a + b); (w.sec(c).le.z < h ? a : b) = c; }
        Sec e = w.sec(a); float c = clamp01((e.le.x - x) / (e.le.x - e.te.x)), q = face * std::acos(1 - 2 * c) / PI; Vert r{w.P(q, a), w.N(q, a), {s, h}}; r.p.y *= side; r.n.y *= side; r.p = r.p + r.n * .00016f; return r; }; };
    for (float side : {-1.f, 1.f}) { Place line = outer(1, -1.402f, 0); if (side < 0) line = outer(-1, -1.402f, 0);   // s runs aft from the leading edge on the left, forward on the right
        struct L { float z, w; int mat; }; for (const L& l : {L{.372f, .0050f, m.blue}, L{.352f, .0085f, m.teal}, L{.334f, .0030f, m.cyan}, L{.312f, .0060f, m.teal}, L{.292f, .0030f, m.blue}}) {
            auto y = [=](float s, float d) { float t = std::abs(s) / .158f; return l.z - .085f * (1.35f * t - .35f * t * t) + d; }; ribbon(k, line, [=](float s) { return y(s, 0); }, [=](float s) { return y(s, l.w); }, side > 0 ? .002f : -.158f, side > 0 ? .158f : -.002f, 28, l.mat); }
        const float cap = .112f; Place d0 = outer(side, -1.438f, cap * artWidth("DROP_FIELD")), at = [d0](float s, float h) { return d0(s, h + .222f); };
        mark(k, "DROP_FIELD", cap, raise(at, .00012f), m.white); mark(k, "DROP_LINE", cap, raise(at, .00024f), m.teal); mark(k, "DROP_DOT", cap, raise(at, .00024f), m.teal); }
}
} // namespace barge

// ================================================================ REAR WING
namespace rw {
constexpr float YE = .4710f;
// Deep spoon section: from behind, its underside stands about as tall as the flap. The belly rises into each endplate.
Sec mainSec(float v) { float y = lerp(-YE, YE, v), a = std::abs(y), up = .014f * ss(.20f, .46f, a); return {{-3.880f, y, .752f + up}, {-4.1245f, y, .776f}, {0, 0, 1}, .050f - .020f * ss(.34f, .468f, a), .0285f}; }
// Upper edge dips to a V at the centre line.
Sec flapSec(float v) { float y = lerp(-.4665f, .4665f, v); V le{-4.1171f, y, .7905f}, te{-4.2225f, y, .8860f}; te = te - unit(te - le) * (.024f * std::pow(clamp01(1 - std::abs(y) / .095f), 1.35f)); return {le, te, unit({.671f, 0, .741f}), .0125f, .0115f}; }
float yEnd(float z) { return lerp(.417f, .4725f, ss(.485f, .585f, z)); }
// Front edge, trailing edge and louvre layout. A slot open at the top divides the plate from a pointed rear fin.
constexpr float CUT = .700f;                      // grid position of that slot; it stands upright at x = SLOT
constexpr float SLOT = -4.246f;
constexpr int LOUVRES = 4;
constexpr float PITCH = .0335f;
float louvreV(int i) { return .846f + PITCH * i; }
float louvreEnd(int i) { return .36f + .038f * i; }
// Bare lacquered carbon on the face seen from behind: end and trailing-edge plies, centre joint strap and its screws.
void backFace(Kit& k, const Wing& w, float half) {
    const Mats& m = k.m; auto Q = [](float c) { return -std::acos(1 - 2 * c) / PI; }; auto at = [half](float y) { return (y + half) / (2 * half); };
    film(k, w, constant(Q(.985f)), constant(Q(.895f)), .002f, .998f, 4, 90, m.satin, .00022f, true);
    for (float s : {-1.f, 1.f}) { float a = at(s * (half - .002f)), b = at(s * (half - .034f)); film(k, w, constant(Q(.885f)), constant(Q(.13f)), std::min(a, b), std::max(a, b), 26, 4, m.satin, .00022f, true); }
    film(k, w, constant(Q(.990f)), constant(Q(.10f)), at(-.0095f), at(.0095f), 34, 2, m.satin, .00050f, true);
    film(k, w, constant(Q(.992f)), constant(Q(.08f)), at(-.0011f), at(.0011f), 34, 1, m.cut, .00066f);
    for (float c : {.24f, .50f, .76f}) for (float y : {-.0062f, .0062f}) { float q = Q(c), v = at(y); V n = w.N(q, v); bolt(k, w.P(q, v) + n * .0005f, n, .0017f); }
    for (float c : {.30f, .62f}) for (float s : {-1.f, 1.f}) { float q = Q(c), v = at(s * (half - .017f)); V n = w.N(q, v); bolt(k, w.P(q, v) + n * .0002f, n, .0022f); }
}
float foot(float x) { return lerp(diff::roof(x) - .001f, .2895f, 1 - ss(-4.074f, -4.040f, x)); }
Sheet endplate(const Mats& m) {
    Sheet s; s.nu = 110; s.nv = 120; s.front = s.back = m.gloss; s.edge = m.cut; s.proj = 1; s.rim = 5; s.th = [](float, float) { return .0052f; };
    s.f = [](float u, float v) { float z = v < .2f ? lerp(foot(lerp(-3.902f, -4.172f, u)), .389f, v / .2f) : lerp(.262f, .897f, v);
        // front edge and straight raked rear edge follow the side-view limits of the 2018 rules, as in the photographs
        float a = -pchip({{.262f, 3.902f}, {.345f, 3.893f}, {.42f, 3.866f}, {.50f, 3.834f}, {.58f, 3.822f}, {.66f, 3.830f}, {.72f, 3.847f}, {.79f, 3.877f}, {.897f, 3.925f}}, z), b = std::max(-4.171f - .4333f * (z - .286f), -4.431f);
        float c = lerp(a + CUT * (b - a), SLOT, ss(.44f, .62f, z)), x = u < CUT ? lerp(a, c, u / CUT) : lerp(c, b, (u - CUT) / (1 - CUT));
        // the plate top runs level; the fin starts lower and climbs to its point
        float f = clamp01((u - CUT) / (1 - CUT)), top = u < CUT ? .004f : .030f * std::pow(1 - f, 1.5f);
        // each strip between louvres leans outboard at its lower edge, fading out where the cuts end
        float g = (v - louvreV(0)) / PITCH + .5f, i = std::floor(g), lean = 0; if (i >= 1 && i < LOUVRES) { float e = louvreEnd(int(i)); lean = .0095f * (.5f - (g - i)) * 2 * ss(e, e - .20f, u); }
        return V{x, yEnd(z) + .005f * f * ss(.5f, .62f, z) + lean, z - top * ss(.70f, 1.f, v)}; };
    for (int i = 0; i < LOUVRES; i++) s.alongU.push_back({louvreV(i), .0056f, -.2f, louvreEnd(i)});   // open at the front edge
    s.alongV = {{CUT, .0115f, .50f, 1.2f}, {.36f, .0095f, .050f, .245f}, {.47f, .0095f, .062f, .265f}, {.58f, .0095f, .076f, .285f}, {.69f, .0095f, .092f, .305f}};
    return s;
}
void fixed(Kit& k) {
    const Mats& m = k.m; {
        One o(k); Wing w; w.nq = 40; w.nv = 90; w.round0 = w.round1 = false; w.teT = .0016f; w.wrap = 12; w.sec = mainSec; { As tag(k, aero_parts::REAR_MAIN); emit(k, w, m.silver, m.gloss); } w.prepare(); backFace(k, w, YE);
        // curved lines at each end: along the nose first, then turning aft to the flap
        k.mirror = true; struct L { float o, w; int mat; };
        for (const L& l : {L{0, .0055f, m.blue}, L{.011f, .0110f, m.teal}, L{.028f, .0035f, m.cyan}, L{.039f, .0075f, m.teal}, L{.054f, .0045f, m.blue}}) skin(k, w, [l](float a, float b) {
            float o = l.o + l.w * b, c = std::min(.985f, .03f + .955f * std::pow(a, 1.35f) + 3 * o * (1 - a)), y = .463f - .110f * (1 - std::pow(1 - a, 2.2f)) - o; return UV{std::acos(1 - 2 * c) / PI, (y + YE) / (2 * YE)}; }, 60, 2, l.mat);
        k.mirror = false;
        // thin T-wing with drooped tips on a short fin where the engine cover ends, just ahead of the axle
        std::vector<V> c{{-3.652f, -.372f, .702f}, {-3.650f, -.367f, .720f}, {-3.646f, -.354f, .7325f}, {-3.641f, -.328f, .7368f}, {-3.637f, -.17f, .7376f}, {-3.636f, 0, .738f}}; for (int i = 4; i >= 0; i--) c.push_back({c[i].x, -c[i].y, c[i].z});
        PathWing p{Curve(c)}; p.side = -1; p.chord = constant(.044f); p.inc = [](float v) { float a = std::abs(2 * v - 1); return rad(7 * (1 - ss(.84f, .95f, a))); }; p.th = constant(.0042f); p.nv = 160; p.nq = 14; Wing s = make(p); { As tag(k, aero_parts::T_WING); emit(k, s, m.gloss); }
        Wing r; r.nq = 14; r.nv = 16; r.round0 = r.round1 = false; r.sec = [](float v) { float z = lerp(.575f, .738f, v); return Sec{{-3.610f - .030f * v, 0, z}, {-3.712f + .034f * v, 0, z}, {0, 1, 0}, 0, .0075f}; }; { As tag(k, aero_parts::T_WING); emit(k, r, m.gloss); }
        // pylon mast above the split
        Wing y; y.nq = 22; y.nv = 40; y.round0 = y.round1 = false; y.teT = .002f; y.sec = [](float v) { float z = lerp(.600f, .722f, v), b = v * v; return Sec{{-3.870f - .044f * b, 0, z}, {-3.995f - .018f * b, 0, z}, {0, 1, 0}, 0, .0225f}; }; { As tag(k, aero_parts::REAR_MOUNT); emit(k, y, m.gloss); }
        // actuator pod carried above the main plane on a short strut
        { As tag(k, aero_parts::REAR_MOUNT); body(k, {-3.890f, 0, .8360f}, {-1, 0, .03f}, .152f, [](float t) { return t < .36f ? .0310f * std::sqrt(std::max(0.f, 1 - (1 - t / .36f) * (1 - t / .36f))) : .0310f * (1 - .52f * ss(.36f, 1.f, t)); }, .86f, m.silver); }
        Wing d; d.nq = 18; d.nv = 18; d.round0 = d.round1 = false; d.teT = .0016f; d.sec = [](float v) { float z = lerp(.720f, .818f, v), b = 2 * std::abs(v - .55f); return Sec{{-3.918f + .010f * b * b, 0, z}, {-3.968f - .014f * b * b, 0, z}, {0, 1, 0}, 0, .0120f}; }; { As tag(k, aero_parts::REAR_MOUNT); emit(k, d, m.silver); }
    }
    for (int i = 0; i < 1; i++) { Wing l; l.nq = 20; l.nv = 46; l.round0 = l.round1 = false; l.teT = .002f; // legs straddling the exhaust
        l.sec = [](float v) { float z = lerp(.372f, .612f, v), y = pchip({{.37f, .072f}, {.44f, .087f}, {.50f, .0895f}, {.555f, .078f}, {.595f, .032f}, {.612f, .004f}}, z); return Sec{{-3.820f - .050f * v, y, z}, {-3.930f - .068f * v, y, z}, {0, 1, 0}, 0, .0170f}; }; { As tag(k, aero_parts::REAR_MOUNT); emit(k, l, m.gloss); } }
    Sheet e = endplate(m); { As tag(k, aero_parts::REAR_PLATE); emit(k, e); }
    { One o(k); for (float side : {-1.f, 1.f}) {
        auto face = [=](float out, float front, float width, float base) { return drape([=](float s, float h) { float x = side * out > 0 ? front - s : front - width + s, z = base + h; return V{x, side * yEnd(z), z}; }, {0, side * out, 0}, .0029f); };
        const float cap = .0830f, wide = .345f / (cap * artWidth("EPSON")); mark(k, "EPSON", cap, face(1, -3.884f, .345f, .678f), m.white, wide);
        const float d = .118f; Place at = face(-1, -3.985f, d * artWidth("DROP_FIELD"), .602f);   // inner face
        mark(k, "DROP_FIELD", d, at, m.white); mark(k, "DROP_LINE", d, raise(at, .00012f), m.teal); mark(k, "DROP_DOT", d, raise(at, .00012f), m.teal); } }
    // doubler ply round the foot, joint strip where the plate narrows
    for (int s : {-1, 1}) { film(k, e, [](float u, float v) { return UV{lerp(.03f, .97f, u), lerp(.012f, .040f, v)}; }, 60, 2, m.matte, s); film(k, e, [](float u, float v) { return UV{lerp(.02f, .78f, u), lerp(.440f, .462f, v)}; }, 60, 2, m.matte, s); }
    // strakes hanging where the plate narrows
    for (int i = 0; i < 6; i++) { float x = -3.965f - .046f * i; Wing w; w.nq = 12; w.nv = i == 5 ? 40 : 26; w.round1 = false; w.sec = [x, i](float v) { float z = lerp(i == 5 ? .388f : .442f + .006f * i, .592f, v), y = .4695f - .010f * std::pow(1 - v, 2.f), c = .040f * (.55f + .45f * dome(v, .5f)); return Sec{{x + .018f * v, y, z}, {x + .018f * v - c, y - .013f, z}, {0, 1, 0}, .0025f, .0022f}; }; { As tag(k, aero_parts::REAR_PLATE); emit(k, w, m.gloss); } }
    // screws along the main plane section, then the foot
    for (int i = 0; i < 8; i++) { float t = i / 7.f; bolt(k, {lerp(-3.900f, -4.110f, t), .4725f + .0026f, .7745f + .003f * t}, {0, 1, 0}, .0026f); }
    for (int i = 0; i < 6; i++) { float x = -3.920f - .043f * i; bolt(k, {x, yEnd(.279f) + .0029f, foot(x) + .017f}, {0, 1, 0}, .0026f); }
}
const V HINGE{-4.2121f, 0, .876f};
V turn(V p, float drs) { return rot(p, {0, 1, 0}, -.385f * clamp01(drs)); }
void flap(Kit& k) {   // closed position
    const Mats& m = k.m;
    { One o(k); Wing f; f.nq = 28; f.nv = 90; f.wrap = 6; f.round0 = f.round1 = false; f.teT = .0014f; f.sec = flapSec; { As tag(k, aero_parts::REAR_FLAP); emit(k, f, m.teal, m.gloss); } f.prepare(); backFace(k, f, .4665f);
      struct L { float y, w; int mat; }; for (float side : {-1.f, 1.f}) for (const L& l : {L{.4500f, .0075f, m.blue}, L{.4020f, .0070f, m.cyan}, L{.3520f, .0080f, m.blue}}) skin(k, f, [=](float a, float b) { float y = side * (l.y + .010f * (b - .5f)) + l.w * (a - .5f); return UV{lerp(-.18f, .985f, b), (y + .4665f) / .933f}; }, 1, 24, l.mat);
      const float cap = .100f, wide = .800f / (cap * artWidth("PETRONAS")); mark(k, "PETRONAS", cap, onWing(f, -.4665f, .933f, -.400f, .165f, .00034f, false), m.white, wide);
      Sheet g; g.nu = 60; g.nv = 2; g.front = g.back = m.satin; g.edge = m.cut; g.proj = 2; g.rim = 3; g.th = [](float, float) { return .0014f; }; g.f = [f](float u, float v) { Sec s = f.sec(u); return f.P(.995f, u) + unit(s.n) * (.0105f * v - .0005f); }; emit(k, g);
      for (float y : {-.013f, .013f}) { Sheet b; b.nu = 10; b.nv = 8; b.front = b.back = b.edge = m.metal; b.proj = 1; b.th = [](float, float) { return .0032f; }; b.f = [y](float u, float v) { V a = mix({-4.1141f, y, .7965f}, {-4.1575f, y, .835f}, u); return a + V{.671f, 0, .741f} * (.030f * v * (1 - .55f * std::abs(2 * u - 1)) + .001f); }; { As tag(k, aero_parts::REAR_MOUNT); emit(k, b); } } }
    for (V p : {V{HINGE.x, .4650f, HINGE.z}}) lathe(k, p, {0, 1, 0}, {{.00001f, -.002f}, {.0085f, -.002f}, {.0085f, .0125f}, {.0065f, .0140f}, {.00001f, .0140f}}, 20, m.metal);
}
void actuator(Kit& k, float drs) {
    const Mats& m = k.m; V eye = HINGE + turn(V{-4.1195f, 0, .8305f} - HINGE, drs);
    One o(k); V root{-4.026f, 0, .8405f}; rod(k, root, mix(root, eye, .55f), .0062f, m.dark); rod(k, mix(root, eye, .5f), eye, .0040f, m.metal); lathe(k, eye - V{0, .0165f, 0}, {0, 1, 0}, {{.00001f, 0}, {.0046f, 0}, {.0046f, .033f}, {.00001f, .033f}}, 16, m.metal);
}
} // namespace rw

Mats materials(Scene& s) {
    Mats m;
    m.gloss = s.mat({.0085f, .0089f, .0098f}, .075f, 0, CARBON, 1.f, {}, CLOTH);   // roughness here is the lacquer's
    m.satin = s.mat({.0105f, .0109f, .0118f}, .22f, 0, CARBON, .55f, {}, CLOTH);
    m.matte = s.mat({.0160f, .0162f, .0168f}, .55f, 0, CARBON, 0, {}, CLOTH);
    m.cut = s.mat({.0070f, .0070f, .0076f}, .34f, 0, PLAIN, .45f);
    m.teal = s.mat({.004f, .400f, .345f}, .26f, .62f, PAINT, 1);
    m.silver = s.mat({.560f, .585f, .600f}, .26f, .72f, PAINT, 1);
    m.metal = s.mat({.46f, .44f, .41f}, .30f, 1, STEEL);
    m.dark = s.mat({.020f, .020f, .022f}, .45f, .6f, STEEL);
    m.white = s.mat({.80f, .82f, .82f}, .30f, 0, PAINT, 1);
    m.blue = s.mat({.010f, .095f, .420f}, .26f, .45f, PAINT, 1);
    m.cyan = s.mat({.110f, .560f, .640f}, .26f, .45f, PAINT, 1);
    m.black = s.mat({.0060f, .0062f, .0068f}, .30f, 0, PAINT, 1);
    return m;
}
std::vector<unsigned char> fixedTags, flapTags;   // filled with the parts below
const std::vector<Tri>& fixedParts() {      // everything except the DRS flap is pose independent
    static const std::vector<Tri> cached = [] {
        Scene s; Kit k{s, materials(s)};
        using namespace aero_parts;
        { As tag(k, OTHER); fw::build(k); for (Tri& t : s.tris) for (Vert* v : {&t.a, &t.b, &t.c}) v->p.x += fw::AHEAD;
          cape::build(k); }
        { As tag(k, FLOOR); flr::build(k); } { As tag(k, DIFFUSER); diff::build(k); } { As tag(k, BARGEBOARD); barge::build(k); barge::vanes(k); } { As tag(k, OTHER); rw::fixed(k); }
        fixedTags = std::move(k.part); return std::move(s.tris);
    }();
    return cached;
}
const std::vector<Tri>& flapParts() {
    static const std::vector<Tri> cached = [] { Scene s; Kit k{s, materials(s)}; { As tag(k, aero_parts::OTHER); rw::flap(k); } flapTags = std::move(k.part); return std::move(s.tris); }();
    return cached;
}
} // namespace aerokit

aero_parts::Part aero_parts::of(size_t i) {
    using namespace aerokit; const size_t a = fixedParts().size(), b = a + flapParts().size();
    return i < a ? Part(fixedTags[i]) : i < b ? Part(flapTags[i - a]) : REAR_MOUNT;   // the actuator rod comes last
}
aero_parts::Panel aero_parts::rearFlap() { const aerokit::Sec c = aerokit::rw::flapSec(.5f); return {c.le, c.te, c.n, .4665f}; }

void aero(Scene& s, const Pose& p) {
    using namespace aerokit;
    const Mats m = materials(s); const int base = m.gloss;
    const auto& f = fixedParts(); s.tris.reserve(s.tris.size() + f.size() + 60000);
    for (Tri t : f) { t.mat += base; s.tris.push_back(t); }
    for (Tri t : flapParts()) { t.mat += base; for (Vert* v : {&t.a, &t.b, &t.c}) { v->p = rw::HINGE + rw::turn(v->p - rw::HINGE, p.drs); v->n = rw::turn(v->n, p.drs); } s.tris.push_back(t); }
    Kit k{s, m}; rw::actuator(k, p.drs);
}
