// Anonymous helmeted driver: sculpted helmet, suit, harness, articulated arms and gloves.
// Authored reconstruction. No real person, team livery or signature helmet is represented.
// Static sculpts are signed-distance fields meshed once; per-frame work is IK, bending and transforms.
// Topology is identical for every Pose, so motion keys can share one index layout.
#include "scene.h"
#include "wheel_mount.h"
#include "driver_head.h"
#include "wrist_lab/pilot_sleeve.h"
#include "glove_cuff.h"
#ifndef PILOT_NO_RIG
#include "pilot_rig.h"
#else
static const short RIG[61][55] = {}; // the fitting tool runs before the table exists
#endif
#include <unordered_map>

namespace pilotrig {

// ---------------------------------------------------------------- materials
enum Role {
    H_WHITE, H_SILVER, H_PIPE, H_VISOR, H_STRIP, H_GASKET, H_CARBON, H_BLACK, STEELM, DARKM,
    G_WHITE, G_PALM, G_PAD, G_FRAY, G_PRINT, G_LABEL, THREAD, THREAD_T,
    S_WHITE, S_TEAL, S_GREY, S_PIPE, BELT, BELT_E, KNIT, BLACKF, HOSE, ROLES
};

// ---------------------------------------------------------------- maths
static float cl(float a, float lo, float hi) { return std::min(hi, std::max(lo, a)); }
static float sst(float a, float b, float x) { float t = cl((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t); }
static float lerp(float a, float b, float t) { return a + (b - a) * t; }
static float smin(float a, float b, float k) { // cubic: C2 blend, so reflections stay continuous
    float h = std::max(k - std::abs(a - b), 0.f) / k;
    return std::min(a, b) - h * h * h * k * (1.f / 6);
}
static float smax(float a, float b, float k) { return -smin(-a, -b, k); }
static float ell(V p, V c, V r) {
    p = p - c;
    V a{p.x / r.x, p.y / r.y, p.z / r.z}, b{a.x / r.x, a.y / r.y, a.z / r.z};
    float k0 = len(a), k1 = len(b);
    return k1 < 1e-6f ? -std::min({r.x, r.y, r.z}) : k0 * (k0 - 1) / k1;
}
static float cone(V p, V a, V b, float ra, float rb) {
    V ab = b - a;
    float t = cl(dot(p - a, ab) / dot(ab, ab), 0, 1);
    return len(p - a - ab * t) - lerp(ra, rb, t);
}
static float rbox2(float x, float y, float hx, float hy, float r) {
    float a = std::abs(x) - hx + r, b = std::abs(y) - hy + r;
    return std::hypot(std::max(a, 0.f), std::max(b, 0.f)) + std::min(std::max(a, b), 0.f) - r;
}
static float hash(int x, int y, int z) {
    uint32_t h = uint32_t(x) * 374761393u + uint32_t(y) * 668265263u + uint32_t(z) * 2147483647u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return float((h ^ (h >> 16)) & 0xffffff) / 16777215.f;
}
static float noise(V p) { // 0..1 value noise, quintic
    int x = int(std::floor(p.x)), y = int(std::floor(p.y)), z = int(std::floor(p.z));
    auto q = [](float t) { return t * t * t * (t * (t * 6 - 15) + 10); };
    float u = q(p.x - x), v = q(p.y - y), w = q(p.z - z);
    auto e = [&](int j, int k) { return lerp(hash(x, y + j, z + k), hash(x + 1, y + j, z + k), u); };
    return lerp(lerp(e(0, 0), e(1, 0), v), lerp(e(0, 1), e(1, 1), v), w);
}
struct Frame { // columns plus origin; may be mirrored
    V x{1.f, 0, 0}, y{0, 1, 0}, z{0, 0, 1}, o;
    V dir(V v) const { return x * v.x + y * v.y + z * v.z; }
    V pt(V v) const { return o + dir(v); }
};
static Frame facing(V o, V n, V hint) { // z = n
    Frame f; f.o = o; f.z = unit(n);
    f.x = unit(hint - f.z * dot(hint, f.z));
    if (len(f.x) < .5f) f.x = unit(cross(f.z, std::abs(f.z.z) < .8f ? V{0, 0, 1} : V{0, 1, 0}));
    f.y = cross(f.z, f.x);
    return f;
}
static std::vector<V> spline(const std::vector<V>& c, int per, bool closed = false) {
    std::vector<V> o;
    int n = int(c.size()), seg = closed ? n : n - 1;
    auto g = [&](int i) { return closed ? c[(i + n) % n] : c[std::min(std::max(i, 0), n - 1)]; };
    for (int i = 0; i < seg; i++) for (int k = 0; k < per; k++) {
        float t = k / float(per), t2 = t * t, t3 = t2 * t;
        V a = g(i - 1), b = g(i), d = g(i + 1), e = g(i + 2);
        o.push_back((b * 2 + (d - a) * t + (a * 2 - b * 5 + d * 4 - e) * t2 + (b * 3 - a - d * 3 + e) * t3) * .5f);
    }
    o.push_back(closed ? o[0] : c.back());
    return o;
}
static std::vector<V> resample(const std::vector<V>& p, int n) { // equal arc length, n points
    std::vector<float> s(p.size(), 0);
    for (size_t i = 1; i < p.size(); i++) s[i] = s[i - 1] + len(p[i] - p[i - 1]);
    std::vector<V> o; size_t k = 1;
    for (int i = 0; i < n; i++) {
        float t = s.back() * i / (n - 1);
        while (k + 1 < p.size() && s[k] < t) k++;
        o.push_back(mix(p[k - 1], p[k], cl((t - s[k - 1]) / std::max(1e-9f, s[k] - s[k - 1]), 0, 1)));
    }
    return o;
}

// ---------------------------------------------------------------- fields and meshes
template <class F> V grad(const F& f, V p, float e = .0003f) {
    return V{f(p + V{e, 0, 0}) - f(p - V{e, 0, 0}), f(p + V{0, e, 0}) - f(p - V{0, e, 0}),
             f(p + V{0, 0, e}) - f(p - V{0, 0, e})} / (2 * e);
}
template <class F> V project(const F& f, V p, int it = 6, float cap = .01f) {
    for (int i = 0; i < it; i++) {
        V g = grad(f, p);
        V d = g * (f(p) / std::max(.05f, dot(g, g)));
        float l = len(d);
        p -= l > cap ? d * (cap / l) : d;
        if (l < 2e-7f) break;
    }
    return p;
}
struct Mesh {
    std::vector<V> p, n;
    std::vector<UV> uv;
    std::vector<std::array<int, 3>> f;
    std::vector<int> m;
};
struct Part { // final renderable: unique vertices, indexed
    std::vector<Vert> v;
    std::vector<std::array<int, 3>> f;
    std::vector<int> m;
};
template <class F> Mesh sculpt(const F& f, V lo, V hi, float h, int mat = 0) { // surface nets + Newton
    int nx = int((hi.x - lo.x) / h) + 2, ny = int((hi.y - lo.y) / h) + 2, nz = int((hi.z - lo.z) / h) + 2;
    std::vector<float> s(size_t(nx) * ny * nz);
    auto id = [&](int i, int j, int k) { return (size_t(k) * ny + j) * nx + i; };
    auto at = [&](int i, int j, int k) { return lo + V{float(i), float(j), float(k)} * h; };
    const int B = 6;
    for (int k = 0; k < nz; k += B) for (int j = 0; j < ny; j += B) for (int i = 0; i < nx; i += B) {
        float c = f(at(i, j, k) + V{h, h, h} * ((B - 1) * .5f));
        bool far = std::abs(c) > h * (B * .87f + 1.5f) * 1.45f;
        for (int c2 = k; c2 < std::min(k + B, nz); c2++) for (int b = j; b < std::min(j + B, ny); b++)
            for (int a = i; a < std::min(i + B, nx); a++) s[id(a, b, c2)] = far ? c : f(at(a, b, c2));
    }
    Mesh o;
    std::vector<int> cell(s.size(), -1);
    for (int k = 0; k + 1 < nz; k++) for (int j = 0; j + 1 < ny; j++) for (int i = 0; i + 1 < nx; i++) {
        float c[8]; int in = 0;
        for (int q = 0; q < 8; q++) { c[q] = s[id(i + (q & 1), j + ((q >> 1) & 1), k + (q >> 2))]; in += c[q] < 0; }
        if (in == 0 || in == 8) continue;
        V sum; int cnt = 0;
        for (int a = 0; a < 8; a++) for (int ax = 1; ax < 8; ax <<= 1) {
            int b = a | ax;
            if (b == a || (c[a] < 0) == (c[b] < 0)) continue;
            V pa{float(a & 1), float((a >> 1) & 1), float(a >> 2)}, pb{float(b & 1), float((b >> 1) & 1), float(b >> 2)};
            sum += mix(pa, pb, c[a] / (c[a] - c[b])); cnt++;
        }
        cell[id(i, j, k)] = int(o.p.size());
        o.p.push_back(at(i, j, k) + sum * (h / cnt));
    }
    for (V& p : o.p) p = project(f, p, 5, h * .6f);
    for (V& p : o.p) o.n.push_back(unit(grad(f, p)));
    auto quad = [&](size_t a, size_t b, size_t c, size_t d, bool flip) {
        int q[4] = {cell[a], cell[b], cell[c], cell[d]};
        if (q[0] < 0 || q[1] < 0 || q[2] < 0 || q[3] < 0) return;
        if (flip) std::swap(q[1], q[3]);
        if (len(o.p[q[0]] - o.p[q[2]]) < len(o.p[q[1]] - o.p[q[3]])) {
            o.f.push_back({q[0], q[1], q[2]}); o.f.push_back({q[0], q[2], q[3]});
        } else { o.f.push_back({q[0], q[1], q[3]}); o.f.push_back({q[1], q[2], q[3]}); }
    };
    for (int k = 1; k + 1 < nz; k++) for (int j = 1; j + 1 < ny; j++) for (int i = 1; i + 1 < nx; i++) {
        bool a = s[id(i, j, k)] < 0;
        if (a != (s[id(i + 1, j, k)] < 0)) quad(id(i, j - 1, k - 1), id(i, j, k - 1), id(i, j, k), id(i, j - 1, k), !a);
        if (a != (s[id(i, j + 1, k)] < 0)) quad(id(i - 1, j, k - 1), id(i - 1, j, k), id(i, j, k), id(i, j, k - 1), !a);
        if (a != (s[id(i, j, k + 1)] < 0)) quad(id(i - 1, j - 1, k), id(i, j - 1, k), id(i, j, k), id(i - 1, j, k), !a);
    }
    o.m.assign(o.f.size(), mat);
    return o;
}
// Insert an exact edge loop where g(p)==level, staying on the base surface.
using Segs = std::vector<std::pair<int, int>>;
template <class S, class G> Segs cut(Mesh& a, const S& base, const G& g, float level) {
    Segs segs;
    std::vector<float> s(a.p.size());
    for (size_t i = 0; i < s.size(); i++) { s[i] = g(a.p[i]) - level; if (std::abs(s[i]) < 2e-5f) s[i] = 0; }
    std::unordered_map<uint64_t, int> made;
    auto edge = [&](int i, int j) {
        uint64_t k = (uint64_t(std::min(i, j)) << 32) | uint32_t(std::max(i, j));
        auto it = made.find(k); if (it != made.end()) return it->second;
        float t = s[i] / (s[i] - s[j]);
        V p = mix(a.p[i], a.p[j], t), p0 = p, n = unit(mix(a.n[i], a.n[j], t));
        float lim = len(a.p[i] - a.p[j]) * .3f;
        for (int q = 0; q < 2; q++) {
            V d = grad(g, p, .0002f); d = d - n * dot(d, n);
            float l2 = dot(d, d); if (l2 < .01f) break;
            p -= d * ((g(p) - level) / l2);
            V b = grad(base, p); p -= b * (base(p) / std::max(.05f, dot(b, b)));
        }
        if (len(p - p0) > lim) p = p0;
        a.p.push_back(p); a.n.push_back(unit(grad(base, p)));
        return made[k] = int(a.p.size()) - 1;
    };
    std::vector<std::array<int, 3>> f; std::vector<int> m;
    f.reserve(a.f.size() + 4096); m.reserve(a.f.size() + 4096);
    for (size_t t = 0; t < a.f.size(); t++) {
        auto q = a.f[t]; int mm = a.m[t];
        auto add = [&](int x, int y, int z) { f.push_back({x, y, z}); m.push_back(mm); };
        int pos = 0, neg = 0;
        for (int i : q) { pos += s[i] > 0; neg += s[i] < 0; }
        if (!pos || !neg) { add(q[0], q[1], q[2]); continue; }
        if (pos == 1 && neg == 1) {
            int r = s[q[0]] == 0 ? 0 : s[q[1]] == 0 ? 1 : 2;
            int z = q[r], x = q[(r + 1) % 3], y = q[(r + 2) % 3], e = edge(x, y);
            add(z, x, e); add(z, e, y); segs.push_back({z, e}); continue;
        }
        int r = 0;
        for (int i = 0; i < 3; i++) if ((pos == 1 && s[q[i]] > 0) || (neg == 1 && s[q[i]] < 0)) r = i;
        int x = q[r], y = q[(r + 1) % 3], z = q[(r + 2) % 3], e = edge(x, y), g2 = edge(x, z);
        add(x, e, g2); add(e, y, z); add(e, z, g2); segs.push_back({e, g2});
    }
    a.f.swap(f); a.m.swap(m);
    return segs;
}
template <class S, class G> void cuts(Mesh& a, const S& b, const G& g, std::initializer_list<float> l) { for (float x : l) cut(a, b, g, x); }

// Join cut segments into polylines on the surface; closed loops repeat their first point.
static std::vector<std::vector<V>> chains(const Mesh& a, const Segs& s, float minLen) {
    std::unordered_map<int, std::vector<int>> at;
    for (size_t i = 0; i < s.size(); i++) { at[s[i].first].push_back(int(i)); at[s[i].second].push_back(int(i)); }
    std::vector<char> used(s.size(), 0); std::vector<std::vector<V>> out;
    auto walk = [&](int v, int e) {
        std::vector<int> c{v};
        for (;;) {
            used[e] = 1; v = s[e].first == v ? s[e].second : s[e].first; c.push_back(v);
            auto& n = at[v]; e = -1; if (n.size() == 2) for (int k : n) if (!used[k]) e = k;
            if (e < 0) break;
        }
        std::vector<V> p; float L = 0; for (int i : c) { if (!p.empty()) L += len(a.p[i] - p.back()); p.push_back(a.p[i]); }
        if (L >= minLen) out.push_back(p);
    };
    for (size_t i = 0; i < s.size(); i++) if (!used[i]) { if (at[s[i].first].size() != 2) walk(s[i].first, int(i)); else if (at[s[i].second].size() != 2) walk(s[i].second, int(i)); }
    for (size_t i = 0; i < s.size(); i++) if (!used[i]) walk(s[i].first, int(i));
    return out;
}
static std::vector<V> relax(std::vector<V> p, float step, int it) {
    float L = 0; for (size_t i = 1; i < p.size(); i++) L += len(p[i] - p[i - 1]);
    bool loop = len(p[0] - p.back()) < 1e-7f; p = resample(p, std::max(8, int(L / step))); int n = int(p.size());
    for (int k = 0; k < it; k++) {
        auto q = p;
        for (int i = 1; i + 1 < n; i++) q[i] = p[i] * .5f + (p[i - 1] + p[i + 1]) * .25f;
        if (loop) q[0] = q[n - 1] = p[0] * .5f + (p[1] + p[n - 2]) * .25f;
        p.swap(q);
    }
    return p;
}
// Convert to renderable vertices with creased normals. Uses the analytic normal where the surface is undisturbed.
static void finish(Part& out, const Mesh& a, float creaseDeg = 38) {
    const float cc = std::cos(creaseDeg * PI / 180);
    size_t nv = a.p.size();
    std::vector<V> fn(a.f.size());
    std::vector<int> start(nv + 1, 0);
    for (size_t t = 0; t < a.f.size(); t++) {
        auto& q = a.f[t]; fn[t] = cross(a.p[q[1]] - a.p[q[0]], a.p[q[2]] - a.p[q[0]]);
        for (int i : q) start[i + 1]++;
    }
    for (size_t i = 0; i < nv; i++) start[i + 1] += start[i];
    std::vector<int> adj(a.f.size() * 3), fill(start.begin(), start.end() - 1);
    for (size_t t = 0; t < a.f.size(); t++) for (int i : a.f[t]) adj[fill[i]++] = int(t);
    std::unordered_map<uint64_t, std::vector<int>> variants; variants.reserve(nv * 2);
    for (size_t t = 0; t < a.f.size(); t++) {
        auto& q = a.f[t];
        if (dot(fn[t], fn[t]) < 1e-23f) continue;
        V u = unit(fn[t]);
        V ax{std::abs(u.x), std::abs(u.y), std::abs(u.z)};
        int proj = ax.x > ax.y && ax.x > ax.z ? 0 : ax.y > ax.z ? 1 : 2;
        std::array<int, 3> r;
        for (int c = 0; c < 3; c++) {
            int i = q[c]; V s;
            for (int k = start[i]; k < start[i + 1]; k++) if (dot(unit(fn[adj[k]]), u) > cc) s += fn[adj[k]];
            s = unit(s); if (len(s) < .5f) s = u;
            if (!a.n.empty() && dot(s, a.n[i]) > .9990f) s = a.n[i];
            V p = a.p[i];
            UV w = !a.uv.empty() ? a.uv[i] : proj == 0 ? UV{p.y, p.z} : proj == 1 ? UV{p.x, p.z} : UV{p.x, p.y};
            auto& list = variants[(uint64_t(i) << 2) | uint64_t(a.uv.empty() ? proj : 0)];
            int hit = -1;
            for (int k : list) if (dot(out.v[k].n, s) > .99995f) { hit = k; break; }
            if (hit < 0) { hit = int(out.v.size()); out.v.push_back({p, s, w}); list.push_back(hit); }
            r[c] = hit;
        }
        out.f.push_back(r); out.m.push_back(a.m[t]);
    }
}
[[maybe_unused]] static void append(Part& o, const Part& a, const Frame& x) {
    int b = int(o.v.size()); bool flip = dot(cross(x.x, x.y), x.z) < 0;
    for (auto& v : a.v) o.v.push_back({x.pt(v.p), unit(x.dir(v.n)), v.uv});
    for (auto q : a.f) { if (flip) std::swap(q[1], q[2]); o.f.push_back({q[0] + b, q[1] + b, q[2] + b}); }
    o.m.insert(o.m.end(), a.m.begin(), a.m.end());
}

// ---------------------------------------------------------------- small hard parts
static void grid(Mesh& a, const std::vector<V>& p, const std::vector<UV>& uv, int nu, int nv, int mat, bool wrapU = false) {
    // p[j*nu+i]; outward = dU x dV
    int b = int(a.p.size());
    a.p.insert(a.p.end(), p.begin(), p.end()); a.uv.insert(a.uv.end(), uv.begin(), uv.end());
    for (int j = 0; j + 1 < nv; j++) for (int i = 0; i < (wrapU ? nu : nu - 1); i++) {
        int q = b + j * nu + i, r = b + j * nu + (i + 1) % nu, s = r + nu, t = q + nu;
        a.f.push_back({q, r, s}); a.f.push_back({q, s, t}); a.m.push_back(mat); a.m.push_back(mat);
    }
}
static void hose(Part& o, const std::vector<V>& c, float r, int mat, int sides = 10, bool closed = false, float taper = 0, float rough = 0) {
    int n = int(c.size()), b = int(o.v.size()); V u; float s = 0;
    for (int i = 0; i < n; i++) {
        V t = unit(c[closed && i == n - 1 ? 1 : std::min(i + 1, n - 1)] - c[closed && i == 0 ? n - 2 : std::max(i - 1, 0)]);
        u = u - t * dot(u, t);
        if (len(u) < 1e-4f) u = cross(t, std::abs(t.z) < .8f ? V{0, 0, 1} : V{0, 1, 0});
        u = unit(u); V w = cross(t, u);
        if (i) s += len(c[i] - c[i - 1]);
        float rr = r; if (taper > 0 && (i == 0 || i == n - 1)) rr = r * taper;
        if (rough > 0) { int q = closed && i == n - 1 ? 0 : i; rr *= 1 + rough * (hash(q, 7, 3) - .5f); }
        for (int k = 0; k < sides; k++) {
            float a = TAU * k / sides; V d = u * std::cos(a) + w * std::sin(a);
            o.v.push_back({c[i] + d * rr, taper > 0 ? unit(d + t * (i == 0 ? -.8f : i == n - 1 ? .8f : 0)) : d, {a * r, s}});
        }
    }
    for (int i = 0; i + 1 < n; i++) for (int k = 0; k < sides; k++) {
        int q = b + i * sides + k, e = b + i * sides + (k + 1) % sides;
        o.f.push_back({q, e, e + sides}); o.f.push_back({q, e + sides, q + sides}); o.m.push_back(mat); o.m.push_back(mat);
    }
}
// Surface of revolution about frame z. hex>0 makes the last two rings a hexagonal socket.
static void lathe(Part& o, const Frame& x, const std::vector<UV>& prof, const std::vector<int>& mats, int sides = 40, bool hex = false, float knurl = 0) {
    Mesh a; int n = int(prof.size());
    std::vector<V> p; std::vector<UV> uv;
    for (int j = 0; j < n; j++) for (int i = 0; i < sides; i++) {
        float t = TAU * i / sides, r = prof[j].u;
        if (hex && j >= n - 3) r *= .866f / std::cos(std::fmod(t + PI / 6, PI / 3) - PI / 6) ;
        if (knurl > 0 && j > 0 && j < 3) r *= 1 + knurl * std::cos(t * 20);
        p.push_back(x.pt({r * std::cos(t), r * std::sin(t), prof[j].v})); uv.push_back({t * .01f, prof[j].v + r});
    }
    for (int j = 0; j + 1 < n; j++) {
        std::vector<V> q(p.begin() + j * sides, p.begin() + (j + 2) * sides);
        std::vector<UV> w(uv.begin() + j * sides, uv.begin() + (j + 2) * sides);
        if (j == 0) grid(a, q, w, sides, 2, mats[0], true);
        else {
            int b = int(a.p.size()) - sides; a.p.insert(a.p.end(), q.begin() + sides, q.end()); a.uv.insert(a.uv.end(), w.begin() + sides, w.end());
            for (int i = 0; i < sides; i++) {
                int e = b + i, f = b + (i + 1) % sides; int m = mats[std::min(j, int(mats.size()) - 1)];
                a.f.push_back({e, f, f + sides}); a.f.push_back({e, f + sides, e + sides}); a.m.push_back(m); a.m.push_back(m);
            }
        }
    }
    finish(o, a, 32);
}
static void screw(Part& o, V p, V n, float r, int head = STEELM) {
    Frame x = facing(p, n, {.3f, .2f, .9f});
    lathe(o, x, {{r * 1.45f, -.0006f}, {r * 1.45f, .0004f}, {r * 1.3f, .0006f}, {r * 1.02f, .0006f}, {r, .0006f + r * .32f}, {r * .84f, .0006f + r * .56f},
                 {r * .56f, .0006f + r * .62f}, {r * .52f, .0006f + r * .56f}, {r * .5f, .0006f + r * .1f}, {0, .0006f + r * .08f}},
          {DARKM, DARKM, DARKM, head, head, head, head, H_BLACK, H_BLACK}, 36, true);
}
template <class F> std::vector<V> lay(const F& f, const std::vector<V>& c, float off, bool closed = false, int per = 14) {
    auto q = spline(c, per, closed);
    float L = 0; for (size_t i = 1; i < q.size(); i++) L += len(q[i] - q[i - 1]);
    q = resample(q, std::max(6, int(L / .0022f)));
    for (V& p : q) { p = project(f, p); p += unit(grad(f, p)) * off; }
    if (closed) q.back() = q[0];
    return q;
}
template <class F> void seam(Part& o, const F& f, std::vector<V> line, float r, int mat, float gap, int tm, bool both = true);
template <class F> void stitches(Part& o, const F& f, const std::vector<V>& line, float pitch, float r, int mat, float off = .0001f) {
    float L = 0; for (size_t i = 1; i < line.size(); i++) L += len(line[i] - line[i - 1]);
    int n = int(L / pitch); if (n < 2) return;
    auto q = resample(line, n * 6 + 1);
    for (int i = 0; i < n; i++) {
        std::vector<V> s; const float lift[4] = {-.5f, .8f, .8f, -.5f};
        for (int k = 0; k < 4; k++) { V p = project(f, q[i * 6 + k + 1], 3); s.push_back(p + unit(grad(f, p)) * (off + r * lift[k])); }
        hose(o, s, r, mat, 5, false, .55f);
    }
}
// Rolled seam with a thread row either side, laid along a traced panel edge.
template <class F> void seam(Part& o, const F& f, std::vector<V> line, float r, int mat, float gap, int tm, bool both) {
    line = relax(line, .0016f, 5); bool loop = len(line[0] - line.back()) < 1e-7f; int n = int(line.size());
    std::vector<V> nn(n);
    for (int i = 0; i < n; i++) { line[i] = project(f, line[i], 4); nn[i] = unit(grad(f, line[i])); }
    std::vector<V> c(n); for (int i = 0; i < n; i++) c[i] = line[i] + nn[i] * (r * .20f);
    if (loop) c[n - 1] = c[0];
    hose(o, c, r, mat, 7, loop);
    for (int s : {-1, 1}) {
        if (s > 0 && !both) break;
        std::vector<V> q(n);
        for (int i = 0; i < n; i++) q[i] = line[i] + cross(nn[i], unit(line[std::min(i + 1, n - 1)] - line[std::max(i - 1, 0)])) * (s * gap);
        stitches(o, f, q, .0029f, .00027f, tm);
    }
}
// Webbing or strap conforming to a field.
template <class F> void ribbon(Part& o, const F& f, const std::vector<V>& guide, float w, float off, float th, int mat, int edge, int across = 10, bool closed = false, float step = .005f) {
    auto c = spline(guide, 12, closed); float L = 0;
    for (size_t i = 1; i < c.size(); i++) L += len(c[i] - c[i - 1]);
    int n = std::max(8, int(L / step)); c = resample(c, n);
    for (V& p : c) p = project(f, p);
    int nu = across + 5; std::vector<V> p; std::vector<UV> uv; float s = 0;
    for (int i = 0; i < n; i++) {
        V t = unit(c[closed && i == n - 1 ? 1 : std::min(i + 1, n - 1)] - c[closed && i == 0 ? n - 2 : std::max(0, i - 1)]);
        V nn = unit(grad(f, c[i])), b = unit(cross(nn, t));
        if (i) s += len(c[i] - c[i - 1]);
        for (int k = 0; k < nu; k++) {
            float e = k == 0 ? -1 : k == nu - 1 ? 1 : lerp(-1, 1, (k - 1) / float(nu - 3)) * (1 - .0006f / w);
            V q = project(f, c[i] + b * (e * w * .5f), 4); V g = unit(grad(f, q));
            float lift = (k == 0 || k == nu - 1) ? 0 : (k == 1 || k == nu - 2) ? th * .75f : th * (1 + .06f * std::cos(e * 5 * PI));
            p.push_back(q + g * (off + lift)); uv.push_back({e * w * .5f, s});
        }
    }
    Mesh a; grid(a, p, uv, nu, n, mat);
    for (size_t k = 0; k < a.m.size(); k++) { int i = int(k / 2) % (nu - 1); if (i < 2 || i >= nu - 3) a.m[k] = edge; }
    // grid winding: dU x dV = b x t = nn
    finish(o, a, 50);
}

// ================================================================= HELMET (origin at helmet centre, +x face, +z crown)
namespace helm {
static float zbase(float x) { return -.108f - .024f * sst(-.06f, .10f, x); }
static float sd(V p) {
    p.y = std::abs(p.y);
    float a = ell(p, {-.008f, 0, .012f}, {.138f, .1215f, .137f});
    float b = ell(p, {.036f, 0, -.060f}, {.108f, .092f, .080f});
    float c = ell(p, {-.022f, 0, -.045f}, {.113f, .108f, .088f});
    float d = smin(smin(a, c, .06f), b, .06f);
    return smax(d, zbase(p.x) - p.z, .014f);
}
static float az(V p) { return std::atan2(p.y, p.x + .015f) * .135f; } // arc-length azimuth, metres
static float zv(float s) { return lerp(.015f, .010f, sst(.08f, .22f, std::abs(s))); }
static float hv(float s) { return lerp(.047f, .0205f, sst(.075f, .215f, std::abs(s))); }
static float visor(V p) { float s = az(p); float h = hv(s); return rbox2(s, p.z - zv(s), .226f, h, std::min(.0215f, h)); }
static float strip(V p) { float s = az(p); return zv(s) + hv(s) - p.z - .0165f; }
static float stripe(V p) { return (p.z < -.02f && p.x > 0) ? .05f : std::abs(p.y) - (.009f + .017f * sst(.10f, -.12f, p.x)); }
static float swoosh(V p) { return p.z + .078f - .112f * sst(.045f, -.145f, p.x) - .010f * std::sin((p.x + .02f) * 24); }
static float module(V p) { return p.z < .05f ? .05f : rbox2(p.x + .012f, p.y, .083f, .062f - .10f * std::max(0.f, -p.x - .02f), .024f); }
static float skirt(V p) { return p.z - zbase(p.x) - .017f; }
static float chin(V p) { return p.x < 0 ? .05f : rbox2(p.y, p.z + .083f, .037f, .0135f, .009f); }
static float jowl(V p) { return p.x < 0 ? .05f : rbox2(std::abs(az(p)) - .108f, p.z + .076f - .10f * (std::abs(az(p)) - .108f), .019f, .0085f, .0055f); }
static float groove(float g) { return -.0007f * sst(.0007f, .00025f, std::abs(g)); }
static float disp(V p) {
    float v = visor(p);
    if (v < 0) return v < -.0022f ? .0026f : v < -.0010f ? lerp(.0021f, .0026f, (-v - .0010f) / .0012f)
                    : v < -.0004f ? lerp(.0008f, .0021f, (-v - .0004f) / .0006f) : lerp(-.0014f, .0008f, -v / .0004f);
    if (v < .0014f) return -.0014f;
    if (v < .0017f) return lerp(-.0014f, .0009f, (v - .0014f) / .0003f);
    if (v < .0060f) return .0009f;
    if (v < .0066f) return lerp(.0009f, 0, (v - .0060f) / .0006f);
    float d = groove(module(p)) + groove(skirt(p));
    for (float g : {chin(p), jowl(p)}) d += g < 0 ? lerp(-.0012f, -.0065f, sst(0, .0012f, -g)) : g < .0012f ? lerp(-.0012f, 0, g / .0012f) : 0;
    return d;
}
static int paint(V p) {
    float v = visor(p);
    if (v < -.0002f) return strip(p) < 0 ? H_STRIP : H_VISOR;
    if (v < .0015f) return H_GASKET;
    if (v < .0063f) return H_CARBON;
    if (skirt(p) < 0) return p.z < zbase(p.x) + .004f ? H_BLACK : H_CARBON;
    if (std::abs(module(p)) < .0005f || std::abs(skirt(p)) < .0005f) return H_GASKET;
    if (chin(p) < 0 || jowl(p) < 0) return H_BLACK;
    float w = swoosh(p);
    if (w > .0035f && w < .0052f) return H_PIPE; // plain white shell: one 1.7 mm side line and a 2.8 mm pair along the crown
    float s = stripe(p);
    if (w >= .0052f && s > .0022f && s < .0050f) return H_PIPE;
    return H_WHITE;
}
static V surf(V guess) { return project(sd, guess, 12, .05f); }

// Raised vent cover. a runs from the open mouth (-L) to the tail (+L), h is height over the shell.
struct Cover { V c, t; float L, W, H; int mat; };
static void cover(Part& out, const Cover& k) {
    V c = surf(k.c), n = unit(grad(sd, c)), t = unit(k.t - n * dot(k.t, n)), b = cross(n, t);
    auto shape = [&](V p, float in) {
        V d = p - c; float a = dot(d, t), y = dot(d, b), h = sd(p);
        float q = cl((a + k.L) / (2 * k.L), 0, .995f);
        float w = k.W * (1 - .10f * (1 - q) * (1 - q)) * std::pow(1 - std::pow(q, 2.3f), .62f) - in, hh = k.H * std::pow(1 - q * q, .72f) + .0007f - in;
        w = std::max(w, .0004f); hh = std::max(hh, .0004f);
        float r = std::sqrt((y / w) * (y / w) + (h / hh) * (h / hh));
        return (r - 1) * std::min(w, hh) / std::max(1.f, .55f + .45f * r);
    };
    auto f = [&](V p) {
        V d = p - c; float a = dot(d, t), h = sd(p);
        float o = std::max(shape(p, 0), -.0022f - h);
        o = smax(o, -(a + k.L) + h * .55f, .0012f);          // raked mouth
        float i = std::max({shape(p, .0017f), .0004f - h, a - k.L * .45f});
        return smax(o, -i, .0008f);
    };
    V ext = V{std::abs(t.x), std::abs(t.y), std::abs(t.z)} * (k.L + .006f) + V{std::abs(b.x), std::abs(b.y), std::abs(b.z)} * (k.W + .005f) + V{std::abs(n.x), std::abs(n.y), std::abs(n.z)} * .013f;
    V mid = c + n * .002f;
    Mesh m = sculpt(f, mid - ext, mid + ext, .00085f, k.mat);
    for (size_t i = 0; i < m.f.size(); i++) {
        V p = (m.p[m.f[i][0]] + m.p[m.f[i][1]] + m.p[m.f[i][2]]) / 3;
        if (shape(p, .0017f) < .0005f && sd(p) > .0002f && dot(p - c, t) > -k.L + .002f) m.m[i] = H_BLACK;
    }
    finish(out, m, 40);
    for (int i = -3; i <= 3; i++) { // mouth grille
        float y = i * k.W * .235f, a = -k.L + .0065f, hh = k.H * std::sqrt(std::max(0.f, 1 - y * y / (k.W * k.W * .84f))) * .93f;
        if (hh < .002f) continue;
        V foot = project(sd, c + t * a + b * y, 6); V up = unit(grad(sd, foot));
        hose(out, {foot, foot + up * (hh * .5f), foot + up * hh}, .00045f, DARKM, 6);
    }
    for (float z : {.33f, .62f}) {
        std::vector<V> bar;
        for (int i = -6; i <= 6; i++) { float w = k.W * .86f * std::sqrt(1 - z * z); V foot = project(sd, c + t * (-k.L + .0065f) + b * (i * w / 6), 5); bar.push_back(foot + unit(grad(sd, foot)) * (k.H * z)); }
        hose(out, bar, .00045f, DARKM, 6);
    }
    V tail = surf(c + t * (k.L * .60f)); V tn = unit(grad(sd, tail));
    float qh = cl((dot(tail - c, t) + k.L) / (2 * k.L), 0, 1);
    screw(out, tail + tn * (k.H * std::pow(1 - qh * qh, .72f)), unit(tn + t * .16f), .0021f);
}
static Part build() {
    Part o;
    Mesh m = sculpt(sd, {-.165f, -.14f, -.15f}, {.165f, .14f, .165f}, .0025f);
    cuts(m, sd, visor, {-.0022f, -.0010f, -.0004f, 0, .0014f, .0017f, .0060f, .0066f});
    cut(m, sd, strip, 0);
    cuts(m, sd, stripe, {0, .0022f, .0050f});
    cuts(m, sd, swoosh, {-.0070f, 0, .0035f, .0052f});
    cuts(m, sd, module, {-.0007f, -.00025f, .00025f, .0007f});
    cuts(m, sd, skirt, {-.0007f, -.00025f, .00025f, .0007f});
    cut(m, sd, [](V p) { return p.z - zbase(p.x) - .004f; }, 0);
    cuts(m, sd, chin, {-.0012f, 0, .0012f});
    cuts(m, sd, jowl, {-.0012f, 0, .0012f});
    for (size_t i = 0; i < m.f.size(); i++) m.m[i] = paint((m.p[m.f[i][0]] + m.p[m.f[i][1]] + m.p[m.f[i][2]]) / 3);
    for (size_t i = 0; i < m.p.size(); i++) m.p[i] += m.n[i] * disp(m.p[i]);
    finish(o, m, 30);

    // Crown intakes, exhausts and rear extractor.
    for (int s : {-1, 1}) {
        cover(o, {{-.052f, s * .034f, .13f}, {1, s * .16f, 0}, .023f, .0125f, .0044f, H_WHITE});
        cover(o, {{-.128f, s * .043f, .010f}, {.15f, -s * .3f, 1}, .021f, .0120f, .0066f, H_CARBON});
    }
    // Rear ducktail wrapping the back of the crown.
    auto tail = [](V p) {
        float h = sd(p), psi = std::atan2(std::abs(p.y), -p.x);
        float H = .0125f * std::pow(cl((.086f - p.z) / .034f, 0, 1.2f), 1.5f) * sst(.98f, .66f, psi) - .0007f;
        float d = smax(h - H, .0505f + h * .30f - p.z, .0022f);
        return smax(d, -.0016f - h, .0006f);
    };
    Mesh t = sculpt(tail, {-.175f, -.13f, .040f}, {-.045f, .13f, .092f}, .0016f, H_WHITE);
    auto lip = [](V p) { return p.z - .0600f; };
    cut(t, tail, lip, 0);
    for (size_t i = 0; i < t.f.size(); i++) if ((t.p[t.f[i][0]].z + t.p[t.f[i][1]].z + t.p[t.f[i][2]].z) / 3 < .0600f) t.m[i] = H_CARBON;
    finish(o, t, 35);
    for (float a : {-.62f, -.21f, .21f, .62f}) {
        V p = project(tail, V{-.150f * std::cos(a), .135f * std::sin(a), .0665f}, 14, .02f);
        screw(o, p, grad(tail, p), .0020f);
    }
    // Chin and cheek vent slats.
    auto shell = [](V p) { return sd(p) - .0004f; };
    for (float z : {-.0765f, -.083f, -.0895f}) {
        std::vector<V> c; for (int i = -12; i <= 12; i++) { V p = surf({.14f, i * .0029f, z}); c.push_back(p - unit(grad(sd, p)) * .0026f); }
        hose(o, c, .00125f, DARKM, 10);
    }
    for (int s : {-1, 1}) for (float z : {-.0785f, -.0735f}) {
        std::vector<V> c; for (int i = -7; i <= 7; i++) { float a = (.108f + i * .0025f) / .135f; V p = surf({-.015f + .13f * std::cos(a), s * .13f * std::sin(a), z + .10f * i * .0025f}); c.push_back(p - unit(grad(sd, p)) * .0026f); }
        hose(o, c, .0010f, DARKM, 8);
    }
    // Visor pivots, tear-off posts and lift tab.
    auto lens = [](V p) { return sd(p) - .0026f; };
    for (int s : {-1, 1}) {
        float a = .2045f / .135f;
        V p = project(lens, V{-.015f + .12f * std::cos(a), s * .12f * std::sin(a), .010f}, 12, .02f), n = unit(grad(lens, p));
        lathe(o, facing(p, n, {0, 0, 1}), {{.0150f, -.002f}, {.0150f, .0014f}, {.0145f, .0021f}, {.0122f, .0024f}, {.0116f, .0014f}, {.0092f, .0014f}, {.0088f, .0032f}, {.0080f, .0037f}, {.0046f, .0038f}, {.0044f, .0030f}, {0, .0030f}},
              {H_CARBON, H_CARBON, H_CARBON, H_SILVER, DARKM, H_SILVER, H_SILVER, H_SILVER, DARKM, DARKM}, 72);
        screw(o, p + n * .0030f, n, .0027f);
        for (float da : {.128f, .164f}) {
            float q = da / .135f; V r = project(lens, V{-.015f + .135f * std::cos(q), s * .135f * std::sin(q), da < .14f ? .034f : .012f}, 12, .02f), rn = unit(grad(lens, r));
            lathe(o, facing(r, rn, {0, 0, 1}), {{.0036f, -.0006f}, {.0036f, .0005f}, {.0022f, .0009f}, {.0019f, .0024f}, {.0031f, .0028f}, {.0031f, .0036f}, {.0024f, .0041f}, {0, .0042f}}, {H_GASKET, H_GASKET, STEELM}, 32);
        }
        // Tether post near the rear lower edge.
        V h = surf({-.075f, s * .10f, -.072f}), hn = unit(grad(sd, h));
        lathe(o, facing(h, hn, {0, 0, 1}), {{.0105f, -.001f}, {.0105f, .0012f}, {.0098f, .0018f}, {.0060f, .0018f}, {.0055f, .0060f}, {.0074f, .0068f}, {.0074f, .0084f}, {.0060f, .0092f}, {0, .0092f}}, {DARKM, DARKM, DARKM, STEELM}, 40);
        for (float y : {.030f, .0515f}) { V q = surf({.14f, s * y, y < .04f ? -.0635f : -.083f}); screw(o, q, grad(sd, q), .0018f); }
        for (float x : {-.065f, .030f}) { V q = surf({x, s * .050f, .12f}); screw(o, q, grad(sd, q), .0019f); }
    }
    { // lift tab at the lower left edge of the visor
        V p = project(lens, V{.10f, .072f, -.026f}, 12, .02f), n = unit(grad(lens, p)); Frame x = facing(p, n, {0, 0, 1});
        Mesh k = sculpt([&](V q) { V d = q - p; float u = dot(d, x.y), v = dot(d, x.x), w = dot(d, n);
                return std::max(rbox2(u, v, .0105f, .0038f, .0030f), std::abs(w - .0010f - .10f * std::max(0.f, -v)) - .0011f) - .0004f; }, p - V{.018f, .018f, .018f}, p + V{.018f, .018f, .018f}, .0006f, H_GASKET);
        finish(o, k, 40);
    }
    // Rolled rubber edge trim following the lower opening.
    std::vector<V> e;
    for (int i = 0; i <= 200; i++) {
        float a = TAU * (i % 200) / 200; V d{std::cos(a), std::sin(a), 0}, q; float lo = .02f, hi = .20f;
        for (int k = 0; k < 30; k++) { float r = .5f * (lo + hi); q = d * r; q.z = zbase(q.x) + .0045f; (sd(q) < 0 ? lo : hi) = r; }
        e.push_back(q);
    }
    hose(o, e, .0032f, H_GASKET, 12, true);
    (void)shell;
    return o;
}
} // namespace helm

// ================================================================= GLOVE in grip space: x outboard, y wheel up, z toward driver
namespace glove {
struct Finger { V p[4]; float r[4]; };
// Modelling pose: joints fitted to the cockpit's wheel mesh (gaps under .4 mm). Other wheel angles re-pose them, see pilot_rig.h.
static const Finger F[4] = {
    {{{.1480f, .0400f, -.0130f}, {.1446f, .0360f, -.0560f}, {.1203f, .0275f, -.0623f}, {.0968f, .0215f, -.0625f}}, {.0130f, .0116f, .0103f, .0092f}}, // index, pad on the paddle back
    {{{.1625f, .0138f, -.0020f}, {.1291f, .0130f, -.0300f}, {.1041f, .0120f, -.0216f}, {.0869f, .0110f, -.0186f}}, {.0134f, .0119f, .0110f, .0096f}},
    {{{.1600f, -.0122f, -.0025f}, {.1289f, -.0124f, -.0312f}, {.1039f, -.0124f, -.0219f}, {.0873f, -.0120f, -.0184f}}, {.0131f, .0117f, .0108f, .0095f}},
    {{{.1540f, -.0365f, -.0030f}, {.1285f, -.0358f, -.0262f}, {.1075f, -.0348f, -.0193f}, {.0935f, -.0342f, -.0150f}}, {.0121f, .0108f, .0099f, .0088f}}};
static const V TH[4] = {{.1375f, -.0240f, .0635f}, {.1080f, .0130f, .0300f}, {.1035f, .0370f, .0255f}, {.0900f, .0490f, .0175f}};
static const V GC{.126f, 0, .004f};                   // grip centre: the hand rolls and pivots about this point
static const float TR[4] = {.0155f, .0124f, .0107f, .0092f};
static const V WC{.1500f, -.0381f, .0844f};          // wrist joint
static const V W0 = unit(V{0, -.4226f, .9063f});      // hand axis, wrist to elbow: 25 degrees off the grip's normal, as in a natural power grip
static const V E1{1.f, 0, 0};                         // dorsal
static const V E2 = cross(W0, E1);                    // across the hand (index side)
static const float TEND = .086f, CAVITY = .036f, WALL = .0034f, WRIST = -.014f;
static float along(V p) { return dot(p - WC, W0); }
static float ra(float t) { return lerp(.0235f, .0360f, sst(-.012f, .070f, t)); }
static float rb(float t) { return lerp(.0375f, .0500f, sst(-.012f, .074f, t)); }
static float gauntR(V p, float grow) { // elliptical flare
    V d = p - WC; float t = dot(d, W0), a = dot(d, E1), b = dot(d, E2), A = ra(t) + grow, B = rb(t) + grow;
    return (std::sqrt(a * a / (A * A) + b * b / (B * B)) - 1) * std::min(A, B);
}
static V palmBase(int i) { return WC + E2 * ((1.5f - i) * .0155f) - W0 * .012f + E1 * (-.002f); }
static float thumbD(V p) { return std::min({cone(p, TH[0], TH[1], TR[0], TR[1]), cone(p, TH[1], TH[2], TR[1], TR[2]), cone(p, TH[2], TH[3], TR[2], TR[3])}); }
static float fingerD(V p, int i) { const Finger& f = F[i]; return std::min({cone(p, f.p[0], f.p[1], f.r[0], f.r[1]), cone(p, f.p[1], f.p[2], f.r[1], f.r[2]), cone(p, f.p[2], f.p[3], f.r[2], f.r[3])}); }
static float bare(V p) {
    float t = along(p), g = smax(gauntR(p, 0), -t - .016f, .010f);
    if (t > .030f) return g;
    float palm = 1, fin = 1;
    for (int i = 0; i < 4; i++) {
        float q = cone(p, F[i].p[0], palmBase(i), F[i].r[0] + .0010f, .0140f); palm = i ? smin(palm, q, .020f) : q;
    }
    float th = cone(p, TH[0], TH[1], TR[0], TR[1]);
    float web = cone(p, TH[1] + V{.008f, .000f, .006f}, mix(F[0].p[0], F[1].p[0], .35f) + V{-.004f, 0, .018f}, .0095f, .0092f);
    float heel = cone(p, WC + V{-.007f, -.006f, -.022f}, F[3].p[0] + V{-.002f, -.004f, .018f}, .0150f, .0108f);
    float d = smin(smin(smin(palm, th, .014f), web, .012f), heel, .013f);
    float tip = smin(cone(p, TH[1], TH[2], TR[1], TR[2]), cone(p, TH[2], TH[3], TR[2], TR[3]), .004f);
    d = smin(d, tip, .005f);
    for (int i = 0; i < 4; i++) {
        const Finger& f = F[i];
        float a = cone(p, f.p[0], f.p[1], f.r[0], f.r[1]), b = cone(p, f.p[1], f.p[2], f.r[1], f.r[2]), c = cone(p, f.p[2], f.p[3], f.r[2], f.r[3]);
        float one = smin(smin(a, b, .005f), c, .004f); fin = i ? smin(fin, one, .0034f) : one;
    }
    return smin(smin(d, fin, .007f), g, .016f);
}
static float detail(V p) { // knit creases; calm where the hand bears on the grip
    float d = 0, t = along(p);
    if (t < 0) for (int i = 0; i < 4; i++) { // flex pleats over the middle joints
        V b = unit(unit(F[i].p[1] - F[i].p[0]) + unit(F[i].p[2] - F[i].p[1])), q = p - F[i].p[1], out = unit(F[i].p[1] - (F[i].p[0] + F[i].p[2]) * .5f);
        d += .00040f * sst(.015f, .006f, len(q)) * sst(.000f, .007f, dot(q, out)) * std::cos(dot(q, b) * TAU / .0042f);
    }
    float a = std::atan2(dot(p - WC, E2), dot(p - WC, E1)), n = noise(p * 38);
    // Cloth over the wrist: two tight pleats right behind the lettering, then a few broad folds slanting across the gauntlet to the hem.
    float pleat = sst(-.024f, -.012f, t) * sst(.012f, .000f, t), broad = sst(.002f, .016f, t) * sst(.086f, .060f, t), lean = std::sin(a + .6f) + .30f * std::sin(2 * a + 2.f);
    d += .0030f * pleat * pilotsleeve::fold((t + .0185f) / .0098f + .16f * lean + .5f * (n - .5f));
    d += .0052f * broad * (pilotsleeve::fold(t / .0290f + .52f * lean + 1.1f * (n - .5f)) + lerp(.05f, .34f, sst(.005f, .035f, t)));
    float hold = lerp(.35f, 1, sst(.004f, .030f, p.z));
    // Knuckles, the tendons behind them, and the hollow between the metacarpals.
    if (t < -.02f && p.x > .13f) { // broad and low: the padded back reads as one surface
        for (int i = 0; i < 4; i++) {
            V k = F[i].p[0], c = palmBase(i) - k; float u = dot(p - k, c) / dot(c, c); V q = p - k - c * u;
            d += .0022f * std::exp(-dot(p - k, p - k) / .00026f) + .0003f * sst(.02f, .18f, u) * sst(.92f, .5f, u) * std::exp(-(q.y * q.y) / .0000125f);
        }
        d -= .0006f * sst(-.03f, -.05f, t);
    }
    d += hold * (.0013f * (noise(p * V{70, 45, 45}) - .5f) + .0005f * (noise(p * 170) - .5f));
    if (t > 0) d += .0009f * sst(.015f, .06f, t) * std::sin(3 * a + 1.1f + 9 * t);
    if (p.z < -.045f) d *= lerp(1, .3f, sst(.125f, .110f, p.x)); // flat pad on the paddle
    if (t > .015f) d = lerp(d, smax(d, -.0004f, .0012f), sst(.015f, .035f, t)); // the hollow gauntlet folds outward only, so its wall never breaks
    return glovecuff::soften(d, t, a, ra(t), rb(t));
}
static float solid(V p) { float d = bare(p); return d < .009f && d > -.008f ? d - detail(p) : d; } // outside only
static float sd(V p) { // with the hollow gauntlet
    float d = solid(p), t = along(p);
    if (t > .02f) {
        d = smax(d, t - TEND, glovecuff::HEM);
        d = smax(d, -std::max(gauntR(p, -WALL), CAVITY - t), lerp(.0008f, glovecuff::LIP, sst(TEND - .012f, TEND - .004f, t)));
    }
    return d;
}
static bool cavity(V p) { return along(p) > CAVITY - .001f && gauntR(p, -.0011f) < 0; }
// >0 on the white outer side, <0 on the grip side. The outside seam follows zero.
static float side(V p) {
    float t = along(p), palm = 1;
    for (int i = 0; i < 4; i++) palm = std::min(palm, cone(p, F[i].p[0], palmBase(i), F[i].r[0], .0140f));
    for (int i = 0; i < 4; i++) palm = std::min(palm, fingerD(p, i));
    float th = t > 0 ? 0 : sst(-.004f, .004f, palm - thumbD(p));
    V o = unit(mix(V{p.x - .1235f, 0, p.z - .003f}, V{0, 0, .03f}, th));
    o = unit(mix(o, E1, sst(.018f, .050f, p.z) * (1 - th)));
    float thr = lerp(.05f, .42f, sst(.016f, -.012f, p.z)) * (1 - th);
    return .010f * (dot(unit(grad(bare, p, .0009f)), o) - thr);
}
static float wrist(V p) { return along(p) - WRIST; }
static UV flat(V p) { // unrolled back of hand: across, along
    V d = p - WC; float t = dot(d, W0), R = std::max(rb(t), lerp(.0425f, .0375f, sst(-.060f, -.012f, t)));
    return {R * std::asin(cl(dot(d, E2) / R, -1, 1)), t};
}
static const float P0 = -.064f, P1 = .056f;            // printed zone along the back
static const float LT = .055f, LH = .0205f, LW = .0245f; // compliance label on the inside of the gauntlet
static float label(V p) { if (dot(p - WC, E1) > 0) return .05f; UV q = flat(p); return rbox2(q.u, q.v - LT, LW, LH, .0008f); }
static const float KT = -.079f, KA = .0092f, KB = .0110f; // dark crescent on the back of the hand, just short of the knuckles; closed side toward the wrist
static float knuckle(V p) { // Read off the 2018 onboard picture by eye: place and size good to a few mm, the right hand assumed to match the left.
    if (dot(p - WC, E1) < .004f) return .05f;
    const UV q = flat(p); const float x = q.u / KA, y = (q.v - KT) / KB, e = std::max(.05f, std::hypot(x, y));
    return std::abs(e - 1) * .0100f - .0014f * sst(-.20f, .45f, y / e);
}
static float pads(V p) { // grey silicone on the grip side
    float s = side(p); if (s > -.002f || along(p) > WRIST - .003f) return .02f;
    float d = .02f;
    for (int i = 0; i < 4; i++) {
        const Finger& f = F[i]; if (fingerD(p, i) > .0025f) continue;
        float L3 = len(f.p[3] - f.p[2]), a = dot(p - f.p[2], unit(f.p[3] - f.p[2])), l = p.y - lerp(f.p[2].y, f.p[3].y, cl(a / L3, -1, 1));
        d = std::min(d, rbox2(a - L3 + .0045f, l, .0072f, .0050f, .0020f));
        for (float b : {-.0070f, -.0140f}) d = std::min(d, rbox2(a - L3 + .0045f - b - (b < -.01f ? -.0030f : -.0045f), l, .0019f, .0052f, .0007f));
    }
    if (p.z > .030f && thumbD(p) > .003f) { UV q = flat(p); d = std::min({d, rbox2(q.v + .036f, q.u + .006f, .0125f, .0190f, .0040f), rbox2(q.v + .064f, q.u + .004f, .0105f, .0215f, .0040f)}); }
    return std::max(d, s + .002f);
}
static UV atlas(UV q, bool back, bool leftHand) { // .24 m square sheet, fingers up, read from outside
    const float S = .24f, x = (back == leftHand) ? q.u : -q.u;
    return back ? UV{((leftHand ? .060f : .180f) + x) / S, (.180f + ((P0 + P1) * .5f - q.v)) / S} : UV{((leftHand ? .040f : .110f) + x) / S, (.060f + (LT - q.v)) / S};
}
static size_t printBase = 0;                           // vertices from here on carry flat() coordinates
static float faces(V p) { // >0 where the hand's surface looks outward; the print stops there, so lettering never lands on the underside
    float t = along(p); return t > .015f ? 1.f : lerp(dot(unit(grad(bare, p, .0012f)), E1) - .06f, 1, sst(.002f, .015f, t));
}
static Part build() {
    Part o;
    Mesh m = sculpt(sd, {.068f, -.135f, -.082f}, {.200f, .080f, .200f}, .00112f, G_WHITE);
    Segs edge = cut(m, solid, side, 0), cross_ = cut(m, sd, wrist, 0);
    cut(m, sd, pads, 0);
    for (float t : {P0, P1}) cut(m, sd, [t](V p) { return along(p) - t; }, 0);
    cut(m, sd, label, 0); cut(m, sd, faces, 0); cut(m, sd, knuckle, 0);
    std::vector<char> pad(m.p.size(), 0);
    for (size_t i = 0; i < m.f.size(); i++) {
        V p = (m.p[m.f[i][0]] + m.p[m.f[i][1]] + m.p[m.f[i][2]]) / 3; float t = along(p), s = side(p); int r = G_WHITE;
        if (cavity(p) || t > TEND - .0008f) r = G_WHITE;
        else if (s < 0 && t < WRIST) { r = G_PALM; if (pads(p) < 0) { r = G_PAD; for (int c : m.f[i]) pad[c] = 1; } }
        else if (s > 0 && knuckle(p) < 0) r = G_PALM;
        else if (s > 0 && t > P0 && t < P1 && faces(p) > 0) r = G_PRINT;
        else if (s < 0 && label(p) < 0) r = G_LABEL;
        m.m[i] = r;
    }
    for (size_t i = 0; i < m.p.size(); i++) if (pad[i] && pads(m.p[i]) < -.0002f) m.p[i] += m.n[i] * .00022f;
    finish(o, m, 50);

    // Outside seams in terry edging with a thread row either side, traced along the real panel edges.
    auto outside = [](V p) { return !cavity(p) && along(p) < TEND - glovecuff::TRIM; };
    auto trace = [&](const Segs& e, bool palmOnly) {
        Segs k; for (auto& s : e) { V p = (m.p[s.first] + m.p[s.second]) * .5f; if (outside(p) && (!palmOnly || side(p) < .0004f)) k.push_back(s); }
        return chains(m, k, .014f);
    };
    for (int pass = 0; pass < 2; pass++) for (auto& c : trace(pass ? cross_ : edge, pass)) {
        auto l = relax(c, .00095f, 7); bool loop = len(l[0] - l.back()) < 1e-7f; size_t n = l.size(); std::vector<V> a(n), b(n), q(n);
        for (size_t i = 0; i < n; i++) {
            l[i] = project(solid, l[i], 4); V nn = unit(grad(solid, l[i])), t = unit(l[std::min(i + 1, n - 1)] - l[i ? i - 1 : 0]), x = cross(nn, t);
            q[i] = l[i] + nn * .00030f; a[i] = l[i] + x * .0024f; b[i] = l[i] - x * .0024f;
        }
        if (loop) q[n - 1] = q[0];
        hose(o, q, pass ? .00034f : .00046f, G_FRAY, 7, loop, 0, pass ? .25f : .75f);
        { auto mid = [&](const std::vector<V>& r) { float e = 0; for (V p : r) e += side(p); return e / float(r.size()); }; const float sa = mid(a), sb = mid(b); /* dark thread on the dark palm, pale thread on the white cloth: no light outline */ stitches(o, solid, a, .0029f, .00020f, sa < sb ? THREAD_T : THREAD, .00002f); stitches(o, solid, b, .0029f, .00020f, sb <= sa ? THREAD_T : THREAD, .00002f); }
    }
    // Twin stitched hem and the label border.
    auto ring = [&](float t) { std::vector<V> c; for (int i = 0; i < 28; i++) { float a = TAU * i / 28; c.push_back(WC + W0 * t + E1 * ((ra(t) + .002f) * std::cos(a)) + E2 * ((rb(t) + .002f) * std::sin(a))); } return c; };
    for (float t : {TEND - .0088f, TEND - .0112f}) stitches(o, solid, lay(solid, ring(t), 0, true), .0030f, .00024f, THREAD, .00002f);
    // White cloth gets its own vertices: a finer weave without touching the palm's.
    std::vector<int> to(o.v.size(), -1);
    for (size_t i = 0; i < o.f.size(); i++) if (o.m[i] == G_WHITE) for (int& c : o.f[i]) {
        if (to[c] < 0) { to[c] = int(o.v.size()); Vert v = o.v[c]; v.uv.u *= .5f; v.uv.v *= .5f; o.v.push_back(v); }
        c = to[c];
    }
    // Printed faces get their own vertices, stored last.
    to.assign(o.v.size(), -1); printBase = o.v.size();
    for (size_t i = 0; i < o.f.size(); i++) if (o.m[i] == G_PRINT || o.m[i] == G_LABEL) for (int& c : o.f[i]) {
        if (to[c] < 0) { to[c] = int(o.v.size()); Vert v = o.v[c]; v.uv = flat(v.p); o.v.push_back(v); }
        c = to[c];
    }
    return o;
}
} // namespace glove

// ================================================================= TORSO (car-local)
namespace torso {
static const V SP = unit(V{.68f, 0, -.73f}), FR = unit(V{.73f, 0, .68f}); // spine down, chest forward
static float oriented(V p, V c, V r) { V d = p - c; return ell({dot(d, SP), d.y, dot(d, FR)}, {}, r); }
static float bare(V p) {
    V q{p.x, std::abs(p.y), p.z};
    float d = oriented(q, {-1.905f, 0, .565f}, {.185f, .165f, .102f});
    d = smin(d, cone(q, {-1.985f, .020f, .660f}, {-1.965f, .165f, .640f}, .046f, .052f), .055f);
    d = smin(d, ell(q, {-1.962f, .182f, .636f}, {.060f, .056f, .062f}), .045f);
    d = smin(d, oriented(q, V{-1.900f, .072f, .575f} + FR * .052f, {.080f, .074f, .052f}), .045f);
    d = smin(d, oriented(q, {-1.745f, 0, .415f}, {.17f, .148f, .104f}), .07f);
    d = smin(d, ell(q, {-1.625f, 0, .325f}, {.13f, .175f, .115f}), .06f);
    d = smin(d, cone(q, {-1.585f, .080f, .305f}, {-1.170f, .064f, .452f}, .084f, .062f), .05f);
    d = smin(d, cone(q, {-1.170f, .064f, .452f}, {-.955f, .0605f, .407f}, .062f, .0530f), .03f); // the shins end inside the footwell
    return d;
}
static float sd(V p) {
    float d = bare(p);
    if (d < .012f && d > -.016f) {
        float s = dot(p - V{-1.905f, 0, .565f}, SP);
        float warp = noise(p * 11) * 2.2f + noise(p * 27) * .5f;
        float belly = sst(.05f, .13f, s) * sst(.42f, .30f, s);
        d -= .0042f * belly * (std::pow(std::abs(std::sin(PI * (s / .034f + warp))), .7f) - .5f);
        float arm = sst(.095f, .15f, std::abs(p.y)) * sst(.20f, .05f, s);  // drag folds into the armpit
        d -= .0034f * arm * (std::pow(std::abs(std::sin(PI * ((s * .8f - std::abs(p.y) * .9f) / .036f + warp))), .75f) - .5f);
        d -= .0030f * (noise(p * V{26, 14, 26}) - .5f) + .0013f * (noise(p * 60) - .5f);
    }
    return d;
}
static float flank(V p) { // side stripe from the armhole down the leg
    float c = .132f + .020f * sst(-1.92f, -1.66f, p.x), w = lerp(.0030f, .0120f, sst(-1.90f, -1.66f, p.x)); return std::abs(std::abs(p.y) - c) - w;
}
static float over(V p) { return sd(p) - .0095f; } // belts ride over the collar legs
static V front(float s, float y, float up = .12f) { return project(sd, V{-1.905f, 0, .565f} + SP * s + FR * up + V{0, y, 0}, 12, .03f); }
// Seating height follows the wheel mount: the upper body moves with it, the hips and knees a little less, the feet hardly.
static float seat(float x) { return x < -1.60f ? lerp(1, .86f, sst(-1.82f, -1.60f, x)) : lerp(.86f, .32f, sst(-1.22f, -.94f, x)); }
static const float FWD = .070f; // the whole upper body sits this far ahead of the sculpted position, fading out at the shins
static float slide(float x) { return FWD * (1 - sst(-1.62f, -.94f, x)); }
static float cushion(float x, float y) { // top of the seat shell and tub floor under the driver (cockpit.cpp), plus padding
    static const float k[][2] = {{-2.04f, .245f}, {-1.925f, .165f}, {-1.78f, .135f}, {-1.62f, .150f}, {-1.47f, .190f}, {-1.36f, .226f}, {-1.27f, .150f}, {-1.12f, .200f}, {-.94f, .250f}};
    int i = 0; while (i < 7 && x > k[i + 1][0]) i++; float u = cl((x - k[i][0]) / (k[i + 1][0] - k[i][0]), 0, 1); return lerp(k[i][1], k[i + 1][1], u) + .082f * std::pow(std::min(1.f, std::abs(y) / (x > -1.36f ? .20f : .256f)), 4.f) + .005f;
}
static V rest(V w, float lift) { float x = w.x; for (int i = 0; i < 6; i++) x = w.x - slide(x); return {x, w.y, w.z - lift * seat(x)}; } // from the car back to the sculpt
static void lower(Part& o, float lift) {
    for (auto& v : o.v) {
        V p = v.p; const float g = (seat(p.x + .002f) - seat(p.x - .002f)) / .004f * lift, s = 1 + (slide(p.x + .002f) - slide(p.x - .002f)) / .004f;
        v.p = {p.x + slide(p.x), p.y, p.z + lift * seat(p.x)}; v.n = unit(V{(v.n.x - g * v.n.z) / s, v.n.y, v.n.z});
        if (v.p.x > -2.02f) { float c = cushion(v.p.x, v.p.y), d = v.p.z - c; if (d < .03f) v.p.z = c + .5f * (d + std::sqrt(d * d + 1.6e-4f)); } // weight flattens the hidden underside onto the seat
    }
}
static Part build() {
    Part o;
    Mesh m = sculpt(sd, {-2.13f, -.27f, .17f}, {-.87f, .27f, .74f}, .0055f, S_WHITE);
    cut(m, sd, flank, 0);
    for (size_t i = 0; i < m.f.size(); i++) {
        V p = (m.p[m.f[i][0]] + m.p[m.f[i][1]] + m.p[m.f[i][2]]) / 3;
        m.m[i] = flank(p) < 0 ? S_TEAL : S_WHITE;
    }
    finish(o, m, 60);
    auto pipe = [&](const std::vector<V>& c, float r, int mat) { auto l = lay(sd, c, r * .3f); hose(o, l, r, mat, 8); for (int s : {-1, 1}) { std::vector<V> q; for (size_t i = 0; i < l.size(); i++) { V t = unit(l[std::min(i + 1, l.size() - 1)] - l[i ? i - 1 : 0]); q.push_back(l[i] + cross(unit(grad(sd, l[i])), t) * (s * .0034f)); } stitches(o, sd, q, .0042f, .00035f, THREAD); } };
    for (int s : {-1, 1}) { std::vector<V> c; for (int i = 0; i <= 12; i++) { V p = front(.02f + i * .022f, s * .12f, .05f); p.y = s * (.126f + .020f * sst(-1.92f, -1.66f, p.x)); c.push_back(project(sd, p + V{0, 0, .02f}, 10)); } pipe(c, .0009f, S_TEAL); }
    // Zip fly and collar.
    { std::vector<V> c; for (int i = 0; i <= 14; i++) c.push_back(front(-.112f + i * .026f, .012f)); ribbon(o, sd, c, .030f, .0002f, .0018f, S_WHITE, S_WHITE, 8); auto l = c; for (V& p : l) p.y += .0125f; stitches(o, [](V p) { return sd(p) - .0021f; }, lay(sd, l, 0), .0040f, .00035f, THREAD); }
    {
        const int nu = 96, nv = 15; std::vector<V> p; std::vector<UV> uv; Mesh k;
        for (int j = 0; j < nv; j++) for (int i = 0; i < nu; i++) {
            float a = TAU * i / nu, t = j / float(nv - 1);
            float prof[2]; // r offset, z
            float w = t * 2; bool in = w > 1; float h = in ? 2 - w : w;
            prof[0] = (in ? -.0032f : 0) + .0016f * std::sin(PI * h); prof[1] = h * .036f + .0008f * std::sin(3 * a);
            float r = .0615f + prof[0] - .004f * h + .0008f * (noise({std::cos(a) * 4, std::sin(a) * 4, t * 3}) - .5f);
            V c = V{-1.968f, 0, .682f} + V{.10f, 0, 1.f} * prof[1];
            p.push_back(c + V{r * 1.04f * std::cos(a), r * std::sin(a), 0} + V{0, 0, -.016f * std::cos(a)}); uv.push_back({a * .062f, prof[1]});
        }
        grid(k, p, uv, nu, nv, S_WHITE, true); finish(o, k, 60);
    }
    // Head-restraint collar: carbon yoke with two legs under the belts and a raised back.
    for (int s : {-1, 1}) {
        std::vector<V> c;
        for (V g : {V{-2.055f, .040f, .72f}, V{-2.030f, .068f, .735f}, V{-1.985f, .080f, .73f}, V{-1.930f, .080f, .72f}, V{-1.885f, .076f, .69f}, V{-1.845f, .070f, .655f}, V{-1.815f, .066f, .62f}}) c.push_back({g.x, g.y * s, g.z});
        ribbon(o, sd, c, .046f, .0004f, .0060f, H_CARBON, H_CARBON, 12);
        auto pad = lay(sd, {c[2], c[3], c[4], c[5]}, .0005f); for (V& p : pad) p.y += s * .0245f; for (V& p : pad) p = project(sd, p) + unit(grad(sd, p)) * .0025f;
        hose(o, pad, .0032f, H_GASKET, 10);
    }
    {
        const int nu = 61, nv = 17; std::vector<V> p; std::vector<UV> uv; Mesh k; // rear collar wall
        for (int j = 0; j < nv; j++) for (int i = 0; i < nu; i++) {
            float a = lerp(-1.75f, 1.75f, i / float(nu - 1)), t = j / float(nv - 1); bool in = t > .5f; float h = in ? 2 - 2 * t : 2 * t;
            float e = std::abs(a) / 1.75f, top = .790f - .048f * e * e * e, z = lerp(.690f, top, h), r = .088f + (in ? -.0050f : 0) + .010f * h;
            float rim = .0025f * std::sin(PI * cl(std::abs(t - .5f) * 9, 0, 1) * .5f); (void)rim;
            p.push_back({-1.975f - r * 1.02f * std::cos(a), r * std::sin(a) * 1.04f, z}); uv.push_back({a * .09f, z});
        }
        grid(k, p, uv, nu, nv, H_CARBON); for (auto& q : k.f) std::swap(q[1], q[2]);
        finish(o, k, 45);
        for (int s : {-1, 1}) { std::vector<V> c; for (int j = 0; j <= 10; j++) { float h = j / 10.f, r = .0855f + .010f * h; c.push_back({-1.975f - r * 1.02f * std::cos(1.75f), s * r * 1.04f * std::sin(1.75f), lerp(.690f, .742f, h)}); } hose(o, c, .0030f, H_CARBON, 10); }
    }
    // Harness.
    const V bk = front(.205f, 0) + FR * .010f;
    for (int s : {-1, 1}) {
        std::vector<V> c;
        for (V g : {V{-2.082f, .075f, .690f}, V{-2.035f, .076f, .728f}, V{-1.985f, .079f, .733f}, V{-1.930f, .078f, .720f}, V{-1.880f, .073f, .685f}, V{-1.840f, .064f, .64f}, V{-1.800f, .049f, .585f}, V{-1.765f, .032f, .54f}}) c.push_back({g.x, g.y * s, g.z});
        ribbon(o, over, c, .044f, .0004f, .0022f, BELT, BELT_E, 14);
        ribbon(o, sd, {V{-1.700f, s * .205f, .33f}, V{-1.700f, s * .165f, .42f}, V{-1.720f, s * .11f, .49f}, V{-1.738f, s * .036f, .53f}}, .044f, .0010f, .0022f, BELT, BELT_E, 14);
        ribbon(o, sd, {V{-1.560f, s * .030f, .43f}, V{-1.620f, s * .026f, .45f}, V{-1.690f, s * .018f, .49f}}, .034f, .0010f, .0022f, BELT, BELT_E, 10);
        // three-bar adjuster on each shoulder belt
        V a = project(over, V{-1.845f, s * .0655f, .645f}, 10), an = unit(grad(over, a)), dir = unit(V{-1.800f, s * .049f, .585f} - V{-1.880f, s * .073f, .685f}); Frame x = facing(a + an * .0040f, an, dir);
        for (float t : {-.013f, 0.f, .013f}) hose(o, {x.pt({t, -.025f, 0}), x.pt({t, 0, .0004f}), x.pt({t, .025f, 0})}, .0021f, STEELM, 12);
        for (float t : {-.025f, .025f}) hose(o, {x.pt({-.0145f, t, 0}), x.pt({.0145f, t, 0})}, .0026f, STEELM, 12);
        for (V l : {V{-.030f, s * .019f, 0}, V{.002f, s * .036f, 0}, V{.030f, s * .013f, 0}}) { // latch tongues
            Frame b = facing(bk, FR, SP); V d = unit(l); hose(o, {b.pt(d * .024f - V{0, 0, .001f}), b.pt(d * .046f - V{0, 0, .003f})}, .0052f, STEELM, 14);
        }
    }
    lathe(o, facing(bk, FR, SP), {{.031f, -.012f}, {.031f, .004f}, {.0295f, .006f}, {.024f, .0066f}, {.0235f, .0054f}, {.0205f, .0054f}, {.0200f, .0120f}, {.0185f, .0134f}, {.0065f, .0140f}, {.0060f, .0128f}, {0, .0128f}},
          {DARKM, DARKM, STEELM, STEELM, DARKM, H_PIPE, H_PIPE, H_SILVER, DARKM, DARKM}, 72);
    screw(o, bk + FR * .0128f, FR, .0030f);
    return o;
}
} // namespace torso

// ================================================================= per-frame rig
struct Sink { Scene& s; const int* id; };
static void put(Sink& k, const std::vector<Vert>& v, const Part& p, bool flip) {
    size_t b = k.s.tris.size(); k.s.tris.resize(b + p.f.size()); Tri* t = &k.s.tris[b];
    for (size_t i = 0; i < p.f.size(); i++) { auto& q = p.f[i]; t[i] = {v[q[0]], v[q[flip ? 2 : 1]], v[q[flip ? 1 : 2]], k.id[p.m[i]]}; }
}
static void place(Sink& k, const Part& p, const Frame& x) {
    static thread_local std::vector<Vert> v; v.resize(p.v.size());
    for (size_t i = 0; i < v.size(); i++) v[i] = {x.pt(p.v[i].p), x.dir(p.v[i].n), p.v[i].uv};
    put(k, v, p, dot(cross(x.x, x.y), x.z) < 0);
}
// ---- Arm and hand rig. One table row per 5 degrees of wheel; every value is a pure function of the wheel angle, so motion blur stays continuous.
struct Rig { V shoulder, shift; float swivel, roll, pivot, lag; V j[5][4]; }; // lag: how far a loosened hand trails the wheel, turning about the middle of the grip
static Rig rig(float deg) { // uniform cubic B-spline through the table (C2)
    constexpr int LAST = int(std::size(RIG)) - 1; const float raw = deg / 5 + LAST * .5f, u = cl(raw, 0, LAST), over = raw - u; int i = std::min(LAST - 1, int(u)); float t = u - i, c[55] = {};
    const float w[4] = {(1 - t) * (1 - t) * (1 - t) / 6, (3 * t * t * t - 6 * t * t + 4) / 6, (-3 * t * t * t + 3 * t * t + 3 * t + 1) / 6, t * t * t / 6};
    for (int k = 0; k < 4; k++) { const short* q = RIG[std::min(LAST, std::max(0, i + k - 1))]; for (int n = 0; n < 55; n++) c[n] += w[k] * q[n]; }
    // Past the table (180 degrees either way) the hand stays locked to the wheel: each column runs out its end slope over about 5 degrees instead of stopping dead.
    if (over != 0) { const short *a = RIG[over < 0 ? 0 : LAST - 1], *b = RIG[over < 0 ? 1 : LAST]; const float e = std::copysign(1 - std::exp(-std::abs(over)), over); for (int n = 0; n < 55; n++) c[n] += .5f * (b[n] - a[n]) * e; }
    Rig r; r.shoulder = V{c[0], c[1], c[2]} * 1e-5f; r.swivel = c[3] * 1e-4f; r.roll = c[4] * 1e-4f; r.pivot = c[5] * 1e-4f; r.lag = c[53] * 1e-4f; r.shift = V{c[6], c[54], c[7]} * 1e-5f;
    for (int f = 0; f < 5; f++) { r.j[f][0] = f < 4 ? glove::F[f].p[0] : glove::TH[0]; for (int s = 1; s < 4; s++) r.j[f][s] = V{c[8 + f * 9 + s * 3 - 3], c[8 + f * 9 + s * 3 - 2], c[8 + f * 9 + s * 3 - 1]} * 1e-5f; }
    return r;
}
struct Arm { V S, E, W, axisIn, axisOut, B; float twist, dorsal; };
static const float LU = .318f, LF = .258f;
static const float PADDLE_X = .045f, PADDLE_Z = -.0515f, PADDLE_TURN = .115f; // hinge agreed with cockpit.cpp
struct Hand {
    Frame g; Rig k; V bendAxis; float bend; Arm arm; V col[3];
    void set() { for (int i = 0; i < 3; i++) { V e{float(i == 0), float(i == 1), float(i == 2)}; col[i] = rot(rot(rot(e, V{1, 0, 0}, k.pivot), V{0, 1, 0}, -k.roll), V{0, 0, 1}, k.lag); } }
    V turn(V d) const { return col[0] * d.x + col[1] * d.y + col[2] * d.z; }
    V back(V d) const { return {dot(col[0], d), dot(col[1], d), dot(col[2], d)}; }
    V grip(V p) const { return glove::GC + turn(p + k.shift - glove::GC); }          // glove space to wheel space
    V ungrip(V p) const { return glove::GC + back(p - glove::GC) - k.shift; }
    V pt(V p) const { return g.pt(grip(p)); }
    V dir(V d) const { return g.dir(turn(d)); }
};
// The index goes to its paddle only when the pose's own paddle fields ask for it: no shift times are kept here. Fully there at .05 of
// the pull, so a path that wants the finger early on a raised hand can hold .05 ahead of the shift.
static const float HOLD = -20; // the raised index is on its paddle down to this angle, and past it only for a shift
static Hand reach(float steer, float gx, float gy, int s, float pull, float on = 0) { // everything but the forearm twist
    const float a = wheel_mount::RAKE; const V N{-std::cos(a), 0, std::sin(a)}; const float deg = s * steer * 180 / PI;
    Hand h; h.g.x = rot(V{0, 1, 0}, N, steer) * float(s); h.g.y = rot(V{std::sin(a), 0, std::cos(a)}, N, steer); h.g.z = N; h.g.o = wheel_mount::centre();
    h.k = rig(deg); h.set();
    if (on > 0 && deg < HOLD) { // the same way round the paddle's edge as in the table, held in wheel space
        Hand u; u.k = rig(lerp(deg, HOLD, on)); u.set(); V* j = h.k.j[0]; float L0 = len(j[1] - j[0]), L1 = len(j[2] - j[1]);
        for (int q : {1, 2, 3}) j[q] = h.ungrip(u.grip(u.k.j[0][q]));
        // Sliding across the plate the pad rides 1.2 mm clear, and settles on it only at the end.
        const float v = lerp(deg, HOLD, on), clear = .0012f * sst(-33, -28.5f, v) * sst(HOLD, -23.5f, v); for (int q : {2, 3}) { V p = h.grip(j[q]); p.z -= clear; j[q] = h.ungrip(p); }
        for (int it = 0; it < 24; it++) { j[1] = j[0] + unit(j[1] - j[0]) * L0; j[1] = j[2] + unit(j[1] - j[2]) * L1; }
    }
    if (pull > 0 && deg < 66 && (deg > -30 || on > 0)) { // the index pad rides on the paddle about the paddle's own hinge
        V* j = h.k.j[0]; float t = PADDLE_TURN * pull * sst(66, 61, deg) * std::max(on, sst(-30, -25, deg)), c = std::cos(t), n = std::sin(t); V p2 = j[2];
        for (int q : {2, 3}) { V p = h.grip(j[q]); float dx = p.x - PADDLE_X, dz = p.z - PADDLE_Z; j[q] = h.ungrip({PADDLE_X + dx * c - dz * n, p.y, PADDLE_Z + dx * n + dz * c}); }
        // first and second bones keep their length: put the middle joint back on both circles, nearest where it was
        float L0 = len(j[1] - j[0]), L1 = len(p2 - j[1]); for (int it = 0; it < 12; it++) { j[1] = j[0] + unit(j[1] - j[0]) * L0; j[1] = j[2] + unit(j[1] - j[2]) * L1; }
    }
    V S{-1.960f + torso::FWD - .004f * gx + h.k.shoulder.x, s * (.184f + h.k.shoulder.y) - .004f * gy, .640f + wheel_mount::lift() + h.k.shoulder.z}, W = h.pt(glove::WC), d = W - S; const float mx = .985f * (LU + LF);
    if (len(d) > mx) { S += unit(d) * (len(d) - mx); d = W - S; }
    float L = std::max(.10f, len(d)); V u = unit(d), p = unit(V{0, 0, -1} + u * u.z), b = cross(u, p) * float(s); // b: outward
    float q = (LU * LU - LF * LF + L * L) / (2 * L), z = std::sqrt(std::max(0.f, LU * LU - q * q));
    V E = S + u * q + (p * std::cos(h.k.swivel) + b * std::sin(h.k.swivel)) * z;
    V hand = h.dir(glove::W0), want = unit(E - W), k = cross(hand, want); h.bend = std::atan2(len(k), dot(hand, want)); h.bendAxis = h.bend > 1e-4f ? unit(k) : V{0, 0, 1};
    Arm& r = h.arm; r.S = S; r.E = E; r.W = W; r.axisIn = unit(E - S); r.axisOut = unit(W - E); r.B = unit(cross(r.axisIn, r.axisOut));
    // Angle of the back of the hand round the forearm, 0 = outside of the elbow; the sleeve uses the same angle.
    V dorsal = rot(h.dir(glove::E1), h.bendAxis, h.bend), n1 = cross(r.B, r.axisOut), b1 = cross(r.axisOut, n1); r.dorsal = std::atan2(dot(dorsal, b1), -dot(dorsal, n1)); r.twist = 0; return h;
}
static Hand solve(const Pose& q, int s, float pull = 0) {
    Hand h = reach(q.steer, cl(q.ax / 45, -1.3f, 1.f), cl(q.ay / 45, -1.2f, 1.2f), s, pull, sst(0, .05f, pull));
    // Unwrapped forearm angle, walked once from straight ahead so it never jumps.
    static const std::array<std::array<float, 401>, 2> walk = [] { std::array<std::array<float, 401>, 2> w; for (int c = 0; c < 2; c++) for (int dir : {1, -1}) { float last = 0; for (int i = 200; i >= 0 && i <= 400; i += dir) { float a = reach((i - 200) * PI / 180, 0, 0, c ? 1 : -1, 0).arm.dorsal; if (i != 200) a += TAU * std::round((last - a) / TAU); w[c][i] = last = a; } } return w; }();
    float near = walk[s > 0][int(std::lround(cl(q.steer * 180 / PI, -200, 200))) + 200], &a = h.arm.dorsal; a += TAU * std::round((near - a) / TAU);
    h.arm.twist = a - walk[s > 0][200]; // rest is the straight-ahead hand, where the elbow and hand line up
    return h;
}
// ---- Glove skin: rigid bones blended at the joints, plus the wrist.
struct Skin { struct Bone { int v; int c; float w[3]; }; struct Fold { int v; float t, c, s; }; std::vector<float> wrist; std::vector<Bone> bone; std::vector<Fold> fold; std::vector<V> face; };
static void faceNormals(const Part& g, const std::vector<Vert>& v, std::vector<V>& n) { // area-weighted, from the surface itself
    n.assign(v.size(), {}); for (auto& f : g.f) { V c = cross(v[f[1]].p - v[f[0]].p, v[f[2]].p - v[f[0]].p); n[f[0]] += c; n[f[1]] += c; n[f[2]] += c; }
    for (V& q : n) { float l = len(q); q = l > 1e-14f ? q / l : V{}; }
}
static Skin weigh(const Part& g) {
    using namespace glove; Skin w; size_t n = g.v.size(); w.wrist.resize(n); faceNormals(g, g.v, w.face);
    for (size_t i = 0; i < n; i++) {
        V p = g.v[i].p; float t = along(p); w.wrist[i] = sst(-.034f, .044f, t);
        if (t > -.030f && t < .070f) { V d = p - WC; float a = dot(d, E1), b = dot(d, E2), l = std::max(1e-4f, std::hypot(a, b)); w.fold.push_back({int(i), t, a / l, b / l}); }
        if (t > .01f) continue;
        float d[5]; for (int c = 0; c < 4; c++) d[c] = fingerD(p, c); d[4] = thumbD(p);
        for (int c = 0; c < 5; c++) {
            const V* j = c < 4 ? F[c].p : TH; float other = 1; for (int k = 0; k < 5; k++) if (k != c) other = std::min(other, d[k]);
            float m = sst(c < 4 ? -.0016f : -.0050f, c < 4 ? .0016f : .0050f, other - d[c]) * (c < 4 ? sst(.012f, .004f, d[c]) : sst(.016f, .003f, d[c])); if (m <= 0) continue;
            V e0 = unit(j[1] - j[0]), e1 = unit(j[2] - j[1]), e2 = unit(j[3] - j[2]); float s = dot(p - j[0], e0);
            float a0 = c < 4 ? sst(-.010f, .016f, s) : sst(.004f, .040f, s), w1 = sst(-.0075f, .0075f, dot(p - j[1], unit(e0 + e1))), w2 = sst(-.0065f, .0065f, dot(p - j[2], unit(e1 + e2))); if (a0 <= 0) continue;
            w.bone.push_back({int(i), c, {m * a0 * (1 - w1), m * a0 * w1 * (1 - w2), m * a0 * w1 * w2}});
        }
    }
    return w;
}
static void hands(Sink& k, const Part& g, const Skin& w, const Hand& h, bool leftHand) {
    static thread_local std::vector<Vert> v; v = g.v; static thread_local std::vector<V> dp, face; dp.assign(v.size(), {});
    struct B { V q, r, x, y, z; } b[5][3];
    for (int c = 0; c < 5; c++) for (int s = 0; s < 3; s++) {
        const V* q = c < 4 ? glove::F[c].p : glove::TH; V a = unit(q[s + 1] - q[s]), e = unit(h.k.j[c][s + 1] - h.k.j[c][s]), x = cross(a, e); float l = len(x), t = std::atan2(l, dot(a, e)); x = l > 1e-6f ? x / l : V{0, 1, 0};
        b[c][s] = {q[s], h.k.j[c][s], rot(V{1, 0, 0}, x, t), rot(V{0, 1, 0}, x, t), rot(V{0, 0, 1}, x, t)};
    }
    for (auto& e : w.bone) { const Vert& o = g.v[e.v]; for (int s = 0; s < 3; s++) if (e.w[s] > 0) { const B& c = b[e.c][s]; V d = o.p - c.q; dp[e.v] += (c.r + c.x * d.x + c.y * d.y + c.z * d.z - o.p) * e.w[s]; } }
    // Cloth stacks on the inside of the wrist bend.
    V want = h.back({dot(unit(h.arm.E - h.arm.W), h.g.x), dot(unit(h.arm.E - h.arm.W), h.g.y), dot(unit(h.arm.E - h.arm.W), h.g.z)}); float ia = dot(want, glove::E1), ib = dot(want, glove::E2), il = std::max(1e-4f, std::hypot(ia, ib)), amp = .0062f * std::min(h.bend, .7f); ia /= il; ib /= il;
    for (auto& f : w.fold) {
        float in = f.c * ia + f.s * ib; if (in <= 0) continue; float q = f.t / .0150f + .22f * f.s + .12f * f.c, win = sst(-.030f, -.010f, f.t) * sst(.070f, .030f, f.t), a = amp * in * win;
        const Vert& o = g.v[f.v]; if (dot(o.n, glove::E1 * f.c + glove::E2 * f.s) < .2f) continue; // leave the hollow inside alone
        dp[f.v] += o.n * (a * (.5f + .5f * std::cos(TAU * q)));
    }
    const V W = h.arm.W;
    for (size_t i = 0; i < v.size(); i++) {
        V x = h.pt(g.v[i].p + dp[i]); float a = w.wrist[i] * h.bend; UV uv = g.v[i].uv;
        if (a > 0) x = W + rot(x - W, h.bendAxis, a);
        if (i >= glove::printBase) uv = glove::atlas(uv, dot(g.v[i].p - glove::WC, glove::E1) > -.002f || uv.v < glove::LT - .03f, leftHand);
        v[i] = {x, {}, uv};
    }
    // Shading follows the posed cloth: turn each rest normal the way its own patch of surface turned.
    faceNormals(g, v, face); const float hand = dot(cross(h.g.x, h.g.y), h.g.z) < 0 ? -1.f : 1.f;
    for (size_t i = 0; i < v.size(); i++) {
        float a = w.wrist[i] * h.bend; V n = h.dir(g.v[i].n), from = h.dir(w.face[i]), to = face[i] * hand; if (a > 0) { n = rot(n, h.bendAxis, a); from = rot(from, h.bendAxis, a); }
        V x = cross(from, to); float l = len(x); if (l > 1e-5f) n = rot(n, x / l, std::atan2(l, dot(from, to)));
        v[i].n = unit(n);
    }
    put(k, v, g, dot(cross(h.g.x, h.g.y), h.g.z) < 0);
}
static void sleeve(Sink& k, const Hand& h, int side) {
    const Arm& r = h.arm; const int NS = 280, NC = 132; const float fil = .062f, d0 = -(LU + pilotsleeve::LEAD), d1 = LF - pilotsleeve::END, total = d1 - d0;
    static thread_local std::vector<V> P, N; P.assign(NS * NC, {}); N.assign(NS * NC, {});
    const V in = r.axisIn, out = r.axisOut, n0 = cross(r.B, in), n1 = cross(r.B, out), b1 = cross(out, n1);
    pilotsleeve::Bend w; w.elbow = std::acos(cl(dot(in, out), -1, 1)); w.wrist = h.bend; w.dorsal = r.dorsal; w.twist = r.twist; w.LU = LU; w.LF = LF;
    { V hand = -h.dir(glove::W0), c = hand - out * dot(hand, out); w.wristDir = std::atan2(dot(c, b1), -dot(c, n1)); } // the hand leans toward the inside of the bend
    w.hemA = glove::ra(.082f) - glove::WALL; w.hemB = glove::rb(.082f) - glove::WALL; w.endA = glove::ra(.044f) - glove::WALL; w.endB = glove::rb(.044f) - glove::WALL;
    for (int j = 0; j < NS; j++) {
        float d = d0 + total * j / (NS - 1); V c, t;
        if (d < -fil) { c = r.E + in * d; t = in; }
        else if (d > fil) { c = r.E + out * d; t = out; }
        else { float u = (d + fil) / (2 * fil); V p0 = r.E - in * fil, p2 = r.E + out * fil; c = mix(mix(p0, r.E, u), mix(r.E, p2, u), u); t = unit(mix(in, out, u)); }
        V n = unit(mix(n0, n1, cl((d + fil) / (2 * fil), 0, 1))); n = unit(n - t * dot(n, t)); V b = cross(t, n); // n: toward the inside of the bend
        for (int i = 0; i < NC; i++) { float f = TAU * i / NC, e = pilotsleeve::radius(d, f, w, side); P[j * NC + i] = c + n * (-std::cos(f) * e) + b * (std::sin(f) * e); }
    }
    for (int j = 0; j < NS; j++) for (int i = 0; i < NC; i++) {
        V du = P[j * NC + (i + 1) % NC] - P[j * NC + (i + NC - 1) % NC], dv = P[std::min(j + 1, NS - 1) * NC + i] - P[std::max(j - 1, 0) * NC + i];
        N[j * NC + i] = unit(cross(du, dv));
    }
    V probe = P[60 * NC] - P[60 * NC + NC / 2]; bool flip = dot(N[60 * NC], probe) < 0; // decided once from the upper arm
    auto vert = [&](int j, int i) { int q = j * NC + i % NC; return Vert{P[q], flip ? -N[q] : N[q], {i * (.28f / NC), total * j / (NS - 1)}}; };
    auto& T = k.s.tris;
    for (int j = 0; j + 1 < NS; j++) for (int i = 0; i < NC; i++) {
        Vert a = vert(j, i), b = vert(j, i + 1), c = vert(j + 1, i + 1), d = vert(j + 1, i); const int m = k.id[S_WHITE];
        if (flip) { T.push_back({a, c, b, m}); T.push_back({a, d, c, m}); }
        else { T.push_back({a, b, c, m}); T.push_back({a, c, d, m}); }
    }
    // Two lengthwise seams that turn with the cloth.
    Part x; x.v.reserve(24000);
    for (float f0 : {.5f * PI, 1.5f * PI}) for (float o : {0.f, .0034f}) {
        std::vector<V> l; for (int j = 26; j < NS - 4; j++) { float d = d0 + total * j / (NS - 1), f = f0 + r.twist * pilotsleeve::ease(.02f, LF - pilotsleeve::HEM - .004f, d) + o / .05f, u = f / TAU * NC; int i = int(std::floor(u)); float t = u - i; auto at = [&](int c) { int q = j * NC + ((c % NC) + NC) % NC; return P[q] + (flip ? -N[q] : N[q]) * .0002f; }; l.push_back(mix(at(i), at(i + 1), t)); }
        auto q = resample(l, 760); for (size_t i = 0; i + 3 < q.size(); i += 5) hose(x, {q[i], (q[i + 1] + q[i + 2]) * .5f, q[i + 3]}, .00034f, THREAD, 5, false, .5f);
    }
    put(k, x.v, x, false);
}
static void strap(Part& o, V a, V b, V nrm, float w, float sag, int mat, int edge) { // short free webbing
    const int n = 14, nu = 6; std::vector<V> p; std::vector<UV> uv; V d = unit(b - a), x = unit(cross(nrm, d)), u = cross(d, x);
    for (int i = 0; i < n; i++) for (int j = 0; j < nu; j++) {
        float t = i / float(n - 1); static const float ex[6] = {-1, -1, 1, 1, 1, -1}, ez[6] = {-1, 1, 1, 1, -1, -1};
        p.push_back(mix(a, b, t) + V{0, 0, -sag * 4 * t * (1 - t)} + x * (ex[j] * w * .5f) + u * (ez[j] * .0009f)); uv.push_back({ex[j] * w * .5f, t * len(b - a)});
    }
    Mesh m; grid(m, p, uv, nu, n, mat, false); for (size_t i = 0; i < m.m.size(); i++) if (int(i / 2) % (nu - 1) != 1) m.m[i] = edge;
    for (int i = 0; i + 1 < n; i++) for (int j = 0; j + 1 < nu; j++) {
        int q = i * nu + j; V f = cross(m.p[q + 1] - m.p[q], m.p[q + nu] - m.p[q]);
        V nn = len(f) > 1e-12f ? unit(f) : u; if (dot(nn, (m.p[q] + m.p[q + 1]) * .5f - mix(a, b, i / float(n - 1)) + V{0, 0, sag * 4 * (i / float(n - 1)) * (1 - i / float(n - 1))}) < 0) nn = -nn;
        int s = int(o.v.size()); for (int c : {q, q + 1, q + 1 + nu, q + nu}) o.v.push_back({m.p[c], nn, m.uv[c]});
        bool fl = dot(f, nn) < 0; int mm = m.m[(i * (nu - 1) + j) * 2];
        o.f.push_back(fl ? std::array<int, 3>{s, s + 2, s + 1} : std::array<int, 3>{s, s + 1, s + 2}); o.f.push_back(fl ? std::array<int, 3>{s, s + 3, s + 2} : std::array<int, 3>{s, s + 2, s + 3});
        o.m.push_back(mm); o.m.push_back(mm);
    }
}
static Frame head(const Pose& q) { const driver_head::Head h = driver_head::pose(q); Frame f; f.x = h.x; f.y = h.y; f.z = h.z; f.o = h.o; return f; }
struct Assets { Part helmet, glove, torso; Skin w; Assets() : helmet(helm::build()), glove(glove::build()), torso(torso::build()), w(weigh(glove)) { torso::lower(torso, wheel_mount::lift()); } };
static const Assets& assets() { static const Assets a; return a; }

} // namespace pilotrig

void pilot(Scene& s, const Pose& q) {
    using namespace pilotrig;
    const Assets& A = assets();
    const int U = -2; // sticky, UV-driven micro detail
    int id[ROLES];
    id[H_WHITE] = s.mat(rgb(0xeceeed), .30f, 0, PAINT, 1, {}, U);
    id[H_SILVER] = s.mat(rgb(0xb3babd), .32f, .85f, PAINT, 1, {}, U);
    id[H_PIPE] = s.mat(rgb(0x4a1220), .30f, 0, PAINT, 1, {}, U);
    id[H_VISOR] = s.mat({.050f, .078f, .086f}, .03f, 1, PLAIN, 1, {}, U);
    id[H_STRIP] = s.mat(rgb(0x052d31), .22f, 0, PLAIN, .6f, {}, U);
    id[H_GASKET] = s.mat({.014f, .014f, .015f}, .72f, 0, RUBBER, 0, {}, U);
    id[H_CARBON] = s.mat({.022f, .023f, .024f}, .28f, 0, CARBON, 1, {}, U);
    id[H_BLACK] = s.mat({.008f, .008f, .008f}, .75f, 0, PLAIN, 0, {}, U);
    id[STEELM] = s.mat({.56f, .57f, .58f}, .24f, 1, STEEL, 0, {}, U);
    id[DARKM] = s.mat({.085f, .090f, .095f}, .34f, 1, STEEL, 0, {}, U);
    const V white{.700f, .692f, .668f}; /* cotton under track light: leaves headroom so folds shade */ const int art = s.texture("assets/pilot_gloves.ppm");
    id[G_WHITE] = s.mat(white, .80f, 0, FABRIC, 0, {}, U);
    id[G_PALM] = s.mat(rgb(0x18181a), .88f, 0, FABRIC, 0, {}, U);
    id[G_PAD] = s.mat(rgb(0x4b4b50), .52f, 0, PLAIN, 0, {}, U);
    id[G_FRAY] = s.mat(rgb(0xefede6), .92f, 0, FABRIC, 0, {}, U);
    id[G_PRINT] = s.mat(white * 1.116f, .80f, -1, FABRIC, 0, {}, art); // metal -1: weave is baked into the map
    id[G_LABEL] = s.mat({1.f, 1.f, 1.f}, .55f, 0, PLAIN, 0, {}, art);
    id[THREAD] = s.mat(rgb(0xd2cfc5), .70f, 0, PLAIN, 0, {}, U);
    id[THREAD_T] = s.mat(rgb(0x2a2c2e), .60f, 0, PLAIN, 0, {}, U);
    id[S_WHITE] = s.mat(white, .84f, 0, FABRIC, 0, {}, U);
    id[S_TEAL] = s.mat(rgb(0x006f6c), .82f, 0, FABRIC, 0, {}, U);
    id[S_GREY] = s.mat(rgb(0x9aa2a5), .88f, 0, FABRIC, 0, {}, U);
    id[S_PIPE] = s.mat(rgb(0xb7bec1), .42f, .35f, PLAIN, 0, {}, U);
    id[BELT] = s.mat(rgb(0x23292c), .62f, 0, FABRIC, 0, {}, U);
    id[BELT_E] = s.mat(rgb(0x17191b), .62f, 0, FABRIC, 0, {}, U);
    id[KNIT] = s.mat(rgb(0xe6e4dd), .92f, 0, FABRIC, 0, {}, U);
    id[BLACKF] = s.mat(rgb(0x15181a), .88f, 0, FABRIC, 0, {}, U);
    id[HOSE] = s.mat({.018f, .019f, .020f}, .45f, 0, RUBBER, 0, {}, U);
    Sink k{s, id};
    s.tris.reserve(s.tris.size() + 1100000);

    Frame H = head(q);
    place(k, A.helmet, H);
    float gy = cl(q.ay / 45, -1.2f, 1.2f), gx = cl(q.ax / 45, -1.3f, 1.f);
    Frame T; T.o = {-.004f * gx, -.004f * gy, 0};
    place(k, A.torso, T);
    T.o.x += torso::FWD; T.o.z = wheel_mount::lift(); // attachment points on the shoulders

    Part d; // neck, tethers and leads: endpoints on both head and torso
    {
        const int nu = 64, nv = 20; V a = T.pt({-1.972f, 0, .690f}), b = H.pt({-.018f, 0, -.098f}); Mesh m; std::vector<V> p; std::vector<UV> uv;
        for (int j = 0; j < nv; j++) for (int i = 0; i < nu; i++) {
            float t = j / float(nv - 1), f = TAU * i / nu; V c = mix(a, b, t);
            float r = lerp(.0560f, .0640f, t) + .0012f * std::sin(t * 26 + 1.5f * std::sin(f + 1)) * std::sin(PI * t);
            p.push_back(c + V{r * std::cos(f), r * std::sin(f), 0}); uv.push_back({f * .06f, t * .09f});
        }
        grid(m, p, uv, nu, nv, KNIT, true); finish(d, m, 80);
    }
    for (int c : {-1, 1}) {
        V a = H.pt({-.0795f, c * .1065f, -.0750f}), b = T.pt({-2.045f, c * .066f, .768f});
        strap(d, a, b, H.dir({-.4f, c * .9f, 0}), .017f, .002f, BELT, BELT_E);
    }
    hose(d, spline({H.pt({.088f, .064f, -.112f}), H.pt({.088f, .074f, -.142f}), T.pt({-1.862f, .092f, .720f}), T.pt({-1.862f, .112f, .672f}), T.pt({-1.850f, .124f, .630f})}, 14), .0044f, HOSE, 14); // drink tube
    {
        std::vector<V> c = spline({H.pt({-.030f, -.100f, -.104f}), H.pt({-.026f, -.106f, -.130f}), T.pt({-1.958f, -.118f, .728f}), T.pt({-1.915f, -.112f, .705f}), T.pt({-1.880f, -.105f, .672f})}, 40), o;
        for (size_t i = 0; i < c.size(); i++) { float w = i / float(c.size() - 1), e = sst(.10f, .22f, w) * sst(.92f, .80f, w) * .0034f, f = i * .78f; V t = unit(c[std::min(i + 1, c.size() - 1)] - c[i ? i - 1 : 0]), x = unit(cross(t, {1.f, 0, 0})); o.push_back(c[i] + (x * std::cos(f) + cross(t, x) * std::sin(f)) * e); }
        hose(d, o, .0017f, HOSE, 9); // coiled radio lead
    }
    put(k, d.v, d, false);

    for (int c : {1, -1}) {
        Hand h = solve(q, c, cl(c > 0 ? q.paddleDown : q.paddleUp, 0, 1));
        hands(k, A.glove, A.w, h, c > 0);
        sleeve(k, h, c);
    }
}
