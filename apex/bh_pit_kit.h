#pragma once
// Shared pieces for pitlane.cpp: building frame, solids, lettering and materials.
// Building frame: u runs with the traffic, v runs away from the track into the building,
// z is up. v = 0 is the front roof edge of the pit building, u = 0 the end of its south wing head.
#include "scene.h"
#include "pitlane_type.h"
#include <functional>

namespace BHPIT {

constexpr V Z{0, 0, 1};
struct P2 { float x, y; };
inline P2 operator+(P2 a, P2 b) { return {a.x + b.x, a.y + b.y}; }
inline P2 operator-(P2 a, P2 b) { return {a.x - b.x, a.y - b.y}; }
inline P2 operator*(P2 a, float k) { return {a.x * k, a.y * k}; }
inline float crs(P2 a, P2 b) { return a.x * b.y - a.y * b.x; }
inline float hash(int i, int salt) {
    uint32_t h = uint32_t(i) * 374761393u + uint32_t(salt) * 668265263u + 0x9e3779b9u;
    h = (h ^ (h >> 13)) * 1274126177u; h ^= h >> 16;
    return float(h & 0xffffffu) / float(0x1000000);
}
inline float ease(float a, float b, float x) { float t = std::clamp((x - a) / (b - a), 0.f, 1.f); return t * t * (3 - 2 * t); }

struct Mats {
    int panel, panelB, trim, teal, fin, glass, tint, dark, roof, seam, green, pier, grey, greyB, ledge, slab;
    int door, seal, board, ink, numberInk, galv, alu, steel, black, rubber, concrete, epoxy, apron, asphalt, white, yellow, blue, redPaint, drain;
    int ceiling, tile, wall, lining, wood, carpet, linen, leather, brass, screen, screenB, led, ledBlue, ledRed, ledGreen, ledAmber, tube, downlight, exitSign;
    int pipeRed, tray, cabinet, tool, hose, tyre, rim, soft, ultra, hyper, blanket, foam, plant, soil, hazard, orange, sail, timber, redInk, blueInk;
    int team[10], team2[10], mark[3][3];
};

inline Mats materials(Scene& S) {
    Mats m;
    auto M = [&](V c, float r, float metal = 0, int f = PLAIN, float coat = 0, V e = {}) { return S.mat(c, r, metal, f, coat, e); };
    m.panel = M({.545f, .550f, .530f}, .40f, 0, PAINT, .12f); m.panelB = M({.520f, .527f, .508f}, .43f, 0, PAINT, .10f);
    m.trim = M({.68f, .685f, .665f}, .34f, 0, PAINT, .18f);
    m.teal = M({.070f, .365f, .262f}, .10f, 0, PLAIN, 1.f); m.fin = M({.130f, .455f, .345f}, .36f, 0, PAINT, .25f);
    m.glass = M({.56f, .64f, .61f}, .03f, .035f, GLASS); m.tint = M({.24f, .30f, .29f}, .04f, .12f, GLASS);
    m.dark = M({.012f, .013f, .013f}, .72f);
    m.roof = M({.150f, .245f, .168f}, .44f, 0, PAINT, .10f); m.seam = M({.162f, .262f, .182f}, .40f, 0, PAINT, .12f);
    m.green = M({.085f, .165f, .092f}, .48f, 0, PAINT, .06f);
    m.pier = M({.255f, .252f, .240f}, .86f, 0, CONCRETE); m.grey = M({.250f, .254f, .246f}, .52f, 0, PAINT, .05f); m.greyB = M({.235f, .240f, .233f}, .55f, 0, PAINT, .05f);
    m.ledge = M({.17f, .195f, .225f}, .45f, 0, PAINT, .10f); m.slab = M({.33f, .325f, .31f}, .88f, 0, CONCRETE);
    m.door = M({.60f, .61f, .60f}, .38f, 0, PAINT, .15f); m.seal = M({.020f, .020f, .021f}, .80f, 0, RUBBER);
    m.board = M({.010f, .010f, .011f}, .30f, 0, PLAIN, .30f); m.ink = M({.80f, .80f, .78f}, .42f); m.numberInk = M({.015f, .015f, .016f}, .45f);
    m.galv = M({.52f, .535f, .54f}, .47f, 1, STEEL); m.alu = M({.77f, .78f, .79f}, .33f, 1, STEEL); m.steel = M({.115f, .122f, .130f}, .42f, 0, PAINT, .15f);
    m.black = M({.020f, .020f, .022f}, .40f, 0, PAINT, .12f); m.rubber = M({.018f, .018f, .018f}, .85f, 0, RUBBER);
    m.concrete = M({.37f, .365f, .345f}, .90f, 0, CONCRETE); m.epoxy = M({.300f, .325f, .335f}, .22f, 0, PLAIN, .55f);
    m.apron = M({.205f, .262f, .285f}, .58f, 0, CONCRETE, .08f);
    m.asphalt = M({1, 1, 1}, .82f, 0, ASPHALT); S.mats[m.asphalt].tex = S.texture("assets/road.ppm"); S.mats[m.asphalt].color = V(.86f, .87f, .90f);
    m.white = M({.62f, .615f, .59f}, .60f, 0, ROADPAINT); m.yellow = M({.60f, .385f, .04f}, .60f, 0, ROADPAINT); m.blue = M({.014f, .070f, .355f}, .58f, 0, ROADPAINT);
    const V under[3] = {{.150f, .143f, .131f}, {.014f, .070f, .355f}, {.075f, .076f, .079f}}; for (int g = 0; g < 3; g++) for (int k = 0; k < 3; k++) m.mark[g][k] = M(mix(under[g], V(.020f, .020f, .021f), .30f + .24f * k), .60f, 0, g == 2 ? ASPHALT : CONCRETE);   // rubber on apron, blue band, lane
    m.redPaint = M({.42f, .028f, .040f}, .50f, 0, ROADPAINT); m.drain = M({.17f, .175f, .175f}, .55f, 1, STEEL);
    m.ceiling = M({.050f, .052f, .054f}, .80f); m.tile = M({.66f, .66f, .64f}, .75f); m.wall = M({.62f, .615f, .59f}, .55f); m.lining = M({.050f, .053f, .062f}, .62f); m.wood = M({.23f, .125f, .058f}, .45f, 0, PLAIN, .2f);
    m.carpet = M({.055f, .062f, .078f}, .95f, 0, FABRIC); m.linen = M({.72f, .71f, .68f}, .85f, 0, FABRIC); m.leather = M({.045f, .040f, .038f}, .42f, 0, PLAIN, .15f); m.brass = M({.72f, .52f, .24f}, .28f, 1);
    m.screen = M({.010f, .012f, .016f}, .20f, 0, PLAIN, .3f, {.10f, .34f, .62f}); m.screenB = M({.010f, .012f, .016f}, .20f, 0, PLAIN, .3f, {.42f, .47f, .50f});
    m.led = M({.5f, .5f, .5f}, .5f, 0, PLAIN, 0, {5.5f, 5.6f, 5.8f}); m.ledBlue = M({.02f, .02f, .1f}, .4f, 0, PLAIN, 0, {.25f, .55f, 9.f}); m.ledRed = M({.1f, .01f, .01f}, .4f, 0, PLAIN, 0, {7.5f, .16f, .07f});
    m.ledGreen = M({.01f, .1f, .02f}, .4f, 0, PLAIN, 0, {.12f, 4.6f, .6f}); m.ledAmber = M({.1f, .05f, .01f}, .4f, 0, PLAIN, 0, {5.f, 1.7f, .06f});
    m.tube = M({.8f, .8f, .8f}, .4f, 0, PLAIN, 0, {9.f, 9.6f, 10.4f}); m.downlight = M({.8f, .8f, .75f}, .4f, 0, PLAIN, 0, {10.f, 8.6f, 6.6f});
    m.exitSign = M({.02f, .2f, .05f}, .4f, 0, PLAIN, 0, {.05f, 1.2f, .25f});
    m.pipeRed = M({.40f, .022f, .015f}, .40f, 0, PAINT, .2f); m.tray = M({.45f, .46f, .46f}, .50f, 1, STEEL); m.cabinet = M({.035f, .037f, .041f}, .34f, 0, PAINT, .3f); m.tool = M({.55f, .56f, .57f}, .30f, 1, STEEL);
    m.hose = M({.012f, .012f, .013f}, .5f); m.tyre = M({.017f, .017f, .017f}, .78f, 0, RUBBER); m.rim = M({.050f, .052f, .056f}, .36f, .7f, PAINT, .1f);
    m.soft = M({.72f, .47f, .01f}, .55f); m.ultra = M({.23f, .035f, .36f}, .55f); m.hyper = M({.74f, .13f, .29f}, .55f); m.blanket = M({.030f, .031f, .034f}, .85f, 0, FABRIC); m.foam = M({.46f, .02f, .018f}, .6f);
    m.plant = M({.060f, .125f, .030f}, .55f); m.soil = M({.07f, .05f, .035f}, .95f); m.hazard = M({.70f, .43f, .012f}, .42f, 0, PAINT, .15f); m.orange = M({.72f, .16f, .012f}, .45f, 0, PAINT, .1f);
    m.sail = M({.70f, .70f, .67f}, .62f, 0, FABRIC); m.timber = M({.30f, .19f, .105f}, .72f); m.redInk = M({.52f, .012f, .018f}, .42f); m.blueInk = M({.012f, .055f, .30f}, .42f);
    // Plain identifying colours, darkest and accent, for the ten 2018 garages in pit order. No logos.
    const V a[10] = {{.010f, .011f, .012f}, {.470f, .008f, .010f}, {.008f, .014f, .060f}, {.72f, .205f, .345f}, {.70f, .70f, .69f}, {.016f, .016f, .017f}, {.010f, .040f, .270f}, {.115f, .120f, .125f}, {.76f, .195f, .004f}, {.66f, .66f, .65f}};
    const V b[10] = {{.004f, .56f, .47f}, {.72f, .71f, .69f}, {.60f, .33f, .004f}, {.03f, .10f, .33f}, {.010f, .035f, .165f}, {.74f, .54f, .004f}, {.50f, .010f, .018f}, {.52f, .012f, .018f}, {.010f, .045f, .20f}, {.30f, .008f, .022f}};
    for (int i = 0; i < 10; i++) { m.team[i] = M(a[i], .36f, 0, PLAIN, .18f); m.team2[i] = M(b[i], .36f, 0, PLAIN, .18f); }
    return m;
}

struct Fr {
    V o, x, y;
    V at(float u, float v, float z) const { return o + x * u + y * v + V(0, 0, z); }
    V dir(float u, float v, float z) const { return x * u + y * v + V(0, 0, z); }
};

struct Kit {
    Scene& S; const Mats& M; Fr F;
    V P(float u, float v, float z) const { return F.at(u, v, z); }
    V D(float u, float v, float z) const { return F.dir(u, v, z); }

    void tri(V a, V b, V c, V n, int m) const { S.smooth({a, n, {0, 0}}, {b, n, {1, 0}}, {c, n, {1, 1}}, m); }
    void quad(V a, V b, V c, V d, V n, int m) const { float w = len(b - a), h = len(d - a); S.smooth({a, n, {0, 0}}, {b, n, {w, 0}}, {c, n, {w, h}}, m); S.smooth({a, n, {0, 0}}, {c, n, {w, h}}, {d, n, {0, h}}, m); }
    void quadn(V a, V na, V b, V nb, V c, V nc, V d, V nd, int m) const { S.smooth({a, na, {0, 0}}, {b, nb, {1, 0}}, {c, nc, {1, 1}}, m); S.smooth({a, na, {0, 0}}, {c, nc, {1, 1}}, {d, nd, {0, 1}}, m); }

    // Solid with rounded-looking edges: 6 faces, 12 chamfers and 8 corners with shared normals (44 triangles).
    void cube(V c, V x, V y, V z, V h, float r, int m) const {
        r = std::min({r, h.x * .49f, h.y * .49f, h.z * .49f});
        if (r < .0105f) {   // edges up to 10 mm stay square
            S.obox(c, x * h.x, y * h.y, z * h.z, m); return; }
        const V A[3] = {x, y, z}; const float H[3] = {h.x, h.y, h.z};
        auto pt = [&](int ax, int sx, int sy, int sz) { int s[3] = {sx, sy, sz}; V p = c; for (int k = 0; k < 3; k++) p += A[k] * (s[k] * (k == ax ? H[k] : H[k] - r)); return p; };
        for (int k = 0; k < 3; k++) for (int s : {-1, 1}) {
            int i = (k + 1) % 3, j = (k + 2) % 3; auto q = [&](int a, int b) { int t[3]; t[k] = s; t[i] = a; t[j] = b; return pt(k, t[0], t[1], t[2]); };
            V a = q(-1, -1), b = q(1, -1), e = q(1, 1), d = q(-1, 1), n = A[k] * float(s);
            quad(a, b, e, d, n, m);
            // Chamfer towards +i / -i, drawn once per pair of axes (k, i).
            for (int w : {-1, 1}) { int t[3]; auto g = [&](int face, int l) { t[k] = s; t[i] = w; t[j] = l; return pt(face, t[0], t[1], t[2]); }; V nb = A[i] * float(w); quadn(g(k, -1), n, g(k, 1), n, g(i, 1), nb, g(i, -1), nb, m); }
        }
        for (int a : {-1, 1}) for (int b : {-1, 1}) for (int d : {-1, 1}) S.smooth({pt(0, a, b, d), x * float(a), {}}, {pt(1, a, b, d), y * float(b), {}}, {pt(2, a, b, d), z * float(d), {}}, m);
    }
    void box(float u0, float u1, float v0, float v1, float z0, float z1, int m, float r = 0) const {
        cube(P((u0 + u1) * .5f, (v0 + v1) * .5f, (z0 + z1) * .5f), F.x, F.y, Z, {std::fabs(u1 - u0) * .5f, std::fabs(v1 - v0) * .5f, std::fabs(z1 - z0) * .5f}, r, m);
    }
    void rod(V a, V b, float r, int m, int n = 10, bool caps = false) const { S.cyl(a, b, r, m, n, caps); }
    // Square or flat bar between two points; `up` sets the direction of its second side.
    void bar(V a, V b, V up, float w, float h, int m, float r = 0) const { V d = unit(b - a), s = unit(cross(up, d)); if (len(s) < .5f) s = F.x; V t = cross(d, s); cube((a + b) * .5f, d, s, t, {len(b - a) * .5f, w * .5f, h * .5f}, r, m); }

    // Closed frame: a rounded rectangle (half sizes w across, h along `up`) swept round a loop with mitred corners.
    void loop(std::vector<V> p, V up, float w, float h, float r, int m) const {
        std::vector<V> q; for (V a : p) if (q.empty() || len(a - q.back()) > .01f) q.push_back(a); while (q.size() > 1 && len(q.back() - q[0]) < .01f) q.pop_back();
        std::vector<P2> o, on; for (int c = 0; c < 4; c++) for (int k = 0; k <= 3; k++) { float t = PI * .5f * (c + k / 3.f); P2 n{std::cos(t), std::sin(t)}; o.push_back({(c == 0 || c == 3 ? 1 : -1) * (w - r) + n.x * r, (c < 2 ? 1 : -1) * (h - r) + n.y * r}); on.push_back(n); }
        const int N = int(q.size()), K = int(o.size()); std::vector<V> s(N); for (int i = 0; i < N; i++) { V a = unit(q[i] - q[(i + N - 1) % N]), b = unit(q[(i + 1) % N] - q[i]), sa = unit(cross(up, a)), sb = unit(cross(up, b)), h2 = unit(sa + sb); s[i] = h2 * (1 / std::max(.5f, dot(h2, sa))); }
        for (int i = 0; i < N; i++) for (int k = 0; k < K; k++) { int j = (i + 1) % N, l = (k + 1) % K; auto at = [&](int a, int b) { return q[a] + s[a] * o[b].x + up * o[b].y; }; auto nr = [&](int a, int b) { return unit(unit(s[a]) * on[b].x + up * on[b].y); }; quadn(at(i, k), nr(i, k), at(j, k), nr(j, k), at(j, l), nr(j, l), at(i, l), nr(i, l), m); }
    }
    // Standing seam: a bar without the face that lies on the sheet, and without ends.
    void seam(V a, V b, V up, float w, float h, int m) const { V d = unit(b - a), s = unit(cross(up, d)) * (w * .5f), t = unit(up - d * dot(up, d)) * (h * .5f); quad(a - s + t, a + s + t, b + s + t, b - s + t, unit(t), m); quad(a + s - t, a + s + t, b + s + t, b + s - t, unit(s), m); quad(a - s - t, a - s + t, b - s + t, b - s - t, -unit(s), m); }
    // Sweep of an open (v, z) line along u. side = +1 puts the outside on the right of the direction of travel along the line.
    void ext(const std::vector<P2>& p, float u0, float u1, int m, float side, float smoothCos = .72f) const {
        int n = int(p.size()) - 1; std::vector<P2> N(n);
        for (int i = 0; i < n; i++) { P2 d = p[i + 1] - p[i]; float l = std::max(1e-9f, std::hypot(d.x, d.y)); N[i] = P2{d.y, -d.x} * (side / l); }
        auto shared = [&](int i, int j) { P2 a = N[i], b = N[j]; if (a.x * b.x + a.y * b.y < smoothCos) return a; P2 s = a + b; float l = std::hypot(s.x, s.y); return s * (1 / l); };
        for (int i = 0; i < n; i++) {
            P2 a = i ? shared(i, i - 1) : N[i], b = i + 1 < n ? shared(i, i + 1) : N[i]; V na = D(0, a.x, a.y), nb = D(0, b.x, b.y);
            quadn(P(u0, p[i].x, p[i].y), na, P(u1, p[i].x, p[i].y), na, P(u1, p[i + 1].x, p[i + 1].y), nb, P(u0, p[i + 1].x, p[i + 1].y), nb, m);
        }
    }
    // Flat polygon through a mapping, ear clipped. `n` faces out.
    void face(std::vector<P2> p, const std::function<V(P2)>& at, V n, int m) const {
        float A = 0; for (size_t i = 0; i < p.size(); i++) A += crs(p[i], p[(i + 1) % p.size()]);
        if (A < 0) std::reverse(p.begin(), p.end());
        for (int guard = 0; p.size() > 2 && guard < 4000; guard++) {
            size_t c = p.size(), best = c;
            for (size_t i = 0; i < c && best == c; i++) {
                P2 a = p[(i + c - 1) % c], b = p[i], e = p[(i + 1) % c]; if (crs(b - a, e - b) <= 1e-9f) continue;
                bool ok = true; for (size_t k = 0; k < c && ok; k++) { if (k == i || k == (i + 1) % c || k == (i + c - 1) % c) continue; P2 q = p[k]; if (crs(b - a, q - a) > 1e-9f && crs(e - b, q - b) > 1e-9f && crs(a - e, q - e) > 1e-9f) ok = false; }
                if (ok) best = i;
            }
            if (best == c) best = 0;
            tri(at(p[(best + c - 1) % c]), at(p[best]), at(p[(best + 1) % c]), n, m); p.erase(p.begin() + long(best));
        }
    }
    void cap(const std::vector<P2>& p, float u, float dir, int m) const { face(p, [&](P2 q) { return P(u, q.x, q.y); }, F.x * dir, m); }

    // Surface of revolution. prof = (distance along the axis, radius); mats has one entry per profile segment, or one for all.
    void lathe(V c, V ax, const std::vector<P2>& p, int seg, std::initializer_list<int> mats) const {
        V a = unit(cross(ax, std::fabs(ax.z) > .9f ? F.x : Z)), b = cross(ax, a); int n = int(p.size()) - 1; std::vector<P2> N(n);
        for (int i = 0; i < n; i++) { P2 d = p[i + 1] - p[i]; float l = std::max(1e-9f, std::hypot(d.x, d.y)); N[i] = P2{-d.y, d.x} * (1 / l); }
        auto nr = [&](int i, int j) { if (j < 0 || j >= n) return N[i]; P2 s = N[i] + N[j]; if (N[i].x * N[j].x + N[i].y * N[j].y < .55f) return N[i]; return s * (1 / std::hypot(s.x, s.y)); };
        for (int i = 0; i < n; i++) { int m = mats.size() == 1 ? *mats.begin() : *(mats.begin() + i); if (m < 0) continue; P2 n0 = nr(i, i - 1), n1 = nr(i, i + 1);
            for (int j = 0; j < seg; j++) { float t0 = TAU * j / seg, t1 = TAU * (j + 1) / seg; V r0 = a * std::cos(t0) + b * std::sin(t0), r1 = a * std::cos(t1) + b * std::sin(t1);
                quadn(c + ax * p[i].x + r0 * p[i].y, ax * n0.x + r0 * n0.y, c + ax * p[i].x + r1 * p[i].y, ax * n0.x + r1 * n0.y, c + ax * p[i + 1].x + r1 * p[i + 1].y, ax * n1.x + r1 * n1.y, c + ax * p[i + 1].x + r0 * p[i + 1].y, ax * n1.x + r0 * n1.y, m); } }
    }

    static float textWidth(const char* s, float track = .06f) { float w = 0; for (; *s; s++) { if (*s == ' ') { w += .34f; continue; } for (auto& g : PITLANE_TYPE::G) if (g.c == *s) w += g.adv + track; } return w - track; }
    // Letters stand `lift` proud of the plane through c. depth > 0 adds returns back to the plane. Centred on c, c at mid height.
    void text(const char* s, V c, V right, V up, float h, float lift, int m, float maxW = 1e9f, float depth = 0, int side = -1) const {
        V n = cross(right, up); float k = std::min(1.f, maxW / (textWidth(s) * h)), x = -textWidth(s) * .5f * h * k;
        for (; *s; s++) { if (*s == ' ') { x += .34f * h * k; continue; }
            for (auto& g : PITLANE_TYPE::G) if (g.c == *s) { auto at = [&](const float* q, float l) { return c + right * (x + q[0] * h * k) + up * ((q[1] - .5f) * h) + n * l; };
                const float* t = PITLANE_TYPE::T + g.t; for (int i = 0; i < g.nt; i++, t += 6) tri(at(t, lift), at(t + 2, lift), at(t + 4, lift), n, m);
                if (depth > 0) { const float* e = PITLANE_TYPE::E + g.e; for (int i = 0; i < g.ne; i++, e += 4) { V a = at(e, lift), b = at(e + 2, lift), o = unit(cross(b - a, n)); quad(a, b, b - n * depth, a - n * depth, o, side < 0 ? m : side); } }
                x += (g.adv + .06f) * h * k; } }
    }
    // Lamp that lights the scene. The emitter faces along n.
    void lamp(V c, V n, V along, float hu, float hv, V radiance) const { V u = unit(along - n * dot(along, n)), w = cross(n, u); S.rectLight(c, u * hu, w * hv, radiance); }
};

constexpr float DOOR = 3.80f, HEAD = 3.30f;
constexpr const char* TEAMS[10] = {"MERCEDES", "FERRARI", "RED BULL RACING", "FORCE INDIA", "WILLIAMS", "RENAULT", "TORO ROSSO", "HAAS", "MCLAREN", "SAUBER"};

struct Fit : Kit {
    Fit(Scene& s, const Mats& m, Fr f) : Kit{s, m, f} {}
    void obj(V c, V x, V h, float r, int m) const { cube(c, x, cross(Z, x), Z, h, r, m); }
    void chair(V c, float yaw, int seat) const {
        V a = rot(F.x, Z, yaw), b = cross(Z, a);
        cube(c + Z * .455f, a, b, Z, {.215f, .215f, .024f}, 0, seat); cube(c + Z * .74f - b * .205f, a, unit(b - Z * .12f), unit(Z + b * -.12f), {.205f, .014f, .16f}, 0, seat);
        for (int i : {-1, 1}) { for (int j : {-1, 1}) rod(c + a * (.19f * i) + b * (.19f * j), c + a * (.17f * i) + b * (.17f * j) + Z * .44f, .012f, M.alu, 3); rod(c + a * (.17f * i) - b * .19f + Z * .44f, c + a * (.17f * i) - b * .22f + Z * .86f, .012f, M.alu, 3); }
    }
    void table(V c, int id) const {
        lathe(c, Z, {{0, .26f}, {.014f, .255f}, {.03f, .05f}, {.50f, .032f}}, 8, {M.alu}); lathe(c + Z * .70f, Z, {{.0f, .604f}, {.028f, .605f}, {.032f, .59f}, {.032f, 0}}, 16, {M.linen});
        // Cloth drop, settings and a low arrangement.
        lathe(c + Z * .46f, Z, {{0, .625f}, {.24f, .604f}}, 16, {M.linen});
        for (int k = 0; k < 4; k++) { float a = TAU * (k + .5f) / 4 + hash(id, 3); V d(std::cos(a), std::sin(a), 0), q = c + d * .42f + Z * .735f; lathe(q, Z, {{0, .06f}, {.012f, .125f}, {.012f, 0}}, 8, {M.trim}); V g = c + d * .27f + rot(d, Z, 1.2f) * .1f + Z * .733f; rod(g, g + Z * .085f, .005f, M.glass, 3); lathe(g + Z * .085f, Z, {{0, .006f}, {.03f, .032f}, {.085f, .030f}}, 5, {M.glass}); chair(c + d * .92f, a + PI * .5f, id % 3 ? M.linen : M.leather); }
        lathe(c + Z * .73f, Z, {{0, .055f}, {.05f, .07f}, {.10f, .045f}}, 8, {M.brass}); for (int k = 0; k < 3; k++) { float a = TAU * k / 3 + id; S.sphere(c + V(std::cos(a) * .050f, std::sin(a) * .050f, .87f + .03f * hash(id * 7 + k, 8)), {.058f, .058f, .046f}, k % 2 ? M.plant : M.linen, 6, 3); }
    }
    void tyreStack(V c, int n, int band, bool blanket, float yaw = 0) const {
        // Tyres rest on each other, so only the top one shows its side, markings and wheel.
        const float w = .365f, step = .372f; rod(c + Z * .04f, c + Z * (n * step - .05f), .285f, M.tyre, 14);
        for (int i = 0; i < n; i++) { V q = c + Z * (.03f + i * step); bool top = i == n - 1;
            if (blanket) lathe(q, Z, {{.004f, .31f}, {.022f, .352f}, {w - .022f, .352f}, {w - .004f, .31f}}, 20, {M.blanket}); else lathe(q, Z, {{.004f, .285f}, {.05f, .328f}, {.10f, .334f}, {w - .10f, .334f}, {w - .05f, .328f}, {w - .004f, .29f}}, 20, {M.tyre});
            if (!top) continue; lathe(q, Z, {{w - .012f, .315f}, {w, .24f}, {w - .004f, .17f}}, 24, {M.tyre}); lathe(q + Z * (w + .0005f), Z, {{-.006f, .285f}, {-.002f, .262f}}, 24, {band}); lathe(q + Z * (w - .02f), Z, {{.016f, .17f}, {-.02f, .155f}, {-.06f, .06f}, {-.05f, .035f}, {-.05f, 0}}, 18, {M.rim});
            for (int k = 0; k < 7; k++) { V d = rot(F.x, Z, yaw + i * .4f + TAU * k / 7); bar(q + d * .05f + Z * (w - .07f), q + d * .165f + Z * (w - .03f), Z, .026f, .018f, M.rim); } }
    }
    void toolChest(V c, V r, int body, int id) const {
        V b = cross(Z, r); cube(c + Z * .52f, r, b, Z, {.45f, .28f, .42f}, .012f, body); cube(c + Z * .955f, r, b, Z, {.47f, .30f, .016f}, .008f, M.rubber);
        for (int k = 0; k < 6; k++) { float z = .17f + k * .13f; cube(c - b * .284f + Z * z, r, b, Z, {.42f, .006f, .058f}, .004f, body); cube(c - b * .297f + Z * (z + .04f), r, b, Z, {.36f, .010f, .008f}, .003f, M.tool); }
        for (int i : {-1, 1}) for (int j : {-1, 1}) rod(c + r * (.38f * i) + b * (.2f * j - .02f) + Z * .05f, c + r * (.38f * i) + b * (.2f * j + .015f) + Z * .05f, .05f, M.rubber, 8, true);
        if (id % 2) { cube(c + Z * 1.22f + b * .1f, r, unit(b + Z * .15f), Z, {.29f, .018f, .18f}, .008f, M.black); cube(c + Z * 1.22f + b * .078f, r, unit(b + Z * .15f), Z, {.27f, .002f, .16f}, 0, M.screen); rod(c + Z * .97f + b * .13f, c + Z * 1.2f + b * .13f, .018f, M.black, 8); }
        else for (int k = 0; k < 5; k++) rod(c + r * (-.3f + .13f * k) - b * .1f + Z * .985f, c + r * (-.27f + .13f * k) + b * .14f + Z * .985f, .011f, k % 2 ? M.tool : M.redPaint, 6, true);
    }
    void garage(float c, int team, int slot, bool partL, bool partR, bool dim = false) const {
        const int W = dim ? M.lining : M.wall; const float lampK = dim ? .4f : 1.f;   // dim: dark lined walls, lamps low
        const int A = M.team[team], B = M.team2[team], id = team * 3 + slot; const float back = 14.2f, H = 3.05f;
        auto wallRun = [&](float u, float d) { for (int k = 0; k < 5; k++) { float v0 = 4.35f + k * 1.95f; box(u - .035f, u + .035f, v0 + .006f, v0 + 1.944f, .10f, H, W); box(u + d * .036f, u + d * .042f, v0 + .006f, v0 + 1.944f, .10f, .62f, A); box(u + d * .036f, u + d * .040f, v0 + .006f, v0 + 1.944f, 2.05f, 2.22f, B); box(u + d * .035f, u + d * .10f, v0 + .02f, v0 + 1.93f, .94f, 1.02f, M.tray, .006f); for (int q = 0; q < 4; q++) box(u + d * .10f, u + d * .108f, v0 + .22f + q * .45f, v0 + .32f + q * .45f, .95f, 1.01f, M.board); } box(u - .05f, u + .05f, 4.33f, 14.1f, 0, .10f, M.alu, .004f); box(u - .05f, u + .05f, 4.33f, 14.1f, H, H + .05f, M.alu, .006f); };
        if (partL) wallRun(c - 2.96f, 1); if (partR) wallRun(c + 2.96f, -1);
        // Back wall with the team name, doorway to the stores and a run of screens.
        for (int k = 0; k < 4; k++) { float x = c - 3 + k * 1.5f; if (slot == 1 && k == 2) continue; box(x + .006f, x + 1.494f, back, back + .06f, .10f, H, A, .008f); box(x + .006f, x + 1.494f, back - .004f, back, .55f, .66f, B); }
        if (slot == 1) text(TEAMS[team], P(c, back - .012f, 2.72f), F.x, Z, .30f, .004f, B, 5.0f, .012f); else for (int k = 0; k < 3; k++) box(c - 2.6f + k * .06f, c + 2.6f - k * .06f, back - .010f, back, 2.66f + k * .07f, 2.69f + k * .07f, B);
        // Overhead gantry: box truss, light panels, air and data drops.
        for (float du : {-1.55f, 1.55f}) { for (float dz : {0.f, .24f}) for (float dv : {-.12f, .12f}) rod(P(c + du + dv, 4.7f, 3.02f + dz), P(c + du + dv, 13.6f, 3.02f + dz), .019f, M.alu, 8); for (int k = 0; k < 18; k++) { float v = 4.7f + k * .494f; for (float dv : {-.12f, .12f}) rod(P(c + du + dv, v, 3.02f + (k % 2 ? .24f : 0)), P(c + du + dv, v + .494f, 3.02f + (k % 2 ? 0 : .24f)), .0095f, M.alu, 3); rod(P(c + du - .12f, v, 3.26f), P(c + du + .12f, v, 3.26f), .0095f, M.alu, 3); } }
        for (float v : {6.0f, 8.6f, 11.4f}) { for (float du : {-1.05f, 1.05f}) { box(c + du - .10f, c + du + .10f, v - 1.02f, v + 1.02f, 2.965f, 3.03f, M.alu, .010f); if (v != 8.6f) lamp(P(c + du, v, 2.960f), -Z, F.y, .98f, .075f, V(1.0f, 1.03f, 1.08f) * (30.f * lampK)); else quad(P(c + du - .075f, v - .98f, 2.960f), P(c + du + .075f, v - .98f, 2.960f), P(c + du + .075f, v + .98f, 2.960f), P(c + du - .075f, v + .98f, 2.960f), -Z, M.tube); } box(c - 1.3f, c + 1.3f, v + 1.12f, v + 1.17f, 2.98f, 3.06f, M.alu, .006f); }
        if (slot != 1) {
            // Marked bay, stands and a floor mat: the space a car occupies. Lamps, hoses and leads hang over it.
            box(c - 1.12f, c + 1.12f, 5.1f, 10.9f, .008f, .016f, M.rubber, .003f); for (float du : {-1.06f, 1.06f}) box(c + du - .035f, c + du + .035f, 5.15f, 10.85f, .0165f, .018f, B);
            for (float du : {-.7f, .7f}) for (float v : {6.1f, 9.7f}) { V q = P(c + du, v, .016f); lathe(q, Z, {{0, .15f}, {.015f, .15f}, {.03f, .05f}, {.30f, .035f}, {.31f, .09f}, {.33f, .09f}, {.33f, 0}}, 10, {A}); for (int k = 0; k < 3; k++) { V d = rot(F.x, Z, TAU * k / 3); bar(q + d * .14f + Z * .02f, q + d * .04f + Z * .22f, Z, .014f, .02f, A); } }
            for (int k = 0; k < 2; k++) { float du = -1.55f + 3.1f * hash(id, 20 + k), v = 6.4f + 3.1f * k; std::vector<V> p; for (int i = 0; i <= 26; i++) { float a = TAU * i / 5.2f; p.push_back(P(c + (du > 0 ? 1.55f : -1.55f) + .045f * std::cos(a), v + .045f * std::sin(a), 2.95f - i * .042f)); } S.tube(p, .009f, k % 2 ? M.ultra : M.hose, 5); }
            // Tyres waiting in blankets on trolleys, chests, a fuel-free jack and the car's monitor arm.
            const int bands[3] = {M.hyper, M.ultra, M.soft}; for (int k = 0; k < 2; k++) { V q = P(c - 2.45f, 11.4f + k * .82f, .10f); box(c - 2.83f, c - 2.07f, 11.02f + k * .82f, 11.78f + k * .82f, .07f, .11f, M.tool, .008f); tyreStack(q, 4, bands[(k + id) % 3], k != 1, k); }
            toolChest(P(c + 2.52f, 6.4f, 0), F.y, A, id); toolChest(P(c + 2.52f, 7.45f, 0), F.y, A, id + 1); toolChest(P(c - 2.52f, 6.9f, 0), -F.y, A, id + 1); toolChest(P(c - 2.52f, 7.95f, 0), -F.y, A, id);
            for (float du : {-.62f, .62f}) { rod(P(c + du, 11.9f, 2.98f), P(c + du, 11.9f, 2.25f), .02f, M.alu, 8); box(c + du - .34f, c + du + .34f, 11.86f, 11.90f, 1.82f, 2.24f, M.black, .010f); box(c + du - .32f, c + du + .32f, 11.855f, 11.86f, 1.84f, 2.22f, du > 0 ? M.screen : M.screenB); }
            { V q = P(c + 1.75f, 4.85f, 0); bar(q + Z * .07f, q + F.y * 1.15f + Z * .10f, Z, .34f, .05f, A, .01f); for (float du : {-.2f, .2f}) lathe(q + F.x * (du - .03f) + F.y * .25f + Z * .09f, F.x, {{0, 0}, {0, .09f}, {.06f, .09f}, {.06f, 0}}, 16, {M.rubber}); rod(q + F.y * 1.1f + Z * .1f, q + F.y * 1.72f + Z * .98f, .018f, M.alu, 8, true); rod(q + F.y * 1.72f + Z * .98f - F.x * .22f, q + F.y * 1.72f + Z * .98f + F.x * .22f, .017f, M.rubber, 8, true); }
        } else {
            // Engineers' island: long desk, screens either side, stools, headset hooks, tyre rack and extinguishers.
            box(c - 1.0f, c + 1.0f, 6.3f, 10.6f, .92f, .98f, W, .012f); box(c - .9f, c + .9f, 6.45f, 10.45f, .08f, .92f, A, .015f); box(c - .05f, c + .05f, 6.4f, 10.5f, .98f, 2.05f, A, .012f);
            for (int k = 0; k < 5; k++) for (float d : {-1.f, 1.f}) for (int r = 0; r < 2; r++) { float v = 6.85f + k * .80f, z = 1.32f + r * .46f; box(c + d * .06f, c + d * .10f, v - .36f, v + .36f, z - .205f, z + .205f, M.black); box(c + d * .10f, c + d * .103f, v - .34f, v + .34f, z - .185f, z + .185f, hash(id * 31 + k * 4 + r * 2 + int(d), 6) > .45f ? M.screen : M.screenB); if (!r) { cube(P(c + d * .52f, v, .995f), F.x, F.y, Z, {.075f, .21f, .010f}, .005f, M.black); V q = P(c + d * 1.35f, v, 0); lathe(q, Z, {{0, .20f}, {.02f, .20f}, {.035f, .03f}, {.62f, .022f}, {.64f, .17f}, {.69f, .18f}, {.70f, 0}}, 8, {M.tool, M.tool, M.tool, M.tool, M.black, M.black}); } }
            for (float du : {-2.35f, 2.35f}) { for (float z : {.25f, 1.02f, 1.79f}) for (float dv : {-.2f, .2f}) rod(P(c + du - .4f, 12.0f + dv, z), P(c + du + .4f, 12.0f + dv, z), .018f, M.alu, 6); for (float d : {-.42f, .42f}) for (float dv : {-.3f, .3f}) rod(P(c + du + d, 12.0f + dv, 0), P(c + du + d, 12.0f + dv, 2.5f), .02f, M.alu, 6); for (int r = 0; r < 3; r++) for (int k = 0; k < 2; k++) { V q = P(c + du - .37f + k * .39f, 12.0f, .59f + r * .77f); if (k) lathe(q, F.x, {{.012f, .30f}, {.05f, .33f}, {.31f, .33f}, {.348f, .30f}, {.356f, .20f}}, 18, {M.tyre}); else lathe(q, F.x, {{.004f, .20f}, {.012f, .30f}, {.05f, .33f}, {.31f, .33f}, {.348f, .30f}}, 18, {M.tyre}); if (k) lathe(q + F.x * .35f, F.x, {{0, .20f}, {-.05f, .05f}, {-.05f, 0}}, 14, {M.rim}); else lathe(q + F.x * .01f, F.x, {{0, .20f}, {.05f, .05f}, {.05f, 0}}, 14, {M.rim}); } }
            for (float du : {-.32f, .0f}) { V q = P(c + 2.4f + du, 5.2f, 0); lathe(q, Z, {{0, .07f}, {.42f, .07f}, {.50f, .045f}, {.53f, .02f}, {.58f, .02f}, {.58f, 0}}, 14, {M.pipeRed}); }
        }
    }
    void railing(V a, V b, float h, int m, float post = 1.5f, int rails = 3, float pitch = 0) const {
        float L = len(b - a); V d = unit(b - a); int n = std::max(1, int(std::lround(L / post))); for (int i = 0; i <= n; i++) { V q = mix(a, b, float(i) / n); bar(q, q + Z * h, d, .045f, .045f, m, .004f); cube(q + Z * .006f, d, cross(Z, d), Z, {.07f, .055f, .006f}, 0, m); }
        rod(a + Z * h, b + Z * h, .024f, m, 10); for (int k = 1; k <= rails; k++) rod(a + Z * (h * k / (rails + 1.f)), b + Z * (h * k / (rails + 1.f)), .012f, m, 6);
        if (pitch > 0) for (int i = 1, c = int(L / pitch); i < c; i++) rod(a + d * (i * pitch) + Z * .08f, a + d * (i * pitch) + Z * (h - .02f), .0075f, m, 3);
    }
    void chiller(float u, float v, float z, float lu, float lv, int fans) const {
        box(u - lu * .5f, u + lu * .5f, v - lv * .5f, v + lv * .5f, z + .15f, z + 1.75f, M.tray, .02f); for (float du : {-.45f, .45f}) for (float dv : {-.45f, .45f}) box(u + du * lu - .08f, u + du * lu + .08f, v + dv * lv - .08f, v + dv * lv + .08f, z, z + .15f, M.rubber);
        int n = int(lv / .15f); for (int i = 1; i < n; i++) for (float s : {-1.f, 1.f}) box(u + s * (lu * .5f + .012f) - .012f, u + s * (lu * .5f + .012f) + .012f, v - lv * .5f + i * .15f - .03f, v - lv * .5f + i * .15f + .03f, z + .35f, z + 1.6f, M.galv);
        for (int f = 0; f < fans; f++) { V q = P(u, v - lv * .5f + lv * (f + .5f) / fans, z + 1.75f); float r = std::min(lu, lv / fans) * .40f; lathe(q, Z, {{0, r + .03f}, {.16f, r + .02f}, {.17f, r}, {.02f, r}, {.02f, 0}}, 18, {M.tray, M.tray, M.tray, M.dark}); for (int k = 0; k < 5; k++) { V d = rot(F.x, Z, TAU * k / 5 + f); bar(q + Z * .08f + d * .06f, q + Z * .08f + d * (r - .03f), unit(Z + cross(Z, d) * .6f), .20f, .008f, M.steel); } lathe(q + Z * .06f, Z, {{0, .08f}, {.06f, .07f}, {.07f, 0}}, 10, {M.steel}); for (int k = 1; k < 5; k++) lathe(q + Z * .172f, Z, {{0, r * k / 5}, {0, r * k / 5 + .012f}}, 16, {M.galv}); for (int k = 0; k < 4; k++) { V d = rot(F.x, Z, PI * k / 4); rod(q + Z * .175f - d * r, q + Z * .175f + d * r, .005f, M.galv, 4); } }
    }
    void equipment(float c, int t) const {
        const int A = M.team[t], B = M.team2[t];
        // Rounded tube frames over the ends of the car, both legs on the floor, joined at the garage end. They carry air, power, a light bar and the release lights.
        const int tube = t ? M.black : M.tool; for (float o : {-.10f, .10f}) rod(P(c - 2.15f, 3.55f + o, 2.16f), P(c + 2.15f, 3.55f + o, 2.16f), .026f, tube, 10); for (int q = 0; q < 9; q++) rod(P(c - 2.0f + .5f * q, 3.45f, 2.16f), P(c - 1.75f + .5f * q, 3.65f, 2.16f), .010f, tube, 6);
        for (float d : {-2.1f, 2.1f}) { std::vector<V> p{P(c + d, 3.55f, .04f), P(c + d, 3.55f, 1.72f)}; auto arcTo = [&](float v0, float sgn, bool down) { for (int i = 1; i <= 10; i++) { float a = PI * .5f * i / 10; p.push_back(down ? P(c + d, v0 + sgn * .46f * std::sin(a), 2.18f - .46f * (1 - std::cos(a))) : P(c + d, v0 + sgn * .46f * (1 - std::cos(a)), 1.72f + .46f * std::sin(a))); } }; arcTo(3.55f, -1, false); p.push_back(P(c + d, -.14f, 2.18f)); arcTo(-.14f, -1, true); p.push_back(P(c + d, -.60f, .04f)); S.tube(p, .042f, tube, 14);
            for (float v : {3.55f, -.60f}) { box(c + d - .42f, c + d + .42f, v - .06f, v + .06f, .0f, .045f, tube, .012f); for (float e : {-.34f, .34f}) { box(c + d + e - .09f, c + d + e + .09f, v - .13f, v + .13f, .045f, .11f, M.black, .02f); rod(P(c + d + e, v, .05f), P(c + d, v, .62f), .014f, tube, 8); } }
            box(c + d - .10f, c + d + .10f, 3.40f, 3.49f, .62f, 1.12f, A, .012f); box(c + d - .06f, c + d + .06f, .55f, 1.95f, 2.09f, 2.137f, A, .012f); lamp(P(c + d, 1.25f, 2.085f), unit(D(-d * .06f, 0, -1)), F.y, .65f, .045f, V(1, 1.02f, 1.06f) * 14.f);
            for (float vv : {.35f, 2.35f}) { std::vector<V> h; V q = P(c + d, vv, 2.1f); for (int i = 0; i <= 54; i++) { float a = TAU * i / 6; h.push_back(V(q.x, q.y, 2.1f - .98f * i / 54) + F.x * (.055f * std::cos(a)) + F.y * (.055f * std::sin(a))); } S.tube(h, .010f, B, 5); V k = h.back(); std::vector<V> l; for (int i = 0; i <= 12; i++) { float r = i / 12.f; l.push_back(mix(k, P(c + d * 1.24f, 2.85f, .95f), r) - Z * (.40f * std::sin(PI * r))); } S.tube(l, .011f, M.hose, 6); }
            V gs = P(c + d * 1.24f, 2.85f, 0); obj(gs + Z * .02f, F.x, {.24f, .18f, .02f}, .01f, M.black); rod(gs + Z * .03f, gs + Z * .92f, .022f, M.alu, 10); obj(gs + Z * .93f, F.x, {.22f, .05f, .02f}, .008f, M.alu); for (float o : {-.12f, .12f}) { V x = gs + F.x * o + Z * .99f; lathe(x - F.y * .20f, F.y, {{0, 0}, {0, .038f}, {.07f, .040f}, {.09f, .052f}, {.24f, .055f}, {.27f, .046f}, {.33f, .040f}, {.33f, 0}}, 16, {M.tool, M.tool, M.tool, B, B, M.black, M.black}); bar(x + Z * -.03f, x - Z * .17f, F.x, .036f, .05f, M.black, .012f); }
            V lp = P(c + d, -.72f, 1.55f); if (d > 0) { obj(lp, F.x, {.05f, .11f, .19f}, .02f, M.black); for (int k = 0; k < 2; k++) lathe(lp - F.x * .05f + Z * (.085f - .17f * k), -F.x, {{0, .062f}, {.05f, .064f}, {.05f, .056f}, {.012f, .054f}, {.012f, 0}}, 18, {M.black, M.black, M.black, k ? M.board : M.ledRed}); } }
        // Nose and tail jacks, spare tyres on trolleys, extinguishers and a barrier line.
        for (float d : {-1.f, 1.f}) { V q = P(c + d * 4.0f, 1.4f, 0), x = F.x * -d; bar(q + Z * .06f, q + x * .95f + Z * .085f, Z, .30f, .04f, A, .01f); for (float o : {-.18f, .18f}) lathe(q + F.y * (o - .02f) + Z * .075f, F.y, {{0, 0}, {0, .075f}, {.045f, .075f}, {.045f, 0}}, 16, {M.rubber}); bar(q + Z * .08f, q - x * .42f + Z * 1.0f, F.y, .035f, .035f, M.alu, .008f); rod(q - x * .42f + Z * 1.0f - F.y * .24f, q - x * .42f + Z * 1.0f + F.y * .24f, .018f, M.rubber, 10, true); obj(q + x * .88f + Z * .13f, F.x, {.06f, .13f, .025f}, .01f, B); }
        const int band[3] = {M.hyper, M.ultra, M.soft}; for (int k = 0; k < 4; k++) { V q = P(c - 8.25f + (k % 2) * .76f + (k / 2) * 12.3f, 3.5f, 0); box(dot(q - F.o, F.x) - .37f, dot(q - F.o, F.x) + .37f, 3.13f, 3.87f, .07f, .11f, M.tool, .008f); tyreStack(q + Z * .08f, 4, band[(k / 2 + t) % 3], true, k); }
        for (int k = 0; k < 3; k++) { V q = P(c + 5.9f + k * .24f, 3.4f, 0); lathe(q, Z, {{0, .07f}, {.44f, .072f}, {.52f, .045f}, {.55f, .02f}, {.60f, .022f}, {.60f, 0}}, 16, {M.pipeRed}); rod(q + Z * .56f, q + Z * .30f - F.y * .10f, .010f, M.hose, 6); }
    }
};

} // namespace BHPIT
