// Traffic cars for the opening laps of the 2018 Bahrain Grand Prix. Car-local metres, same axes as body().
//
// AUTHORED RECONSTRUCTION, NOT MEASURED. The five live car modules supply the hero-density base (no LOD).
// This file reshapes the bodywork, adds the parts that differ, and re-paints everything by exact clipping
// of the paint edges into the mesh. Traffic cars use no image maps.
//
// Evidence used
//  * The race footage: colours, number positions, rear-wing lettering and camera-pod colours of 10, 14, 20, 27 and 31, both flanks'
//    layout of 27, the rear face of 14's wing, 31's flank. Marks too small to read are filled with a known 2018 partner of the team.
//  * Published accounts of the race-weekend parts: slender T-wing on 14's car; 31 on the older front wing.
//  * All bodywork other than number 77's shares one authored envelope, with a few proportions varied per team in Form.
// Deliberately absent: driver names and flags, any real driver's helmet design, alcohol partners.
// Logo outlines and typeset substitutes: see rival_marks.h and bh_rival_marks.h.
#include "stage.h"
#include "driver_head.h"
#include "wheel_mount.h"
#include "aero_parts.h"
#include "cockpit_parts.h"
#include "rival_cars.h"
#include "bh_rival_marks.h"
#include "bh_tyre.h"
#if __has_include("bh_field.h")
#include "bh_field.h"
#endif
#include "bh_body.h"
#include <cstdio>
#include <functional>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <tuple>

namespace rivalcar {
using std::vector;
static float sat(float x) { return std::clamp(x, 0.f, 1.f); }
static float ss(float a, float b, float x) { float t = sat((x - a) / (b - a)); return t * t * (3 - 2 * t); }
static float lerp(float a, float b, float t) { return a + (b - a) * t; }
static float bump(float a, float b, float c, float d, float x) { return ss(a, b, x) * (1 - ss(c, d, x)); }

// Cubic Hermite through (x, y) stations, ascending or descending; clamps outside.
struct Line {
    vector<float> x, y, m;
    Line(std::initializer_list<std::pair<float, float>> k) {
        vector<std::pair<float, float>> s(k); std::sort(s.begin(), s.end());
        for (auto& p : s) { x.push_back(p.first); y.push_back(p.second); }
        const int n = int(x.size()); m.assign(size_t(n), 0.f);
        auto sec = [&](int i) { return (y[i + 1] - y[i]) / (x[i + 1] - x[i]); };
        for (int i = 0; i < n; i++) {
            if (i == 0) m[i] = sec(0); else if (i == n - 1) m[i] = sec(n - 2);
            else { float a = sec(i - 1), b = sec(i); m[i] = a * b <= 0 ? 0 : 2 * a * b / (a + b); }
        }
    }
    float operator()(float q) const {
        const int n = int(x.size()); if (q <= x[0]) return y[0]; if (q >= x[n - 1]) return y[n - 1];
        int i = int(std::upper_bound(x.begin(), x.end(), q) - x.begin()) - 1; float h = x[i + 1] - x[i], t = (q - x[i]) / h, u = t * t, w = u * t;
        return (2 * w - 3 * u + 1) * y[i] + (w - 2 * u + t) * h * m[i] + (3 * u - 2 * w) * y[i + 1] + (w - u) * h * m[i + 1];
    }
    // Approximate metric distance above the line.
    float over(float q, float z) const { float d = ((*this)(q + .004f) - (*this)(q - .004f)) / .008f; return (z - (*this)(q)) / std::sqrt(1 + d * d); }
};

// ---------------------------------------------------------------- marks: exact distance to flattened outlines
struct Mark {
    struct Seg { float ax, ay, bx, by; };
    static constexpr float PAD = .16f, CELL = 1 / 40.f, REACH = .11f;
    vector<Seg> s; float w = 0, x0, y0; int nx, ny; vector<int> first, list; vector<float> mid; vector<vector<int>> row;
    static float away(const Seg& q, float x, float y) { float dx = q.bx - q.ax, dy = q.by - q.ay, t = sat(((x - q.ax) * dx + (y - q.ay) * dy) / std::max(dx * dx + dy * dy, 1e-14f)); return std::hypot(x - q.ax - dx * t, y - q.ay - dy * t); }
    explicit Mark(const std::string& id) {
        const rivalmarks::Entry* e = nullptr; for (auto& t : rivalmarks::TABLE) if (id == t.id) e = &t;
        const int* pool = rivalmarks::DATA; if (!e) for (auto& t : bhmarks::TABLE) if (id == t.id) e = &t, pool = bhmarks::DATA;
#if __has_include("bh_field.h")
        if (!e) for (auto& t : bhfield::TABLE) if (id == t.id) e = &t, pool = bhfield::DATA;
#endif
        if (!e) throw std::logic_error("rival: no outline named " + id);
        w = e->width; const int* d = pool + e->first; const float K = 1 / rivalmarks::SCALE;
        for (int i = 0, st = 0; i < e->count; i += 2) if (d[i] == (1 << 20)) { const int n = (i - st) / 2; for (int k = 0; k < n; k++) { const int a = st + 2 * k, b = st + 2 * ((k + 1) % n); s.push_back({d[a] * K, d[a + 1] * K, d[b] * K, d[b + 1] * K}); } st = i + 2; }
        x0 = -w / 2 - PAD; y0 = -.5f - PAD; nx = int((w + 2 * PAD) / CELL) + 1; ny = int((1 + 2 * PAD) / CELL) + 1;
        row.resize(size_t(ny)); mid.assign(size_t(nx) * ny, REACH); vector<vector<int>> cell(mid.size());
        auto cells = [&](const Seg& q, const std::function<void(size_t, float)>& f) {
            const int i0 = std::max(0, int((std::min(q.ax, q.bx) - REACH - x0) / CELL)), i1 = std::min(nx - 1, int((std::max(q.ax, q.bx) + REACH - x0) / CELL)), j0 = std::max(0, int((std::min(q.ay, q.by) - REACH - y0) / CELL)), j1 = std::min(ny - 1, int((std::max(q.ay, q.by) + REACH - y0) / CELL));
            for (int j = j0; j <= j1; j++) for (int i = i0; i <= i1; i++) f(size_t(j) * nx + i, away(q, x0 + (i + .5f) * CELL, y0 + (j + .5f) * CELL)); };
        for (auto& q : s) { cells(q, [&](size_t c, float d2) { mid[c] = std::min(mid[c], d2); });
            for (int j = std::max(0, int((std::min(q.ay, q.by) - y0) / CELL)); j <= std::min(ny - 1, int((std::max(q.ay, q.by) - y0) / CELL)); j++) row[size_t(j)].push_back(int(&q - &s[0])); }
        for (size_t k = 0; k < s.size(); k++) cells(s[k], [&](size_t c, float d2) { if (d2 <= mid[c] + 1.4143f * CELL && d2 < REACH) cell[c].push_back(int(k)); });
        for (size_t c = 0; c < cell.size(); c++) { first.push_back(int(list.size())); list.insert(list.end(), cell[c].begin(), cell[c].end()); mid[c] = (REACH - .7072f * CELL) * (inside(x0 + (c % nx + .5f) * CELL, y0 + (c / nx + .5f) * CELL) ? -1.f : 1.f); }
        first.push_back(int(list.size()));
    }
    bool inside(float x, float y) const { const int j = int((y - y0) / CELL); if (j < 0 || j >= ny) return false; bool in = false; for (int k : row[size_t(j)]) { const Seg& q = s[size_t(k)]; if ((q.ay > y) != (q.by > y) && x < q.ax + (q.bx - q.ax) * (y - q.ay) / (q.by - q.ay)) in = !in; } return in; }
    // Signed distance in mark heights, never longer than the true one. Negative inside.
    float operator()(float x, float y) const {
        const float out = std::max(std::abs(x) - w / 2, std::abs(y) - .5f); if (out > PAD * .9f) return out;
        const int i = std::clamp(int((x - x0) / CELL), 0, nx - 1), j = std::clamp(int((y - y0) / CELL), 0, ny - 1); const size_t c = size_t(j) * nx + i; const int a = first[c], b = first[c + 1];
        if (a == b) return mid[c];
        float d = REACH; for (int k = a; k < b; k++) d = std::min(d, away(s[size_t(list[size_t(k)])], x, y));
        return inside(x, y) ? -d : d;
    }
};
static const Mark& mark(const char* id) { static std::unordered_map<std::string, std::unique_ptr<Mark>> all; auto& p = all[id]; if (!p) p = std::make_unique<Mark>(id); return *p; }

// ---------------------------------------------------------------- paint: clip the mesh along signed fields
struct Pt { Vert v; V b; };                              // b = barycentric position in the source triangle
struct Layer { int mat; float res; std::function<float(V)> f; std::function<bool(V, V)> gate; };   // f < 0 is covered
struct Piece { int src; V a, b, c; int mat; };
using Sink = std::function<void(const Pt&, const Pt&, const Pt&, int)>;
static Pt mid(const Pt& a, const Pt& b, float t) {
    return {{mix(a.v.p, b.v.p, t), unit(mix(a.v.n, b.v.n, t)), {lerp(a.v.uv.u, b.v.uv.u, t), lerp(a.v.uv.v, b.v.uv.v, t)}}, mix(a.b, b.b, t)};
}
static void paint(const Pt& a, const Pt& b, const Pt& c, const vector<Layer>& L, size_t i, int base, const Sink& out, int depth = 0) {
    V ctr = (a.v.p + b.v.p + c.v.p) / 3; float r = std::max({len(a.v.p - ctr), len(b.v.p - ctr), len(c.v.p - ctr)});
    for (; i < L.size(); i++) {
        const Layer& q = L[i]; if (q.gate && !q.gate(ctr, unit(a.v.n + b.v.n + c.v.n))) continue;
        float f = q.f(ctr); if (f > 1.35f * r) continue;
        if (f < -1.35f * r) { out(a, b, c, q.mat); return; }
        if (r > q.res && depth < 14) {                   // bisect the longest edge until the edge is resolved
            float ab = len(a.v.p - b.v.p), bc = len(b.v.p - c.v.p), ca = len(c.v.p - a.v.p);
            if (ab >= bc && ab >= ca) { Pt m = mid(a, b, .5f); paint(a, m, c, L, i, base, out, depth + 1); paint(m, b, c, L, i, base, out, depth + 1); }
            else if (bc >= ca) { Pt m = mid(b, c, .5f); paint(a, b, m, L, i, base, out, depth + 1); paint(a, m, c, L, i, base, out, depth + 1); }
            else { Pt m = mid(c, a, .5f); paint(a, b, m, L, i, base, out, depth + 1); paint(m, b, c, L, i, base, out, depth + 1); }
            return;
        }
        const Pt* p[3] = {&a, &b, &c}; float d[3]; int in = 0; for (int k = 0; k < 3; k++) { d[k] = q.f(p[k]->v.p); in += d[k] < 0; }
        if (!in) continue;
        if (in == 3) { out(a, b, c, q.mat); return; }
        vector<Pt> A, B;
        for (int k = 0; k < 3; k++) { int n = (k + 1) % 3; (d[k] < 0 ? A : B).push_back(*p[k]); if ((d[k] < 0) != (d[n] < 0)) { Pt m = mid(*p[k], *p[n], d[k] / (d[k] - d[n])); A.push_back(m); B.push_back(m); } }
        for (size_t k = 1; k + 1 < A.size(); k++) out(A[0], A[k], A[k + 1], q.mat);
        for (size_t k = 1; k + 1 < B.size(); k++) paint(B[0], B[k], B[k + 1], L, i + 1, base, out, depth + 1);
        return;
    }
    out(a, b, c, base);
}

// ---------------------------------------------------------------- livery
// Chassis profile and airbox position are read from the live body mesh, so the paint follows it when the cabin moves.
struct Profile {
    static constexpr int N = 180; float v[N] = {};
    static float slot(float x) { return std::clamp((1.08f - x) / .02f, 0.f, N - 1.001f); }
    float operator()(float x) const { float q = slot(x); int i = int(q); return lerp(v[i], v[i + 1], q - i); }
};
static Profile chTop, chLow, chHalf;
static float ahead = 0;                                    // how far the airbox sits in front of its first layout
static float warp(float x) { return x > -3.6f ? -3.6f + (x + 3.6f) * 1.14f / (1.14f + .95f * ahead) : x; }
static void survey(const vector<Tri>& t, const std::function<int(const Tri&)>& part) {     // part: 1 monocoque, 2 cover or airbox
    const int N = Profile::N; float top[N], low[N], half[N]; std::fill(top, top + N, -9.f); std::fill(low, low + N, 9.f); std::fill(half, half + N, 0.f); float lip = -9;
    for (auto& q : t) { const int k = part(q); if (!k) continue; for (V p : {q.a.p, q.b.p, q.c.p}) {
        if (k == 2) { if (p.z > .97f) lip = std::max(lip, p.x); continue; }
        int i = int(Profile::slot(p.x) + .5f); top[i] = std::max(top[i], p.z); low[i] = std::min(low[i], p.z); half[i] = std::max(half[i], std::abs(p.y)); } }
    auto fill = [&](const float* a, Profile& o) { float f[N]; int last = -1; for (int i = 0; i < N; i++) if (top[i] > -8) { for (int k = last + 1; k < i; k++) f[k] = last < 0 ? a[i] : lerp(a[last], a[i], float(k - last) / float(i - last)); f[i] = a[i]; last = i; }
        if (last < 0) throw std::runtime_error("rival: no monocoque surface found");
        for (int k = last + 1; k < N; k++) f[k] = a[last];
        for (int i = 0; i < N; i++) { float s = 0; int n = 0; for (int k = std::max(0, i - 3); k <= std::min(N - 1, i + 3); k++) { s += f[k]; n++; } o.v[i] = s / float(n); } };
    fill(top, chTop); fill(low, chLow); fill(half, chHalf); ahead = std::clamp(lip + 2.15f, 0.f, .5f);
}
using Field = std::function<float(V)>; using Gate = std::function<bool(V, V)>; using Plane = std::function<UV(V)>;
// A mark of cap height h metres laid in a plane: at(p) returns (reading direction, up) in metres from the mark's centre.
static void lay(vector<Layer>& L, const std::string& id, int mat, float h, const Plane& at, const Gate& gate, float outline = 0, float stretch = 1, float res = 0) {
    const Mark* k = &mark(id.c_str()); const float unitLen = h * std::min(1.f, stretch);
    L.push_back({mat, res > 0 ? res : std::max(.0007f, h * .014f), [=](V p) { const UV q = at(p); return (*k)(q.u / (h * stretch), q.v / h) * unitLen - outline; }, gate});
}
static constexpr float TORSO_X = .070f;                       // torso::FWD in pilot.cpp
static float reading(V p, float x0) { return p.y > 0 ? x0 - p.x : p.x - x0; }   // text runs left to right for a viewer on either flank
static Plane flank(float x, float z) { return [=](V p) { return UV{reading(p, x), p.z - z}; }; }
// Height on the sidepod measured along its skin: plain z up to the widest point, then the chord from there over the rounded shoulder, so
// lettering that reaches the shoulder keeps its shape instead of smearing across the nearly flat top. Section measured from body().
static float girth(V p) {
    static const Line wide{{-1.70f, .652f}, {-1.80f, .727f}, {-2.00f, .754f}, {-2.20f, .757f}, {-2.40f, .742f}, {-2.60f, .702f}, {-2.80f, .639f}, {-3.00f, .555f}, {-3.20f, .454f}, {-3.40f, .351f}};
    static const Line at{{-1.70f, .420f}, {-1.80f, .481f}, {-2.00f, .470f}, {-2.20f, .452f}, {-2.40f, .432f}, {-2.60f, .410f}, {-2.80f, .387f}, {-3.00f, .362f}, {-3.20f, .343f}, {-3.40f, .325f}};
    const float z = at(p.x); return p.z <= z ? p.z : z + std::hypot(p.z - z, std::max(0.f, wide(p.x) - std::abs(p.y)));
}
static Plane shift(const Plane& q, float du, float dv = 0) { return [=](V p) { const UV w = q(p); return UV{w.u - du, w.v - dv}; }; }   // du to the reader's right
static Plane podside(float x, float z, float climb = 0) { return [=](V p) { return UV{reading(p, x), girth(p) - z + climb * (p.x - x)}; }; }   // climb: rise towards the tail per metre

// A line of lettering turned by t radians, falling towards the tail on both flanks.
static Plane tilted(float x, float z, float t) { return [=](V p) { const float a = p.y > 0 ? t : -t, u = reading(p, x), v = p.z - z; return UV{u * std::cos(a) - v * std::sin(a), u * std::sin(a) + v * std::cos(a)}; }; }

// Centre path of the halo hoop seen from above, from the line cockpit() publishes. s runs left to right for a viewer behind the car.
struct Rail {
    static constexpr int N = 193; static constexpr float SPAN = 2.2f; float cx = 0, r[N] = {}, s[N] = {};
    static float slot(float a) { return std::clamp((a + SPAN) / (2 * SPAN) * (N - 1), 0.f, N - 1.001f); }
    void fit(const std::vector<cockpit_parts::HaloPoint>& line) {
        float front = -9; for (auto& p : line) front = std::max(front, p.centre.x);
        cx = .29f * front + .71f * cockpit_parts::LEG_X; vector<std::pair<float, float>> q;                // angle about the middle of the cockpit opening, radius
        for (auto& p : line) if (p.centre.x > cockpit_parts::LEG_X - .06f) q.push_back({std::atan2(p.centre.y, p.centre.x - cx), std::hypot(p.centre.x - cx, p.centre.y)});
        std::sort(q.begin(), q.end()); if (q.size() < 20) throw std::runtime_error("rival: cockpit_parts::haloLine() is too short");
        size_t k = 0; for (int i = 0; i < N; i++) { const float a = -SPAN + 2 * SPAN * float(i) / (N - 1); while (k + 2 < q.size() && q[k + 1].first < a) k++; r[i] = lerp(q[k].second, q[k + 1].second, sat((a - q[k].first) / std::max(1e-6f, q[k + 1].first - q[k].first))); }
        const float da = 2 * SPAN / (N - 1); s[N / 2] = 0;
        for (int i = N / 2 + 1; i < N; i++) s[i] = s[i - 1] - std::hypot(da * .5f * (r[i] + r[i - 1]), r[i] - r[i - 1]);
        for (int i = N / 2 - 1; i >= 0; i--) s[i] = s[i + 1] + std::hypot(da * .5f * (r[i] + r[i + 1]), r[i] - r[i + 1]);
    }
    UV operator()(V p) const { const float q = slot(std::atan2(p.y, p.x - cx)); const int i = int(q); return {lerp(s[i], s[i + 1], q - i), std::hypot(p.x - cx, p.y) - lerp(r[i], r[i + 1], q - i)}; }
};
static Rail rail;
// Metres below a line drawn at height `level` above the hoop's centre path, measured along the section's own up axis; negative above
// the line. The section is interpolated between the published stations, so an edge cut along it is smooth whatever the mesh does.
static float belowHoopLine(V p, float level) {
    const auto& line = cockpit_parts::haloLine(); size_t k = 0; float best = 1e9f;
    for (size_t i = 0; i < line.size(); i++) { const V d = p - line[i].centre; const float q = dot(d, d); if (q < best) { best = q; k = i; } }
    const auto along = [&](size_t i) { return dot(p - line[i].centre, unit(cross(line[i].out, line[i].up))); };
    const auto below = [&](size_t i) { return level - dot(p - line[i].centre, line[i].up); };
    const float s = along(k);
    for (int step : {-1, 1}) {
        if ((step < 0 && k == 0) || (step > 0 && k + 1 >= line.size())) continue;
        const size_t j = step < 0 ? k - 1 : k + 1; const float t = along(j);
        if ((s < 0) != (t < 0)) return lerp(below(k), below(j), std::abs(s) / std::max(1e-9f, std::abs(s) + std::abs(t)));
    }
    return below(k);
}

// ---------------------------------------------------------------- one team's paint
// Every mesh this file builds starts with the palette, so the indices below are valid in all of them.
// Proportions that differ between teams. Authored by eye from the footage; none is measured.
struct Form { float nose = .16f, intake = .085f, under = .150f, waist = .085f, slim = .055f; bool eyelets = false; int tees = 0; float teeZ = .806f; float mid = .150f, tip = 0; };       // mid, tip: half widths of the nose; tip 0 follows nose
static Form form;                                              // the car being built; set by build() before shape() is used
// The 2018 noses are broad and almost parallel from the bulkhead to the tip: .28 to .33 m across, scaled off the front track in the head-on
// footage. The donor's is .20 m. tubHalf keeps the donor's half width; chHalf is replaced by the broadened one, which the paint then follows.
static Profile tubHalf;
static float broad(float x) {
    const float b = tubHalf(std::min(x, .93f)), tip = form.eyelets ? .104f : form.tip > 0 ? form.tip : .112f * (1 + form.nose);
    const float t = lerp(form.mid, tip, form.eyelets ? ss(.42f, .68f, x) : ss(.30f, .88f, x)), d = t - b;
    return b + .5f * (d + std::sqrt(d * d + 1.6e-4f)) - .0063f * ss(-.10f, -.45f, x);                                  // smooth maximum: the chassis keeps its own width where it is already broader
}
static void broaden() { tubHalf = chHalf; for (int i = 0; i < Profile::N; i++) { const float x = 1.08f - .02f * i; chHalf.v[i] = tubHalf.v[i] * broad(x) / tubHalf(std::min(x, .93f)); } }
struct Look {
    Scene pal; std::string team; Form form;
    int carbon, satin, dark, metal, rim;                                                         // structure
    int body = 0, fin = 0, finEdge = 0, duct = 0;                                                 // bodywork
    int mainTop = 0, flap = 0, plateOut = 0, footplate = 0, frontTop = 0, pylon = 0, vane = -1;    // wings, sidepod vanes (carbon unless set)
    int hoop = 0, post = 0, leg = 0, tray = 0, accent = 0, mirror = 0, tcam = -1;                 // cabin
    int helmet = 0, helmetTrim = 0, suit = 0, suitTrim = 0, cuff = 0, seam = 0; V gloveCloth, gloveInk;   // driver kit
    vector<Layer> chassis, cover, rear, front, frontPlate, halo, mirrorArt, helmetArt, suitArt, vaneArt, gloveArt;
    std::string gloveMark;
    int gloss(V c, float rough = .27f, float metal_ = 0) { return pal.mat(c, rough, metal_, PAINT, 1); }
    int cloth(V c) { return pal.mat(c, .82f, 0, FABRIC, 0, {}, -2); }
};
static Look bare() {
    Look k; Scene& s = k.pal;
    k.carbon = s.mat({.0125f, .0130f, .0142f}, .26f, 0, CARBON, .80f);
    k.satin = s.mat({.0150f, .0154f, .0162f}, .42f, 0, CARBON, .22f);
    k.dark = s.mat({.0035f, .0035f, .004f}, .85f, 0, CARBON);
    k.metal = s.mat({.46f, .44f, .41f}, .30f, 1, STEEL);
    k.rim = s.mat({.022f, .022f, .024f}, .34f, .55f, PLAIN, .25f, {}, -2);
    k.seam = s.mat({.030f, .020f, .026f}, .60f, 0, PLAIN);
    return k;
}
static const Gate TOP = [](V, V n) { return n.z > .45f; }, SIDE = [](V, V n) { return std::abs(n.y) > .35f; };
// Distance along the rear flap chord from its middle, measured on the closed flap.
// Where the live wings are, measured from aero()'s own mesh in measureWings(), so a reshaped wing moves the paint with it.
// Layers are laid out on a flap .15454 m deep and stretched to the real one.
struct Edges { static constexpr int N = 96; float a = 0, b = 1, hi[N], lo[N];
    void open(float a_, float b_) { a = a_; b = b_; std::fill(hi, hi + N, -99.f); std::fill(lo, lo + N, 99.f); }
    void add(float t, float x) { const int i = int((t - a) / (b - a) * N); if (i < 0 || i >= N) return; hi[i] = std::max(hi[i], x); lo[i] = std::min(lo[i], x); }
    void close(const char* what) { int first = -1, last = -1; for (int i = 0; i < N; i++) if (hi[i] > -90) { if (first < 0) first = i; else if (last >= 0) for (int k = last + 1; k < i; k++) { const float q = float(k - last) / (i - last); hi[k] = lerp(hi[last], hi[i], q); lo[k] = lerp(lo[last], lo[i], q); } last = i; }
        if (first < 0) throw std::runtime_error(std::string("rival: aero() has no ") + what);
        for (int i = 0; i < N; i++) if (i < first || i > last) { const int k = i < first ? first : last; hi[i] = hi[k]; lo[i] = lo[k]; } }
    float at(const float* v, float t) const { const float q = std::clamp((t - a) / (b - a) * N - .5f, 0.f, N - 1.001f); const int i = int(q); return lerp(v[i], v[i + 1], q - i); }
};
static struct WingFrame { V le, along{-.76f, 0, .65f}, out{.65f, 0, .76f}; float chord = 1; Edges plate, front; } wings;      // plate: front and rear edge by height; front: leading and trailing edge by span
static bool onFlap(V p) { const float c = dot(p - wings.le, wings.along) / wings.chord, h = dot(p - wings.le, wings.out); return c > -.12f && c < 1.12f && std::abs(h - 0) < .045f && std::abs(p.y) < .468f; }
static float flapChord(V p) { return (dot(p - wings.le, wings.along) / wings.chord - .5f) * .15454f; }
static float plateMid(float z) { return .5f * (wings.plate.at(wings.plate.hi, z) + wings.plate.at(wings.plate.lo, z)); }
static float foilChord(V p) { const float y = std::abs(p.y), X = wings.front.at(wings.front.hi, y), T = wings.front.at(wings.front.lo, y); return (X - p.x) / std::max(.05f, X - T); }      // front wing: 0 at the leading edge, 1 at the last flap
static const Gate FLAP_FRONT = [](V p, V n) { return dot(n, wings.out) > .3f && onFlap(p); };
static const Gate FLAP_BACK = [](V p, V n) { return dot(n, wings.out) < -.3f && onFlap(p); };
static const Gate PLATE = [](V p, V n) { return std::abs(p.y) > .40f && n.y * p.y > .2f * std::abs(p.y); };
static Plane sideMark(float z) { return [=](V p) { return UV{reading(p, plateMid(z) + .020f), p.z - z}; }; }      // centred on the rear endplate
static const Gate FOOTPLATE = [](V p, V n) { return std::abs(p.y) > .80f && n.y * p.y > .4f * std::abs(p.y); };

// Shared placements. NOSE reads upright from ahead of the car; the crown runs from the tip at x 1.04 back to the screen.
static Plane nose(float x) { return [=](V p) { return UV{p.y, -(p.x - x)}; }; }
static const Gate BLADE = [](V p, V n) { return std::abs(n.y) > .06f && std::abs(p.y) > .0008f; }, POD = [](V p, V n) { return std::abs(p.y) > .35f && std::abs(n.y) > .3f; }, SPINE = [](V p, V n) { return std::abs(n.y) > .25f && std::abs(p.y) < .34f; }, HOOP = [](V, V n) { return n.z > .30f; };
static void band(vector<Layer>& L, int mat, float x0, float x1, float z, float h, const Gate& gate) { L.push_back({mat, .002f, [=](V p) { return std::max({x0 - p.x, p.x - x1, std::abs(p.z - z) - .5f * h}); }, gate}); }

// Pink, white and blue. Numbers 11 and 31 share everything but the number and the camera colour.
// girth() for this team's slimmer pod. The table there is the donor's section, about 20 mm wider than this one, which put a jump into the lettering at the widest
// line. Here the widest point is moved by the same shape() as the skin, and what is left of the difference grows from zero over the first 30 mm above it.
static V shape(V p);
static float slimGirth(V p) {
    static const Line wide{{-1.70f, .652f}, {-1.80f, .727f}, {-2.00f, .754f}, {-2.20f, .757f}, {-2.40f, .742f}, {-2.60f, .702f}, {-2.80f, .639f}, {-3.00f, .555f}, {-3.20f, .454f}, {-3.40f, .351f}};
    static const Line at{{-1.70f, .420f}, {-1.80f, .481f}, {-2.00f, .470f}, {-2.20f, .452f}, {-2.40f, .432f}, {-2.60f, .410f}, {-2.80f, .387f}, {-3.00f, .362f}, {-3.20f, .343f}, {-3.40f, .325f}};
    const V w = shape(V{p.x, wide(p.x), at(p.x)}); const float up = p.z - w.z; return up <= 0 ? p.z : w.z + std::hypot(up, std::max(0.f, w.y - std::abs(p.y)) * std::min(1.f, up / .030f));
}
static Look forceIndia(int car) {
    Look k = bare(); k.team = "fi"; k.form.eyelets = true; k.form.mid = .160f; Scene& s = k.pal;
    const int pink = k.gloss(rgb(0xE88FC8)), white = k.gloss(rgb(0xECECEE)), magenta = k.gloss(rgb(0xBE1468)), blue = k.gloss(rgb(0x26409F), .30f), black = s.mat({.012f, .012f, .014f}, .32f, 0, PAINT, .8f);
    k.body = k.fin = k.plateOut = k.frontTop = k.hoop = k.post = k.leg = pink; k.finEdge = k.duct = k.mainTop = k.flap = k.footplate = k.pylon = k.tray = k.mirror = white; k.accent = magenta;
    if (car == 31) k.tcam = s.mat(rgb(0xF2D400), .30f, 0, PAINT, .8f);
    // ---- chassis
    static const Line edge{{1.04f, .84f}, {.5f, .84f}, {0, .85f}, {-.6f, .87f}, {-1.3f, .92f}, {-2.36f, .95f}};          // painted crease, fraction of depth
    static const Line sill{{.35f, .02f}, {.1f, .20f}, {-.3f, .34f}, {-.8f, .40f}, {-1.3f, .50f}, {-1.8f, .52f}, {-2.36f, .50f}};
    auto level = [](V p, const Line& q) { return p.z - lerp(chLow(p.x), chTop(p.x), q(p.x)); };
    auto& C = k.chassis;
    // From the footage: white tip with the energy-drink name running back along it, the dark number at its rear, a pink panel with
    // white borders behind that, and the water mark in blue on white just ahead of the screen.
    // Positions read against the front axle: name .60 to .95, number .42, pink panel .31 to -.06, water mark on a white band to -.36, pink again to the screen.
    lay(C, "HYPE", black, .068f, [](V p) { return UV{-(p.x - .780f), -p.y}; }, TOP, 0, 1.0f);
    lay(C, car == 31 ? "N31S" : "N11", black, .125f, nose(.425f), TOP);
    lay(C, "BWT_L", blue, .118f, nose(-.210f), TOP, 0, .80f);
    lay(C, "BWT_L", blue, .060f, flank(-.020f, .458f), SIDE, 0, 1.22f);
    auto panel = [](V p) { return std::max(std::abs(p.y) - (chHalf(p.x) - .024f), std::min(std::max(p.x - .310f, -.060f - p.x), std::max(p.x + .360f, -.660f - p.x))); };
    C.push_back({pink, .004f, [=](V p) { return panel(p); }, TOP});
    C.push_back({magenta, .003f, [=](V p) { float d = level(p, edge); return std::max({std::abs(d + .013f) - .0125f * ss(1.0f, .55f, p.x), p.x - .98f, -1.25f - p.x}); }, nullptr});
    C.push_back({white, .004f, [=](V p) { return std::max(-level(p, edge) - .003f, -1.30f + stage::CABIN_SHIFT - p.x); }, nullptr});
    C.push_back({white, .004f, [](V p) { return (.80f + .9f * std::max(0.f, chTop(p.x) - p.z) - p.x) * .75f; }, nullptr});
    C.push_back({white, .004f, [=](V p) { return std::max(level(p, sill), p.x - .34f); }, nullptr});
    // ---- engine cover, airbox, pods and blade
    static const Line crest{{-2.50f, 1.16f}, {-2.66f, 1.07f}, {-2.90f, .935f}, {-3.15f, .800f}, {-3.40f, .675f}, {-3.65f, .575f}, {-4.05f, .515f}};    // white panel above
    static const Line ribbon{{-1.95f, .640f}, {-2.30f, .668f}, {-2.60f, .690f}, {-2.90f, .668f}, {-3.20f, .600f}, {-3.50f, .535f}, {-4.05f, .480f}};
    static const Line keel{{-1.60f, .235f}, {-1.90f, .272f}, {-2.25f, .325f}, {-2.60f, .395f}, {-2.90f, .375f}, {-3.20f, .325f}, {-3.60f, .270f}, {-4.05f, .250f}};
    const Gate brow = [](V p, V n) { return std::abs(p.y) > .30f && (std::abs(n.y) > .30f || n.z > .30f); }, blade = [](V p, V n) { return std::abs(n.y) > .06f && std::abs(p.y) > .0008f; }, shoulder = [](V p, V n) { return std::abs(n.y) > .5f && std::abs(p.y) < .30f; };
    const float air = -2.650f + .5f * ahead; auto& E = k.cover;
    // The round symbol always leads the letters, so it sits by the inlet on the left flank and by the rear tyre on the right.
    { const float H = .232f; const Plane pod = [](V p) { return UV{reading(p, -2.190f), slimGirth(p) - .392f}; }, word = shift(pod, .1636f), drop = shift(pod, -.3584f);
      lay(E, "BWT_L", blue, H, word, brow); lay(E, "BWT_D", blue, 1.02f * H, drop, brow);
      lay(E, "BWT_D_W", white, 1.02f * H, drop, brow, .0150f); lay(E, "BWT_L", white, H, word, brow, .0150f); }
    lay(E, "BWT_L", blue, .135f, tilted(-3.280f, .862f, .20f), blade, 0, 1.22f);
    lay(E, "NEC", black, .054f, flank(air, .905f), shoulder);
    E.push_back({magenta, .003f, [](V p) { return std::max(std::abs(crest.over(warp(p.x), p.z) + .0065f) - .0035f, warp(p.x) + 2.50f); }, nullptr});
    E.push_back({white, .004f, [](V p) { return std::max(-crest.over(warp(p.x), p.z), warp(p.x) + 2.50f); }, nullptr});
    E.push_back({white, .003f, [](V p) { return std::max(std::abs(ribbon.over(p.x, p.z)) - .0135f * ss(-1.95f, -2.7f, p.x) * ss(-3.45f, -2.85f, p.x), p.x + 1.98f); }, nullptr});
    E.push_back({magenta, .003f, [](V p) { return std::max(std::abs(ribbon.over(p.x, p.z) + .0215f * ss(-1.95f, -2.7f, p.x)) - .0030f, p.x + 2.20f); }, nullptr});
    E.push_back({white, .004f, [](V p) { return std::max(keel.over(p.x, p.z), p.x + 1.62f); }, [](V p, V) { return std::abs(p.y) > .12f; }});
    // ---- rear wing: dark energy-drink lettering across the white flap, seen from ahead; the rear face is not visible in the footage and repeats it
    auto& R = k.rear;
    lay(R, "HYPE", black, .104f, [](V p) { return UV{p.y, flapChord(p)}; }, FLAP_FRONT, 0, 1.35f);
    lay(R, "HYPE", black, .090f, [](V p) { return UV{-p.y, flapChord(p) - .013f}; }, FLAP_BACK, 0, 1.30f);
    R.push_back({white, .004f, [](V p) { return p.x - wings.plate.at(wings.plate.lo, p.z) - .022f; }, [](V p, V n) { return p.z > .60f && PLATE(p, n); }});
    static const Line sweep{{-3.88f, .690f}, {-4.05f, .735f}, {-4.25f, .775f}, {-4.45f, .800f}};
    R.push_back({white, .003f, [](V p) { return std::abs(sweep.over(p.x, p.z) + .006f) - .006f; }, PLATE});
    R.push_back({magenta, .003f, [](V p) { return -sweep.over(p.x, p.z) - .006f; }, PLATE});
    // ---- front wing
    static const Line split{{.48f, .235f}, {.66f, .205f}, {.86f, .165f}, {1.06f, .130f}};
    lay(k.frontPlate, "BWT_L", blue, .050f, flank(.750f, .212f), FOOTPLATE, 0, 1.22f);
    k.frontPlate.push_back({pink, .003f, [](V p) { return -split.over(p.x, p.z); }, FOOTPLATE});
    // ---- halo: pink where it faces forward, black along the top with the footwear mark either side of the water mark
    const Gate crownOf = [](V, V n) { return n.z > .30f; };
    lay(k.halo, "BWT_U", blue, .030f, [](V p) { UV q = rail(p); return UV{q.u, q.v}; }, crownOf); lay(k.halo, "BWT_U", white, .030f, [](V p) { return rail(p); }, crownOf, .0028f);
    for (float at : {-.200f, .200f}) lay(k.halo, "DUO", white, .030f, [=](V p) { UV q = rail(p); return UV{q.u - at, q.v}; }, crownOf);
    k.halo.push_back({black, .003f, [](V p) { return belowHoopLine(p, .0152f); }, nullptr});      // a line at constant height, not a facet test, so the edge has no teeth
    const float shellMid = cockpit_parts::mirror(1).centre.z; k.mirrorArt.push_back({pink, .003f, [=](V p) { return shellMid + .016f - p.z; }, nullptr});
    // ---- driver: an original design, not any real driver's helmet
    k.helmet = white; k.helmetTrim = magenta; k.suit = k.cloth(rgb(0xD98BBC)); k.suitTrim = k.cloth(rgb(0xDFDFE0)); k.cuff = k.cloth(rgb(0xDFDFE0)); k.gloveCloth = rgb(0xDFDFE0); k.gloveInk = rgb(0x26409F); k.gloveMark = "BWT";
    auto wave = [](V p) { return p.z + .030f + .20f * p.x; };
    lay(k.helmetArt, "BWT_L", blue, .034f, [](V p) { return UV{-p.y, p.z - .030f}; }, [](V p, V n) { return p.x < 0 && n.x < -.45f; });
    lay(k.helmetArt, "BWT_L", blue, .028f, flank(-.035f, .078f), SIDE);
    k.helmetArt.push_back({blue, .0015f, [](V p) { return std::abs(std::hypot(p.x + .010f, p.y) - .052f) - .0035f; }, [](V p, V) { return p.z > .06f; }});
    k.helmetArt.push_back({pink, .0020f, [](V p) { return std::hypot(p.x + .010f, p.y) - .049f; }, [](V p, V) { return p.z > .06f; }});
    k.helmetArt.push_back({magenta, .0012f, [=](V p) { return std::abs(wave(p) - .0060f) - .0022f; }, nullptr});
    k.helmetArt.push_back({pink, .0020f, [=](V p) { return wave(p); }, nullptr});
    lay(k.suitArt, "BWT_L", s.mat(rgb(0x26409F), .8f, 0, FABRIC, 0, {}, -2), .050f, [](V p) { return UV{reading(p, -1.845f + TORSO_X), p.z - .545f - wheel_mount::lift()}; }, [](V p, V n) { return std::abs(p.y) > .17f && std::abs(n.y) > .45f; });
    k.suitArt.push_back({k.suitTrim, .003f, [](V p) { return std::max(std::abs(p.y) - .105f, -1.0f); }, nullptr});
    k.suitArt.push_back({k.suitTrim, .003f, [](V p) { return std::abs(p.x + 1.640f - TORSO_X) - .030f; }, [](V p, V) { return std::abs(p.y) > .15f; }});
    return k;
}

// ---------------------------------------------------------------- envelope
// Smooth field applied to the bodywork only. Identity over the chassis, where cockpit, halo and suspension attach.
static bool moves(V p) { return (p.x < -1.3f && std::abs(p.y) > .34f) || (p.x < -1.70f && p.z > .90f) || (p.x < -3.0f && p.z < .66f) || p.x > -.60f; }
static V shape(V p) {
    float a = std::abs(p.y), sg = p.y < 0 ? -1.f : 1.f;
    if (p.x < -1.3f) {
        float o = std::max(0.f, a - .36f), e = o * o / (o + .022f), low = 1 - ss(.24f, .50f, p.z), aft = ss(-2.05f, -3.15f, p.x);
        a -= e * (form.slim + form.under * low + form.waist * aft);                                                         // slimmer pod, deeper undercut, tighter waist
        p.z -= .030f * ss(-2.05f, -3.0f, p.x) * (1 - ss(-3.35f, -3.75f, p.x)) * ss(.34f, .50f, a) * ss(.34f, .54f, p.z);        // falling deck
        p.z += .062f * ss(.44f, .72f, a) * (1 - ss(.36f, .52f, p.z)) * ss(-2.05f, -1.72f, p.x) * ss(.22f, .32f, p.z);           // small sloped triangular inlet
    }
    if (p.x < -1.70f && p.z > .90f) a *= 1 + form.intake * ss(.92f, 1.02f, p.z) * ss(-2.95f, -2.55f, p.x);             // rounder, wider engine intake
    if (p.x < -3.0f && p.z < .66f) a *= 1 + .16f * ss(-3.15f, -3.65f, p.x) * bump(.36f, .43f, .52f, .64f, p.z) * ss(.10f, .15f, a + .15f * ss(-3.95f, -3.80f, p.x));   // fuller cooling exit round the tailpipe
    if (p.x > -.60f) {                                                                                                // broad flat nose; dies out away from the skin
        const float b = tubHalf(std::min(p.x, .93f)), low = lerp(1.f, ss(.24f, .34f, p.z), ss(.05f, .40f, p.x));
        a *= 1 + (broad(p.x) / b - 1) * ss(-.60f, -.30f, p.x) * low * (1 - ss(b * 1.05f, b * 3.4f, a));
    }
    p.y = a * sg; return p;
}
static Vert shape(Vert v) {
    if (!moves(v.p)) return v;
    V n = v.n, t = unit(cross(n, std::abs(n.z) < .8f ? V{0, 0, 1} : V{1, 0, 0})), b = cross(n, t); const float e = 1e-3f;
    V q = cross(shape(v.p + t * e) - shape(v.p - t * e), shape(v.p + b * e) - shape(v.p - b * e));
    if (dot(q, q) > 1e-18f) { q = unit(q); v.n = dot(q, n) < 0 ? -q : q; }
    v.p = shape(v.p); return v;
}

// ---------------------------------------------------------------- lofting for the added parts
using Row = vector<V>;
// Rows of closed sections. Normals are finite differences, turned away from each section's centre (or toward it).
static void loft(Scene& s, const vector<Row>& g, std::function<int(int, int)> mat, float turn = 1) {
    const int n = int(g.size()), k = int(g[0].size()); vector<Vert> v(size_t(n) * k); vector<V> c;
    for (auto& r : g) { V o; for (V p : r) o += p; c.push_back(o / float(k)); }
    // Every raw normal of one loft points to the same side of its skin, so the side is settled once by vote. Asking each point whether it
    // faces away from its section's middle goes wrong on tall flared sections such as the blade's foot, and leaves neighbours opposed.
    vector<V> raw(v.size()); float side = 0;
    for (int i = 0; i < n; i++) for (int j = 0; j < k; j++) { V &q = raw[size_t(i) * k + j]; q = unit(cross(g[std::min(i + 1, n - 1)][j] - g[std::max(i - 1, 0)][j], g[i][(j + 1) % k] - g[i][(j + k - 1) % k])); if (len(q) >= .5f) side += dot(q, unit(g[i][j] - c[i])); }
    side = side * turn < 0 ? -1.f : 1.f;
    float len0 = 0;
    for (int i = 0; i < n; i++) { if (i) len0 += len(c[i] - c[i - 1]); float along = 0; for (int j = 0; j < k; j++) {
        V q = raw[size_t(i) * k + j];
        if (j) along += len(g[i][j] - g[i][j - 1]);
        if (len(q) < .5f) { q = unit(i < n / 2 ? c[0] - c[n - 1] : c[n - 1] - c[0]); if (dot(q, g[i][j] - c[i]) * turn < 0) q = -q; } else q = q * side;
        v[size_t(i) * k + j] = {g[i][j], q, {len0, along}}; } }
    for (int i = 0; i + 1 < n; i++) for (int j = 0; j < k; j++) { int l = (j + 1) % k; auto at = [&](int a, int b) { return v[size_t(a) * k + b]; }; int m = mat(i, j); s.smooth(at(i, j), at(i + 1, j), at(i + 1, l), m); s.smooth(at(i, j), at(i + 1, l), at(i, l), m); }
}
static vector<V> spline(const vector<V>& c, int sub) {
    vector<V> o; const int n = int(c.size());
    for (int i = 0; i + 1 < n; i++) { V a = c[std::max(0, i - 1)], b = c[i], d = c[i + 1], e = c[std::min(n - 1, i + 2)]; for (int k = 0; k < sub; k++) { float t = k / float(sub), u = t * t, w = u * t; o.push_back((b * 2 + (d - a) * t + (a * 2 - b * 5 + d * 4 - e) * u + (b * 3 - a - d * 3 + e) * w) * .5f); } }
    o.push_back(c.back()); return o;
}
// Cambered aerofoil swept along a leading-edge path with rounded ends. up = suction side.
static void foil(Scene& s, const vector<V>& path, V chord, V up, float thick, float camber, int mat, std::function<float(float)> scale = nullptr) {
    vector<V> c = spline(path, 16); vector<Row> g; const int n = int(c.size()), H = 26; float total = 0; vector<float> at{0}; for (int i = 1; i < n; i++) at.push_back(total += len(c[i] - c[i - 1]));
    const float L = len(chord), rim = std::min(.45f * total, thick * .7f); V e = chord / L;
    auto section = [&](V le, V tan, float k, float sc) {
        V u = up - e * dot(up, e); u = unit(u - tan * (dot(u, tan) * .9f)); Row r;
        for (int j = 0; j < 2 * H; j++) { bool top = j < H; float q = (top ? j + .5f : 2 * H - j - .5f) / H, x = .5f * (1 - std::cos(PI * q)), y = 5 * thick * (.2969f * std::sqrt(x) - .126f * x - .3516f * x * x + .2843f * x * x * x - .1015f * x * x * x * x) + .0004f * x; r.push_back(le + e * (L * sc * x) + u * (camber * L * 4 * x * (1 - x) + (top ? y : -y) * k)); }
        return r; };
    for (int i = 0; i < n; i++) {
        V t = unit(c[std::min(i + 1, n - 1)] - c[std::max(i - 1, 0)]); float sc = scale ? scale(at[i] / total) : 1;
        if (i == 0) for (int q = 0; q < 6; q++) { float a = q / 6.f; g.push_back(section(c[0] + t * (rim * (1 - std::cos(a * PI / 2))), t, std::max(.02f, std::sin(a * PI / 2)), sc)); }
        if (at[i] > rim && at[i] < total - rim) g.push_back(section(c[i], t, 1, sc));
        if (i == n - 1) for (int q = 5; q >= 0; q--) { float a = q / 6.f; g.push_back(section(c[n - 1] - t * (rim * (1 - std::cos(a * PI / 2))), t, std::max(.02f, std::sin(a * PI / 2)), sc)); }
    }
    loft(s, g, [&](int, int) { return mat; });
}
static void both(const std::function<void(float)>& f) { f(1); f(-1); }

static float floorTop(float x) { return .091f + .012f * (-x - .6f); }
static void buildParts(Scene& s, const Look& m, const std::function<float(float)>& spine, Scene& painted) {
    // Engine-cover blade: broad root faired into the spine, near-vertical trailing edge.
    static const Line crown{{-2.44f, 1.080f}, {-2.62f, 1.097f}, {-2.80f, 1.076f}, {-3.05f, 1.024f}, {-3.30f, .964f}, {-3.50f, .913f}, {-3.60f, .884f}};
    { vector<Row> g; const int N = 230, H = 54;
      for (int i = 0; i <= N; i++) {
          float f = i / float(N), x0 = lerp(-2.46f + .95f * ahead, -3.600f, f); Row r;
          auto wall = [&](float t, float sg) { float x = x0 - .045f * f * (1 - t), root = spine(x) - .014f, rise = std::sin(1.5708f * std::min(1.f, f / .30f)), top = root + std::max(.006f, (crown(warp(x0)) - root) * rise), z = lerp(root, top, t);
              float w = (.0030f + .0150f * std::pow(1 - t, 3.f)) * std::sqrt(std::max(0.f, 1 - std::pow(t, 14.f))) * std::min(1.f, .15f + i / 14.f) * std::min(1.f, .25f + (N - i) / 5.f); return V{x, sg * w, z}; };
          for (int j = 0; j <= H; j++) r.push_back(wall(j / float(H), 1));
          for (int j = H - 1; j >= 0; j--) r.push_back(wall(j / float(H), -1));
          g.push_back(r); }
      loft(painted, g, [&](int, int) { return m.fin; });
      const Row& e = g.back(); for (int j = 0; j < H; j++) painted.quad(e[j], e[j + 1], e[2 * H - j - 1], e[2 * H - j], m.finEdge); }
    // Slotted T-wing tiers on the blade's trailing edge, tied by tip plates when there are two.
    for (int k = 0; k < m.form.tees; k++) {
        const float z = m.form.teeZ + (k ? .066f : 0), x = k ? -3.572f : -3.588f, w = k ? .225f : .245f;
        vector<V> p{{x - .026f, -w, z - .016f}, {x - .012f, -w * .62f, z - .004f}, {x, -.05f, z}, {x, .05f, z}, {x - .012f, w * .62f, z - .004f}, {x - .026f, w, z - .016f}};
        foil(s, p, {-.052f, 0, .010f}, {0, 0, -1}, .0050f, .05f, m.carbon); for (V& q : p) q += V{-.056f, 0, .0135f}; foil(s, p, {-.030f, 0, .017f}, {0, 0, -1}, .0036f, .05f, m.carbon);
    }
    if (m.form.tees > 1) both([&](float q) { foil(s, {{-3.606f, q * .246f, .782f}, {-3.600f, q * .243f, .832f}, {-3.592f, q * .227f, .884f}}, {-.092f, 0, .008f}, {0, q, 0}, .0030f, 0, m.carbon); });
    if (m.form.tees) { const float z = m.form.teeZ; foil(s, {{-3.560f, 0, z - .036f}, {-3.560f, 0, z + .012f}, {-3.550f, 0, z + (m.form.tees > 1 ? .072f : .020f)}}, {-.095f, 0, .006f}, {0, 1, 0}, .0085f, 0, m.carbon); }
    both([&](float q) {
        // Mirror struts from the sidepod leading edge up to the shells, wherever cockpit() puts them.
        const cockpit_parts::MirrorPlace shell = cockpit_parts::mirror(q); const V top = shell.strut + V{stage::CABIN_SHIFT + .003f, -q * .005f, .004f};
        auto strut = [&](V a, V b, V f1, V f2) { auto at = [&](V f) { return V{lerp(a.x, b.x, f.x), lerp(a.y, b.y, f.y), lerp(a.z, b.z, f.z)}; }; foil(s, {a, at(f1), at(f2), b}, {-.026f, 0, -.004f}, {0, 0, 1}, .0062f, 0, m.carbon); };
        strut({-1.640f, q * .500f, .600f}, top - V{0, q * .070f, 0}, {.26f, .35f, .44f}, {.67f, .78f, .84f});
        strut({-1.665f, q * .625f, .588f}, top, {.24f, .45f, .43f}, {.64f, .85f, .83f});
        // Six strakes on the floor's leading edge.
        for (int i = 0; i < 6; i++) { float y = .430f + .048f * i, x = -1.205f - .034f * i - .0012f * i * i, z = floorTop(x) - .003f; foil(s, {{x, q * y, z}, {x - .012f, q * (y + .002f), z + .030f}, {x - .036f, q * (y + .007f), z + .058f - .002f * i}}, {-.105f, q * .020f, .001f}, {0, q, 0}, .0030f, .03f, m.carbon, [](float t) { return 1 - .45f * t; }); }
        // Flap over the upturned floor edge ahead of the rear tyre, on three stays.
        const float x = -3.030f, z = floorTop(x);
        foil(s, {{x + .010f, q * .640f, z + .052f}, {x, q * .700f, z + .058f}, {x - .014f, q * .762f, z + .066f}, {x - .024f, q * .792f, z + .078f}}, {-.205f, q * .012f, .034f}, {0, 0, -1}, .0050f, .035f, m.carbon);
        for (float y : {.655f, .720f, .782f}) foil(s, {{x - .050f, q * y, z - .002f}, {x - .052f, q * (y + .001f), z + .034f}, {x - .056f, q * (y + .002f), z + .070f}}, {-.070f, 0, .006f}, {0, q, 0}, .0026f, 0, m.carbon);
        // Stacked winglets either side of the rear crash structure.
        for (int i = 0; i < 3; i++) { float zz = .322f + .030f * i, xx = -4.045f - .016f * i; foil(s, {{xx, q * .074f, zz}, {xx - .004f, q * .130f, zz + .004f}, {xx - .014f, q * .186f, zz + .012f}, {xx - .022f, q * .214f, zz + .024f}}, {-.062f, 0, .024f}, {0, 0, -1}, .0044f, .06f, m.carbon); }
        foil(s, {{-4.052f, q * .216f, .318f}, {-4.062f, q * .218f, .365f}, {-4.080f, q * .214f, .418f}}, {-.078f, 0, .016f}, {0, q, 0}, .0030f, 0, m.carbon);
        if (!m.form.eyelets) return;
        // Nose eyelets: open duct flanking the tip, rolled lip, dark throat, faired into the flank.
        vector<Row> g; const int K = 60; vector<int> tag;
        // Raked opening: the upper lip sits well behind the lower one, so the dark slot shows from above as it does head-on in the footage.
        auto ring = [&](float x, float grow, int id) { const float t = sat((.850f - x) / .52f), e = ss(.10f, 1, t); const V c{x, q * lerp(.1315f, .122f, e), lerp(.318f, .400f, t)};
            const float a = lerp(.0335f, .0140f, e) + grow, b = lerp(.0740f, .0220f, e) + grow; Row r;
            for (int j = 0; j < K; j++) { const float w = TAU * j / K, u = std::cos(w), v = std::sin(w); r.push_back(c + V{-.130f * v * (1 - t), a * std::copysign(std::pow(std::abs(u), .62f), u), b * std::copysign(std::pow(std::abs(v), .62f), v)}); }
            g.push_back(r); tag.push_back(id); };
        for (int i = 0; i <= 40; i++) ring(lerp(.330f, .845f, i / 40.f), 0, 0);
        for (int i = 1; i <= 8; i++) { float w = PI * i / 8; ring(.845f + .0030f * std::sin(w), -.0022f * (1 - std::cos(w)), 0); }
        const size_t skin = g.size(); vector<Row> outer(g.begin(), g.end()); loft(painted, outer, [&](int, int) { return m.duct; });
        g.erase(g.begin(), g.begin() + long(skin) - 1); tag.clear(); for (int i = 1; i <= 24; i++) ring(lerp(.845f, .560f, i / 24.f), -.0044f - .004f * i / 24, 1);
        loft(s, g, [&](int, int) { return m.dark; }, -1);
        const Row& e = g.back(); V o; for (V p : e) o += p; o = o / float(K); for (int j = 0; j < K; j++) s.tri(o, e[j], e[(j + 1) % K], m.dark);
    });
}

// ---------------------------------------------------------------- donor classification
static bool painted(const Mat& q) { return q.tex >= 0 || (q.finish == PAINT && std::max({q.color.x, q.color.y, q.color.z}) > .045f); }
static bool tealish(const Mat& q) { return q.finish != GLASS && q.finish != STEEL && q.color.y > 2.2f * q.color.x && q.color.z > 2.2f * q.color.x && std::max(q.emit.y, q.emit.x) < 1e-4f; }
// Nothing on the outside of a traffic car emits. The only lamp is the FIA rain light on the rear impact structure, and it is
// off in the dry: dark ruby lens material, no glow. Brake discs stay dark too, because no disc temperature is known.
static bool ruby(const Mat& q) { return q.finish == PLAIN && q.color.x > .02f && q.color.x > 12 * q.color.y && q.color.x > 12 * q.color.z; }
static Mat unlit(Mat q) { if (ruby(q)) { q.color = V{.060f, .0016f, .0022f}; q.rough = .12f; q.coat = 1; } q.emit = V{}; return q; }
static V centre(const Tri& t) { return (t.a.p + t.b.p + t.c.p) / 3; }
static void append(Scene& s, const vector<Tri>& t, const vector<int>& mat) { for (Tri q : t) { q.mat = mat[size_t(q.mat)]; if (q.mat >= 0) s.tris.push_back(q); } }
static void cut(const Tri& t, const vector<Layer>& L, int base, const Sink& out) { paint({t.a, {1, 0, 0}}, {t.b, {0, 1, 0}}, {t.c, {0, 0, 1}}, L, 0, base, out); }

// ---------------------------------------------------------------- glove print
// Two backs of hand in team cloth and two compliance labels, laid out on the shared .24 m glove sheet. The print is cut into the glove
// mesh in sheet coordinates, like every other paint edge, so no image map is written or loaded; the cloth's weave comes from its material.
static constexpr float SHEET = .24f;
static void knit(Look& k) {
    Scene& s = k.pal; const int cloth = k.cloth(k.gloveCloth), ink = s.mat(k.gloveInk, .70f, 0, FABRIC, 0, {}, -2), red = s.mat(rgb(0xDB1A24), .55f), white = s.mat(rgb(0xF2F2F2), .55f); auto& L = k.gloveArt;
    const Gate back = [](V p, V) { return p.y > .115f; }, label = [](V p, V) { return p.y <= .115f; };
    for (float cx : {.060f, .180f}) {
        lay(L, k.gloveMark, ink, .0125f, [=](V p) { return UV{p.x - cx, p.y - .176f}; }, back, 0, 1, .00016f);
        for (float y : {.158f, .194f}) L.push_back({ink, .0004f, [=](V p) { return std::max(std::abs(p.y - y) - .0016f, std::abs(p.x - cx) - .027f); }, back}); }
    L.push_back({cloth, .01f, [](V) { return -1.f; }, back});
    for (float cx : {.040f, .110f}) for (auto& e : {std::make_tuple("FIA1", .0031f, .0125f), std::make_tuple("FIA2", .0040f, .0040f), std::make_tuple("FIA3", .0031f, -.0125f)})
        { const float up = .060f + std::get<2>(e); lay(L, std::get<0>(e), white, std::get<1>(e), [=](V p) { return UV{p.x - cx, p.y - up}; }, label, 0, 1, .00012f); }
    for (float cx : {.040f, .110f}) L.push_back({red, .0004f, [=](V p) { return std::max(std::abs(p.x - cx) - .0239f, std::abs(p.y - .060f) - .0197f); }, label});
    L.push_back({white, .01f, [](V) { return -1.f; }, label});
}

struct Store {
    vector<Mat> mats; vector<Tri> fixed; size_t aeroTris = 0, kitTris = 0;
    vector<Piece> wing, kit, glove;                                                                     // cut pieces of live aero and driver triangles
    vector<Tri> cabin; vector<int> cockpitMat, kitMat;                                           // KEEP: donor material; SKIP: replaced; otherwise a palette index
    int rim = 0;
    bool works = false; size_t bodyTris = 0; vector<int> bodyMat; vector<Piece> bodyArt;           // the second car of the hero's own team: donor paint and maps stay
};
enum : int { KEEP = -1, SKIP = -2 };
// pilot() and the driver's-eye camera share this head frame, so the helmet paint follows the seat wherever it is set.
static const driver_head::Head& headAtRest() { static const driver_head::Head h = driver_head::pose(Pose{}); return h; }
static V helmetAxes(V d) { const auto& h = headAtRest(); return {dot(d, h.x), dot(d, h.y), dot(d, h.z)}; }
static V helmetLocal(V p) { return helmetAxes(p - headAtRest().o); }
static bool onHelmet(V p) { return len(helmetLocal(p)) < .22f; }                             // clear of the harness buckle, which is the only other painted part
// Matt navy, yellow and red. 33 and 3 differ in the number and the camera colour.
static Look redBull(int car) {
    Look k = bare(); k.team = "rb"; Scene& s = k.pal;
    const int navy = s.mat(rgb(0x1A2136), .48f, 0, PAINT, .12f), yellow = s.mat(rgb(0xF6B400), .40f, 0, PAINT, .25f), red = s.mat(rgb(0xD0123A), .40f, 0, PAINT, .25f), white = s.mat(rgb(0xE8E9EC), .42f, 0, PAINT, .2f), green = s.mat(rgb(0x1E9B52), .42f, 0, PAINT, .2f), black = s.mat({.010f, .010f, .012f}, .45f, 0, PAINT, .2f);
    k.body = k.fin = k.finEdge = k.duct = k.mainTop = k.flap = k.plateOut = k.footplate = k.frontTop = k.pylon = k.hoop = k.post = k.leg = k.tray = k.mirror = navy; k.accent = red;
    if (car == 33) k.tcam = s.mat(rgb(0xD8E11A), .30f, 0, PAINT, .8f);
    const std::string number = car == 33 ? "N33" : "N3";
    auto& C = k.chassis;
    // Yellow tip with a red bull towards each edge, three partner marks, then the wide red number ahead of the screen.
    for (float q : {-1.f, 1.f}) lay(C, "BULL", red, .062f, [=](V p) { return UV{-q * (p.y - q * .070f), -(p.x - .690f)}; }, TOP);
    C.push_back({yellow, .003f, [](V p) { return .640f + .055f * std::cos(p.y * 34) - p.x; }, nullptr});
    lay(C, "MOBIL1", white, .034f, nose(.535f), TOP); lay(C, "MOBIL1_O", red, .034f, nose(.535f), TOP); lay(C, "MOBIL1_1", red, .034f, nose(.535f), TOP);
    lay(C, "CITRIX", white, .050f, nose(.425f), TOP); lay(C, "PIRELLI_W", white, .036f, nose(.315f), TOP);
    lay(C, number, red, .135f, nose(.020f), TOP, 0, car == 33 ? 1.0f : 1.15f);
    lay(C, "ASTON", white, .058f, flank(-.730f, .500f), SIDE); band(C, red, -.420f, -.060f, .500f, .012f, SIDE);
    lay(C, "CITRIX", white, .056f, flank(-1.470f, .588f), SIDE);
    // The small team mark the driver sees over the wheel, read from the cockpit.
    lay(C, "REDBULL", red, .040f, [](V p) { return UV{-p.y, p.x + .775f}; }, TOP); for (float q : {-1.f, 1.f}) lay(C, "BULL", red, .045f, [=](V p) { return UV{q * (p.y - q * .055f), p.x + .722f}; }, TOP);
    // ---- cover: the charging bull in red with a yellow edge, yellow airbox ahead of it, number and maker's mark behind
    auto& E = k.cover; const float air = .5f * ahead;
    const Plane charge = [=](V p) { const float u = p.x + 2.530f - air; return UV{u, p.z - .845f}; };                            // head to the front on both sides
    const Gate wrap = [](V p, V n) { return std::abs(n.y) > .03f && std::abs(p.y) < .34f && std::abs(p.y) > .0008f; };            // carried over the fillet between airbox and blade
    lay(E, "BULL", red, .400f, charge, wrap, 0, 1.36f); lay(E, "BULL", yellow, .400f, charge, wrap, .014f, 1.36f);
    E.push_back({yellow, .004f, [=](V p) { return std::max(-2.120f + air + .10f * std::sin(p.z * 9) - p.x, .700f - p.z); }, [](V p, V) { return std::abs(p.y) < .34f; }});
    lay(E, number, red, .135f, flank(-3.170f, .830f), BLADE); 
    lay(E, "TAGHEUER", white, .062f, flank(-2.960f, .602f), SPINE);
    for (auto& e : {std::make_pair("TAG_W", white), std::make_pair("TAG_R", red), std::make_pair("TAG_G", green), std::make_pair("TAG_F", white)}) lay(E, e.first, e.second, .088f, [](V p) { return UV{reading(p, -2.670f), p.z - .602f}; }, SPINE);
    lay(E, "SIEMENS", white, .024f, flank(-3.140f, .546f), SPINE); lay(E, "ATT", white, .026f, flank(-2.960f, .546f), SPINE); lay(E, "HPE", white, .024f, flank(-2.800f, .546f), SPINE);
    lay(E, "REDBULL", red, .290f, flank(-2.265f, .345f), POD);
    k.vane = navy; for (auto& e : {std::make_pair("RAUCH_R", red), std::make_pair("RAUCH_T", black), std::make_pair("RAUCH_Y", yellow)}) lay(k.vaneArt, e.first, e.second, .115f, flank(-.649f, .245f), SIDE);
    lay(k.vaneArt, "PUMA", white, .048f, flank(-1.497f, .420f), SIDE);
    lay(k.rear, "ASTON", white, .092f, [](V p) { return UV{p.y, flapChord(p)}; }, FLAP_FRONT); lay(k.rear, "ASTON", white, .088f, [](V p) { return UV{-p.y, flapChord(p) - .010f}; }, FLAP_BACK);
    lay(k.rear, "ESSO", white, .120f, sideMark(.668f), PLATE); lay(k.frontPlate, "MOBIL1", white, .050f, flank(.750f, .212f), FOOTPLATE); lay(k.frontPlate, "MOBIL1_O", red, .050f, flank(.750f, .212f), FOOTPLATE); lay(k.frontPlate, "MOBIL1_1", red, .050f, flank(.750f, .212f), FOOTPLATE);
    for (auto& e : {std::make_pair("TAG_W", white), std::make_pair("TAG_R", red), std::make_pair("TAG_G", green), std::make_pair("TAG_F", white)}) lay(k.halo, e.first, e.second, .056f, [](V p) { return rail(p); }, HOOP);      // read from the cockpit
    const float shellMid = cockpit_parts::mirror(1).centre.z; k.mirrorArt.push_back({yellow, .003f, [=](V p) { return shellMid + .012f - p.z; }, [](V, V n) { return n.x > -.2f; }});
    // Front flaps: the bull again, broken up by the slots, over navy.
    lay(k.front, "BULL", red, .270f, [](V p) { return UV{.600f - std::abs(p.y), .690f - p.x}; }, nullptr, 0, 1.10f);
    k.front.push_back({red, .003f, [](V p) { return std::max({std::abs(foilChord(p) - .015f) - .012f, .60f - std::abs(p.y), std::abs(p.y) - .86f}); }, nullptr}); k.front.push_back({navy, .003f, [](V) { return -1.f; }, nullptr});
    // Original helmet: navy, a yellow keel and a single red hoop.
    k.helmet = navy; k.helmetTrim = red; k.suit = k.cloth(rgb(0x1B2540)); k.suitTrim = k.cloth(rgb(0xB9162F)); k.cuff = k.cloth(rgb(0x1B2540)); k.gloveCloth = rgb(0x1E2A48); k.gloveInk = rgb(0xE8E9EC); k.gloveMark = "REDBULL";
    k.helmetArt.push_back({red, .0015f, [](V p) { return std::abs(p.x + .035f + .25f * p.z) - .009f; }, [](V p, V) { return p.z > -.02f; }});
    k.helmetArt.push_back({yellow, .0020f, [](V p) { return p.z + .050f + .22f * p.x; }, nullptr});
    (void)black; return k;
}

// A filled disc and a filled slanted block on a flank, for the round and boxed partner marks.
static void disc(vector<Layer>& L, int mat, float x, float z, float r, const Gate& gate) { L.push_back({mat, .0015f, [=](V p) { return std::hypot(p.x - x, p.z - z) - r; }, gate}); }
static void block(vector<Layer>& L, int mat, const Plane& at, float w, float h, float lean, const Gate& gate) { L.push_back({mat, .0015f, [=](V p) { const UV q = at(p); return std::max(std::abs(q.u - lean * q.v) - .5f * w, std::abs(q.v) - .5f * h); }, gate}); }
// A painted line of varying thickness on a flank: l gives its height by x, t its half thickness.
static void stripe(vector<Layer>& L, int mat, const Line& l, const Line& t, float x0, float x1, const Gate& gate) { L.push_back({mat, .002f, [=](V p) { return std::max({std::abs(l.over(p.x, p.z)) - t(p.x), x0 - p.x, p.x - x1}); }, gate}); }

// Yellow nose and wings over black. 27 and 55 differ in the number and the camera colour. The flank is laid out from a side view of 27 in the footage.
static Look renault(int car) {
    Look k = bare(); k.team = "rs"; k.form.mid = .142f; k.form.tip = .138f; k.form.under = .165f; k.form.waist = .105f; Scene& s = k.pal;
    const int yellow = k.gloss(rgb(0xF2D200), .30f), black = s.mat({.0105f, .0105f, .0115f}, .34f, 0, PAINT, .7f), white = k.gloss(rgb(0xE9E9EA), .32f), red = k.gloss(rgb(0xC8161D), .32f), green = k.gloss(rgb(0x00833E), .32f), grey = s.mat(rgb(0xA9ACB0), .34f, .2f, PAINT, .8f);
    k.body = k.fin = k.duct = k.mainTop = k.plateOut = k.footplate = k.hoop = k.post = k.leg = k.tray = k.mirror = k.pylon = black; k.finEdge = k.flap = k.accent = yellow; k.frontTop = black;
    if (car == 55) k.tcam = s.mat(rgb(0xD8E11A), .30f, 0, PAINT, .8f);
    const std::string number = car == 55 ? "N55" : "N27";
    k.front.push_back({yellow, .003f, [](V p) { const float y = std::abs(p.y); return std::max(y - .530f - .10f * (.62f - p.x), .22f * (.44f - foilChord(p))); }, nullptr}); k.front.push_back({black, .003f, [](V) { return -1.f; }, nullptr});      // only the inner half of the flaps
    auto& C = k.chassis;
    lay(C, number, yellow, .120f, nose(-.030f), TOP, -.0035f); lay(C, number, black, .120f, nose(-.030f), TOP, .0045f);      // drawn as an outline
    lay(C, "CASTROL", black, .052f, nose(.180f), TOP); lay(C, "PIRELLI_W", black, .030f, nose(.268f), TOP); lay(C, "MICROSOFT", black, .030f, nose(.335f), TOP); lay(C, "MAPFRE", black, .024f, nose(.395f), TOP); lay(C, "INFINITI", black, .050f, nose(.465f), TOP);
    lay(C, "DIAMOND", black, .125f, nose(.815f), TOP);
    // Yellow above, black below; behind the front suspension only the top edge stays yellow, ending in a short upright bar by the cockpit.
    static const Line belly{{1.04f, .02f}, {.4f, .10f}, {0, .30f}, {-.35f, .72f}, {-.55f, .87f}, {-.80f, .89f}, {-1.30f, .90f}};
    C.push_back({yellow, .003f, [](V p) { return std::max(lerp(chLow(p.x), chTop(p.x), belly(p.x)) - p.z, -1.300f - p.x); }, nullptr});
    C.push_back({yellow, .002f, [](V p) { return std::max({std::abs(p.x + 1.285f) - .018f, .400f - p.z}); }, SIDE});
    lay(C, "MAPFRE", white, .075f, flank(-.850f, .518f), SIDE); lay(C, "MICROSOFT", white, .028f, flank(-.620f, .432f), SIDE);      // large and small as at 17.4 to 18 s
    auto& E = k.cover; const float air = .5f * ahead;
    E.push_back({yellow, .003f, [](V p) { return -1.655f - .22f * std::max(0.f, p.z - .40f) - p.x; }, [](V p, V n) { return std::abs(p.y) > .30f && (p.z > .50f || n.x > .35f); }});                  // inlet lips
    // The same yellow runs right round the inlet: a fat outer lip and the lower edge, following the pod's own leading edge.
    static const Line mouth{{.24f, -1.625f}, {.30f, -1.660f}, {.36f, -1.689f}, {.42f, -1.709f}, {.48f, -1.721f}, {.54f, -1.716f}, {.60f, -1.674f}};
    E.push_back({yellow, .002f, [](V p) { return std::max(mouth(p.z) - lerp(.034f, .066f, ss(.28f, .48f, p.z)) - p.x, .262f - p.z); }, [](V p, V) { return std::abs(p.y) > .36f && p.z < .62f; }});
    C.push_back({black, .002f, [](V p) { return std::max(std::abs(p.x - .300f) - .038f, chHalf(p.x) + .010f - std::abs(p.y)); }, [](V p, V) { return p.z > .34f && p.z < .45f; }});      // nose camera pods stay black
    // Flank: round bank mark at the front of the pod, maker's diamond and name low behind it, oil brand on the shoulder, engine brand on the airbox.
    const Plane bank = flank(-1.985f, .380f); lay(E, "RCI", black, .062f, bank, POD); disc(E, white, -1.985f, .380f, .126f, POD);
    lay(E, "BANK", white, .018f, shift(bank, .171f, .032f), POD); lay(E, "AND", white, .018f, shift(bank, .163f), POD); lay(E, "SERVICES", white, .018f, shift(bank, .197f, -.032f), POD);
    lay(E, "RENAULT", white, .050f, [](V p) { return UV{reading(p, -2.630f) - .040f, p.z - .392f}; }, POD); lay(E, "DIAMOND", white, .080f, [](V p) { return UV{reading(p, -2.630f) + .205f, p.z - .392f}; }, POD);
    const Gate shoulder = [](V p, V n) { return std::abs(n.y) + n.z > .45f && std::abs(p.y) > .02f; };
    const Plane oilband = podside(-2.650f, .545f, -.10f), slab = shift(oilband, -.190f);                      // red name on a white slab, then the grade in white
    lay(E, "CASTROL_T", red, .042f, slab, shoulder); block(E, white, slab, .296f, .066f, .10f, shoulder); lay(E, "EDGE", white, .060f, shift(oilband, .130f), shoulder);
    lay(E, "GENII", white, .026f, flank(-3.500f, .705f), BLADE);
    lay(E, "INFINITI", white, .200f, flank(-2.420f + air, .800f), SPINE);
    static const Line upper{{-1.62f, .640f}, {-1.90f, .618f}, {-2.20f, .582f}, {-2.42f, .560f}}, upperT{{-1.62f, .020f}, {-2.05f, .022f}, {-2.42f, .012f}};
    static const Line lower{{-1.55f, .262f}, {-1.80f, .222f}, {-2.20f, .190f}, {-2.75f, .182f}}, lowerT{{-1.55f, .030f}, {-1.85f, .020f}, {-2.75f, .005f}};
    stripe(E, yellow, upper, upperT, -2.33f, -1.62f, shoulder); E.push_back({yellow, .002f, [](V p) { return std::max({std::abs(girth(p) - .545f - .10f * (p.x + 2.65f)) - .008f, p.x + 2.94f, -3.38f - p.x}); }, shoulder}); stripe(E, yellow, lower, lowerT, -2.75f, -1.55f, POD);
    const Plane tag = flank(-3.185f, .842f); lay(E, number, yellow, .118f, tag, BLADE, -.0040f); lay(E, number, black, .118f, tag, BLADE, .0060f); block(E, yellow, tag, .270f, .165f, .16f, BLADE);      // the number in a leaning yellow block
    E.push_back({yellow, .003f, [](V p) { static const Line crest{{-2.50f, 1.060f}, {-2.90f, .985f}, {-3.30f, .900f}, {-3.65f, .815f}}; return std::max(-crest.over(warp(p.x), p.z), warp(p.x) + 2.50f); }, [](V p, V) { return std::abs(p.y) < .30f; }});
    // Round badge on the forward turning vane. The footage shows its place, ring and two lines of lettering but cannot be read; the wording follows a
    // photograph of the same car later that season, and its blackletter is only approximated.
    k.vane = black; const Gate board = SIDE; const float bx = -1.282f, bz = .338f; const Plane badge = flank(bx, bz);
    lay(k.vaneArt, "ESTRELLA", white, .022f, shift(badge, 0, .026f), board); lay(k.vaneArt, "GALICIA", white, .022f, shift(badge, 0, -.008f), board); lay(k.vaneArt, "ZERO", black, .018f, shift(badge, 0, -.052f), board);
    k.vaneArt.push_back({white, .0015f, [=](V p) { return std::max(std::hypot(p.x - bx, p.z - bz) - .078f, p.z - bz + .036f); }, board});
    disc(k.vaneArt, black, bx, bz, .080f, board); disc(k.vaneArt, white, bx, bz, .092f, board);
    lay(k.rear, "RENAULT", black, .118f, [](V p) { return UV{p.y, flapChord(p)}; }, FLAP_FRONT, 0, 1.0f); lay(k.rear, "RENAULT", black, .102f, [](V p) { return UV{-p.y, flapChord(p) - .012f}; }, FLAP_BACK, 0, 1.04f);
    const Plane oil = sideMark(.735f); lay(k.rear, "CASTROL_T", red, .062f, oil, PLATE); block(k.rear, white, oil, .300f, .098f, 0, PLATE); (void)green;
    lay(k.rear, "LALIGA", white, .028f, shift(sideMark(.640f), .024f), PLATE); k.rear.push_back({white, .0015f, [](V p) { const UV q = sideMark(.640f)(p); return std::abs(std::hypot(q.u + .074f, q.v) - .017f) - .004f; }, PLATE});   // ring and word: place from the footage, wording inferred
     lay(k.frontPlate, "RS", yellow, .050f, flank(.750f, .212f), FOOTPLATE);
    // Original helmet: pale silver so it reads against the black car, a yellow chevron opening to the back with a black edge, black crown ring.
    k.helmet = grey; k.helmetTrim = yellow; k.suit = k.cloth(rgb(0x1A1A1C)); k.suitTrim = k.cloth(rgb(0xE9C800)); k.cuff = k.cloth(rgb(0xE9C800)); k.gloveCloth = rgb(0x232326); k.gloveInk = rgb(0xEFCB00); k.gloveMark = "DIAMOND";
    auto chevron = [](V p) { return std::abs(p.z - .020f) - .020f - .28f * std::max(0.f, .06f - p.x); }; const Gate behind = [](V p, V n) { return p.x < .06f && std::abs(n.y) + std::max(0.f, -n.x) > .3f; };
    k.helmetArt.push_back({black, .0015f, [=](V p) { return std::abs(chevron(p) - .0030f) - .0035f; }, behind}); k.helmetArt.push_back({yellow, .0020f, chevron, behind});
    k.helmetArt.push_back({black, .0015f, [](V p) { return std::abs(std::hypot(p.x + .010f, p.y) - .056f) - .0050f; }, [](V p, V) { return p.z > .06f; }});
    return k;
}

// Papaya with a blue engine-cover blade and wings. 14 and 2 differ in the number and the camera colour.
static Look mclaren(int car) {
    Look k = bare(); k.team = "mc"; k.form.mid = .158f; k.form.eyelets = true; k.form.under = .175f; k.form.waist = .070f; k.form.slim = .045f; k.form.intake = .060f; k.form.tees = 1; k.form.teeZ = .690f; Scene& s = k.pal;
    const int papaya = k.gloss(rgb(0xFF8000), .28f), blue = k.gloss(rgb(0x14289B), .28f), navy = s.mat(rgb(0x1A2140), .34f, 0, PAINT, .7f), black = s.mat({.0105f, .0105f, .0115f}, .34f, 0, PAINT, .7f), white = k.gloss(rgb(0xECECEC), .32f);
    k.body = k.duct = k.plateOut = k.pylon = k.mirror = papaya; k.footplate = k.frontTop = black; k.fin = k.finEdge = blue; k.flap = k.mainTop = blue; k.hoop = k.post = k.leg = k.tray = black; k.accent = papaya;
    if (car == 2) k.tcam = s.mat(rgb(0xD8E11A), .30f, 0, PAINT, .8f);
    const std::string number = car == 2 ? "N2" : "N14";
    auto& C = k.chassis;
    // Small blue number well back on the crown with short dark partner lines ahead of it, as in the footage. Those lines are unreadable there.
    lay(C, number, blue, .102f, nose(-.120f), TOP);
    lay(C, "DELL", navy, .050f, nose(.035f), TOP); lay(C, "HILTON", navy, .030f, nose(.125f), TOP); lay(C, "PETROBRAS", navy, .026f, nose(.200f), TOP); lay(C, "PIRELLI_W", navy, .034f, nose(.275f), TOP);
    lay(C, "MCL", navy, .034f, nose(.430f), TOP); lay(C, "MCL_S", navy, .034f, nose(.430f), TOP);
    lay(C, "MILLE", navy, .031f, flank(-.450f, .562f), SIDE); lay(C, "HILTON", navy, .018f, flank(-1.000f, .548f), SIDE);
    auto& E = k.cover;
    // The blade behind the airbox is blue from its foot up, with a pale number; the cover under it stays papaya.
    static const Line foot{{-2.42f, 1.120f}, {-2.58f, 1.030f}, {-2.80f, .905f}, {-3.05f, .790f}, {-3.30f, .705f}, {-3.62f, .640f}};
    lay(E, number, blue, .160f, flank(-3.130f, .818f), BLADE, -.0035f); lay(E, number, white, .160f, flank(-3.130f, .818f), BLADE, .0035f);      // outlined digits
    E.push_back({blue, .003f, [](V p) { return std::max(-foot.over(warp(p.x), p.z), warp(p.x) + 2.42f); }, [](V p, V) { return std::abs(p.y) < .30f; }});
    const Plane fuel = flank(-2.450f, .715f); lay(E, "PETROBRAS", navy, .040f, shift(fuel, .050f), SPINE); lay(E, "BR", papaya, .026f, shift(fuel, -.210f), SPINE); block(E, navy, shift(fuel, -.210f), .078f, .046f, 0, SPINE);
    lay(E, "RENAULT", navy, .044f, flank(-3.050f, .600f), [](V p, V n) { return std::abs(n.y) > .15f && std::abs(p.y) > .02f && std::abs(p.y) < .34f; }); lay(E, "DELLT", navy, .033f, flank(-2.360f, .315f), POD); lay(E, "SAP", navy, .040f, flank(-2.300f + .5f * ahead, .900f), SPINE);
    k.vane = black; lay(k.vaneArt, "KIMOA", white, .050f, flank(-1.282f, .365f), SIDE);
    // Wing: blue ahead with the maker's name, black behind with the eyewear brand, papaya plates.
    const Plane script = [](V p) { return UV{p.y, flapChord(p)}; }; lay(k.rear, "MCL", white, .088f, script, FLAP_FRONT); lay(k.rear, "MCL_S", papaya, .088f, script, FLAP_FRONT);
    lay(k.rear, "KIMOA", white, .072f, [](V p) { return UV{-p.y + .120f, flapChord(p) - .010f}; }, FLAP_BACK); lay(k.rear, "HILTON", black, .024f, [](V p) { return UV{-p.y - .245f, flapChord(p) - .010f}; }, FLAP_BACK);
    block(k.rear, white, [](V p) { return UV{-p.y - .245f, flapChord(p) - .010f}; }, .135f, .060f, 0, FLAP_BACK); k.rear.push_back({black, .003f, [](V) { return -1.f; }, FLAP_BACK});
    lay(k.rear, "DELL", navy, .044f, sideMark(.735f), PLATE); lay(k.rear, "LOGITECH", navy, .026f, sideMark(.650f), PLATE);
    // Front wing after season photographs of 14 and 2: black main plane and plate edges, a papaya outer panel, blue flaps with broken white
    // and pale-blue dashes that thin out towards the plates. The dashes are laid out by eye.
    const int sky = k.gloss(rgb(0x4FA6E6), .30f);
    auto dash = [](V p, float shift, float w) { const float y = std::abs(p.y), a = (y + .55f * p.x + shift) / .062f, b = (p.x - .30f * y + .4f * shift) / .046f; const float fade = 1 - ss(.36f, .72f, y);
        return std::max({std::abs(a - std::floor(a) - .5f) * .062f - w * fade, std::abs(b - std::floor(b) - .5f) * .046f - .0085f * fade, .22f * (.46f - foilChord(p)), y - .74f}); };
    k.front.push_back({white, .002f, [=](V p) { return dash(p, 0, .017f); }, nullptr}); k.front.push_back({sky, .002f, [=](V p) { return dash(p, .029f, .012f); }, nullptr});
    k.front.push_back({blue, .003f, [](V p) { return .22f * (.44f - foilChord(p)); }, nullptr}); k.front.push_back({black, .003f, [](V) { return -1.f; }, nullptr});
    lay(k.frontPlate, "HILTON", navy, .030f, flank(.690f, .212f), FOOTPLATE);
    k.frontPlate.push_back({papaya, .003f, [](V p) { return std::max({.128f - p.z, .470f - p.x, .5f * (.560f - p.x) + (p.z - .235f)}); }, FOOTPLATE});
    C.push_back({black, .002f, [](V p) { return std::max(std::abs(p.x - .300f) - .038f, chHalf(p.x) + .010f - std::abs(p.y)); }, [](V p, V) { return p.z > .34f && p.z < .45f; }});      // nose camera pods stay black
    for (float at : {-.300f, .300f}) lay(k.halo, "HILTON", white, .022f, [=](V p) { UV q = rail(p); return UV{q.u - at, q.v}; }, HOOP);
    // Original helmet: blue with a papaya wedge rising to the back and a white pinstripe over it.
    k.helmet = blue; k.helmetTrim = papaya; k.suit = k.cloth(rgb(0xE9E9EA)); k.suitTrim = k.cloth(rgb(0xF07A10)); k.cuff = k.cloth(rgb(0x1C2C86)); k.gloveCloth = rgb(0x1C2C86); k.gloveInk = rgb(0xF6F6F6); k.gloveMark = "SWOOSH";
    auto wedge = [](V p) { return std::abs(p.z - .006f) - .010f - .34f * std::max(0.f, .02f - p.x); }; const Gate behind = [](V p, V n) { return p.x < .02f && std::abs(n.y) + std::max(0.f, -n.x) > .3f; };
    k.helmetArt.push_back({white, .0015f, [=](V p) { return std::abs(wedge(p) - .0035f) - .0020f; }, behind}); k.helmetArt.push_back({papaya, .0020f, wedge, behind});
    k.helmetArt.push_back({white, .0015f, [](V p) { return std::abs(std::hypot(p.x + .010f, p.y) - .046f) - .0025f; }, [](V p, V) { return p.z > .06f; }});
    lay(k.suitArt, "DELL", s.mat(rgb(0x1C2C86), .8f, 0, FABRIC, 0, {}, -2), .044f, [](V p) { return UV{reading(p, -1.845f + TORSO_X), p.z - .545f - wheel_mount::lift()}; }, [](V p, V n) { return std::abs(p.y) > .17f && std::abs(n.y) > .45f; });
    k.suitArt.push_back({k.suitTrim, .003f, [](V p) { return std::abs(p.x + 1.640f - TORSO_X) - .034f; }, [](V p, V) { return std::abs(p.y) > .15f; }});
    k.suitArt.push_back({k.cuff, .003f, [](V p) { return std::abs(p.y) - .070f; }, nullptr});
    return k;
}

// Electric blue fading to navy, a red stripe from the front suspension over the pod shoulder, silver bull and lettering. Laid out from
// the race footage and season photographs. 10 and 28 differ in the number and the camera colour (28's is inferred).
static Look toroRosso(int car) {
    Look k = bare(); k.team = "tr"; k.form.mid = .150f; k.form.tip = .150f; k.form.under = .140f; k.form.waist = .095f; k.form.intake = .070f; Scene& s = k.pal;
    const V bright = rgb(0x1826A0), deep = rgb(0x0E1748); auto tone = [&](float t) { return s.mat(mix(bright, deep, t), .24f, .35f, PAINT, 1); };
    const int blue = tone(0), navy = tone(1), red = k.gloss(rgb(0xD3121F), .28f), silver = k.gloss(rgb(0xC9CDD2), .24f, .45f), white = k.gloss(rgb(0xEEEEF0), .30f);
    k.body = k.finEdge = k.duct = k.flap = k.mainTop = k.pylon = k.hoop = k.post = k.leg = k.tray = k.mirror = blue; k.fin = k.plateOut = navy; k.footplate = k.frontTop = red; k.accent = blue;
    k.rim = s.mat({.44f, .44f, .45f}, .30f, .92f, PLAIN, .15f, {}, -2);
    if (car == 10) k.tcam = s.mat(rgb(0xD8E11A), .30f, 0, PAINT, .8f);
    const std::string number = car == 10 ? "N10" : "N28";
    auto& C = k.chassis;
    lay(C, number, red, .115f, nose(-.215f), TOP);                                       // just ahead of the screen, as seen head-on in the footage
    lay(C, "EDIFICE", white, .042f, nose(.110f), TOP); lay(C, "CASIO", white, .020f, nose(.162f), TOP); lay(C, "PIRELLI_W", white, .024f, nose(.225f), TOP);
    lay(C, "HONDA_H", white, .078f, nose(.660f), TOP);
    // Silver flash low on each side of the nose with a fine line over the crown; navy panel between bright edges; navy flanks under the stripe.
    C.push_back({silver, .002f, [](V p) { const float d = chTop(p.x) - p.z; return std::max({std::abs(p.x - .385f + .9f * d) - .060f, .022f - d, d - .115f}); }, nullptr});
    C.push_back({silver, .002f, [](V p) { return std::max(std::abs(p.x - .385f - .25f * std::max(0.f, .085f - std::abs(p.y))) - .0035f, chTop(p.x) - p.z - .030f); }, nullptr});
    C.push_back({navy, .003f, [](V p) { return std::max({std::abs(p.y) - (chHalf(p.x) - .040f), p.x - .960f, lerp(chLow(p.x), chTop(p.x), .55f) - p.z}); }, nullptr});
    static const Line belt{{-.05f, .518f}, {-.45f, .552f}, {-.95f, .574f}, {-1.60f, .586f}}, beltT{{-.05f, 0}, {-.30f, .026f}, {-.70f, .040f}, {-1.60f, .046f}};
    C.push_back({red, .003f, [](V p) { return std::max({std::abs(belt.over(p.x, p.z)) - beltT(p.x), p.x + .05f, .045f - std::abs(p.y)}); }, nullptr});
    C.push_back({navy, .003f, [](V p) { return std::max(belt.over(p.x, p.z), p.x + .02f); }, nullptr});
    auto& E = k.cover; const float air = .5f * ahead;
    // The bull charging forward along the cover, all silver.
    const Plane charge = [=](V p) { return UV{p.x + 2.690f - air, p.z - .800f}; };
    lay(E, "BULL", silver, .330f, charge, [](V p, V n) { return std::abs(n.y) > .03f && std::abs(p.y) < .34f && std::abs(p.y) > .0008f; }, 0, 1.30f);
    lay(E, number, red, .130f, flank(-3.370f, .822f), BLADE);
    // Red stripe along the pod shoulder with the engine maker's name; it stops short of the storage brand behind it.
    static const Line ride{{-1.55f, .586f}, {-1.95f, .584f}, {-2.40f, .560f}, {-2.95f, .495f}, {-3.60f, .420f}};
    const Gate brow = [](V p, V n) { return std::abs(n.y) + n.z > .45f && std::abs(p.y) > .02f; };
    // Lettering on the rounded shoulder is measured up its slope, .10 m inside the widest point.
    auto brim = [](V p) { static const Line in{{-2.20f, .655f}, {-2.40f, .645f}, {-2.60f, .605f}, {-2.80f, .545f}, {-3.00f, .455f}, {-3.30f, .330f}}, up{{-2.20f, .585f}, {-2.40f, .570f}, {-2.60f, .555f}, {-2.80f, .530f}, {-3.00f, .500f}, {-3.30f, .455f}}; return .80f * (in(p.x) - std::abs(p.y)) + .60f * (p.z - up(p.x)); };
    lay(E, "HONDA", white, .046f, [=](V p) { return UV{reading(p, -2.560f), brim(p)}; }, brow);
    lay(E, "ACRONIS", silver, .052f, [=](V p) { return UV{reading(p, -3.020f), brim(p)}; }, brow);
    lay(E, "REDBULL", silver, .185f, flank(-2.230f, .385f), POD);
    E.push_back({red, .003f, [](V p) { return std::max({std::abs(ride.over(p.x, p.z)) - .050f, -2.825f - p.x, .10f - std::abs(p.y)}); }, nullptr});
    // Bright at the airbox and inlets, navy towards the tail and along the sill: ten close tones, so no edge shows.
    E.push_back({navy, .003f, [](V p) { return p.z - .235f; }, nullptr});
    for (int i = 10; i > 0; i--) { const int m = i == 10 ? navy : tone(float(i) / 10); const float x = -2.350f - .070f * float(i); E.push_back({m, .004f, [=](V p) { return p.x - x - .35f * (p.z - .60f); }, nullptr}); }
    k.vane = blue; lay(k.vaneArt, "EDIFICE", white, .080f, flank(-1.262f, .260f), SIDE);
    const Plane script = [](V p) { return UV{p.y, flapChord(p)}; }; lay(k.rear, "REDBULL", silver, .118f, script, FLAP_FRONT, 0, 1.22f); lay(k.rear, "REDBULL", silver, .100f, [](V p) { return UV{-p.y, flapChord(p) - .010f}; }, FLAP_BACK, 0, 1.22f);
    // Endplates: red below and behind a slanted silver edge, navy at the louvres.
    auto slant = [](V p) { return p.z - .790f - .75f * (plateMid(p.z) - p.x); };
    lay(k.rear, "COLA", white, .064f, sideMark(.690f), PLATE); k.rear.push_back({silver, .002f, [=](V p) { return std::max(std::abs(slant(p) * .8f) - .004f, .585f - p.z); }, PLATE}); k.rear.push_back({red, .003f, [=](V p) { return std::max(slant(p) * .8f, .585f - p.z); }, PLATE});
    lay(k.frontPlate, "REDBULL", white, .070f, flank(.750f, .212f), FOOTPLATE);
    // Front wing: red centre section and leading edge inboard, silver inner tips, blue elements.
    k.front.push_back({red, .003f, [](V p) { return std::max((foilChord(p) - .150f) * .3f, std::abs(p.y) - .560f); }, nullptr});
    k.front.push_back({silver, .002f, [](V p) { return std::max({std::abs(std::abs(p.y) - .690f - .25f * (.60f - p.x)) - .010f, (.40f - foilChord(p)) * .3f}); }, nullptr}); k.front.push_back({blue, .003f, [](V) { return -1.f; }, nullptr});
    for (float at : {-.280f, .280f}) lay(k.halo, "HONDA", white, .022f, [=](V p) { UV q = rail(p); return UV{q.u - at, q.v}; }, HOOP);
    // Original helmet: silver over blue with a red ring.
    k.helmet = silver; k.helmetTrim = red; k.suit = k.cloth(rgb(0x1B2A78)); k.suitTrim = k.cloth(rgb(0xC01624)); k.cuff = k.cloth(rgb(0x1B2A78)); k.gloveCloth = rgb(0x1B2A78); k.gloveInk = rgb(0xE8E9EC); k.gloveMark = "HONDA";
    k.helmetArt.push_back({red, .0015f, [](V p) { return std::abs(p.z + .008f + .20f * p.x) - .0070f; }, nullptr}); k.helmetArt.push_back({blue, .0020f, [](V p) { return p.z + .008f + .20f * p.x; }, nullptr});
    k.helmetArt.push_back({red, .0015f, [](V p) { return std::abs(std::hypot(p.x + .010f, p.y) - .050f) - .0040f; }, [](V p, V) { return p.z > .06f; }});
    k.suitArt.push_back({k.suitTrim, .003f, [](V p) { return std::abs(std::abs(p.y) - .115f) - .022f; }, nullptr});
    return k;
}

// Pale grey over black with a red nose, red pod lettering and a black blade behind the airbox. Laid out from the race footage and season
// photographs. 20 and 8 differ in the number and the camera colour.
static Look haas(int car) {
    Look k = bare(); k.team = "ha"; k.form.mid = .150f; k.form.eyelets = true; k.form.under = .165f; k.form.waist = .090f; Scene& s = k.pal;
    const int pale = k.gloss(rgb(0xCDCFD1), .29f, .08f), black = s.mat({.0110f, .0110f, .0120f}, .34f, 0, PAINT, .7f), slate = k.gloss(rgb(0x3A3D42), .30f, .15f), red = k.gloss(rgb(0xD0101C), .28f), white = k.gloss(rgb(0xEEEEEE), .30f), ink = s.mat(rgb(0x1C1D20), .36f, 0, PAINT, .7f);
    k.body = pale; k.fin = k.finEdge = k.flap = k.mainTop = k.plateOut = k.footplate = k.frontTop = k.pylon = k.hoop = k.post = k.leg = k.tray = k.mirror = k.duct = k.accent = black;
    k.rim = s.mat({.115f, .102f, .086f}, .34f, .85f, PLAIN, .15f, {}, -2);
    if (car == 20) k.tcam = s.mat(rgb(0xD8E11A), .30f, 0, PAINT, .8f);
    const std::string number = car == 20 ? "N20" : "N8";
    auto& C = k.chassis;
    // Slate nose panel framed in white, red outside it narrowing towards the screen, red tip with a small emblem; pale flanks over black.
    lay(C, number, white, .115f, nose(.110f), TOP); lay(C, "HAAS_A", white, .0155f, nose(.198f), TOP); lay(C, "JACK", white, .0140f, nose(.258f), TOP); lay(C, "PIRELLI_W", white, .026f, nose(.330f), TOP);
    lay(C, "HAAS_O", white, .058f, nose(.755f), TOP);
    auto frame = [](V p) { const float w = chHalf(p.x) - .036f, y = std::abs(p.y), e = p.x - .430f; return std::max({e > 0 ? std::hypot(y, e * w / .120f) - w : y - w, -.520f - p.x, lerp(chLow(p.x), chTop(p.x), .60f) - p.z}); };
    C.push_back({slate, .003f, frame, nullptr}); C.push_back({white, .002f, [=](V p) { return frame(p) - .010f; }, nullptr});
    C.push_back({red, .003f, [](V p) { return std::min(.565f - p.x, std::max(chTop(p.x) - p.z - .085f * sat((p.x + .56f) / .75f), -.56f - p.x)); }, nullptr});
    lay(C, "MILLE", ink, .024f, flank(-.800f, .535f), SIDE); lay(C, "HAAS_I", red, .034f, nose(-.640f), TOP);
    C.push_back({black, .003f, [](V p) { return p.z - lerp(chLow(p.x), chTop(p.x), .26f); }, nullptr});
    auto& E = k.cover; const float air = .5f * ahead;
    lay(E, number, white, .128f, flank(-3.330f, .830f), BLADE);
    // Black blade from behind the airbox, falling to the tail.
    static const Line foot{{-2.38f, 1.120f}, {-2.52f, 1.035f}, {-2.78f, .930f}, {-3.05f, .800f}, {-3.30f, .705f}, {-3.62f, .630f}};
    E.push_back({black, .003f, [](V p) { return std::max({-foot.over(warp(p.x), p.z), warp(p.x) + 2.38f, std::abs(p.y) - .28f}); }, nullptr});
    lay(E, "HAASCNC", ink, .040f, flank(-2.690f + air, .735f), SPINE); lay(E, "HAAS_O", red, .050f, [=](V p) { return UV{reading(p, -2.690f + air) + .245f, p.z - .735f}; }, SPINE);
    // Large red name across the split between the pale pod and the black sill, which climbs towards the tail.
    static const Line sill{{-1.55f, .300f}, {-1.95f, .315f}, {-2.35f, .360f}, {-2.75f, .425f}, {-3.20f, .470f}, {-3.70f, .480f}};
    lay(E, "HAAS_I", red, .200f, podside(-2.230f, .405f, .10f), [](V p, V n) { return std::abs(p.y) > .30f && (std::abs(n.y) > .30f || n.z > .30f); }, 0, .92f);
    E.push_back({black, .003f, [](V p) { return sill.over(p.x, p.z); }, nullptr});
    k.vane = black;
    const Plane script = [](V p) { return UV{p.y, flapChord(p)}; }; lay(k.rear, "HAAS_I", white, .112f, script, FLAP_FRONT, 0, 1.30f); lay(k.rear, "HAAS_I", white, .096f, [](V p) { return UV{-p.y, flapChord(p) - .010f}; }, FLAP_BACK, 0, 1.30f);
    // Endplates: red below and behind a slanted edge, black at the louvres. Front plates carry a red label.
    k.rear.push_back({red, .003f, [](V p) { return std::max((p.z - .790f - .75f * (plateMid(p.z) - p.x)) * .8f, .585f - p.z); }, PLATE});
    const Plane label = flank(.750f, .212f); lay(k.frontPlate, "HAAS_A", white, .024f, label, FOOTPLATE); block(k.frontPlate, red, label, .310f, .076f, 0, FOOTPLATE);
    k.front.push_back({black, .003f, [](V) { return -1.f; }, nullptr});
    for (float at : {-.260f, .260f}) lay(k.halo, "HAASCNC", white, .024f, [=](V p) { UV q = rail(p); return UV{q.u - at, q.v}; }, HOOP);
    // Original helmet: red with a black crown cap and a white seam.
    k.helmet = red; k.helmetTrim = black; k.suit = k.cloth(rgb(0xD5D6D8)); k.suitTrim = k.cloth(rgb(0x1A1A1C)); k.cuff = k.cloth(rgb(0xB8141E)); k.gloveCloth = rgb(0x1D1D20); k.gloveInk = rgb(0xF0F0F0); k.gloveMark = "HAAS_O";
    auto cap = [](V p) { return .058f - .25f * p.x - p.z; }; k.helmetArt.push_back({white, .0015f, [=](V p) { return std::abs(cap(p)) - .0032f; }, nullptr}); k.helmetArt.push_back({black, .0020f, cap, nullptr});
    k.suitArt.push_back({k.suitTrim, .003f, [](V p) { return .150f - std::abs(p.y); }, nullptr});
    return k;
}

// Red throughout, white behind the cover with the number, black sill. 5 and 7 differ in the number and the camera colour.
static Look ferrari(int car) {
    Look k = bare(); k.team = "sf"; Scene& s = k.pal;
    const int red = k.gloss(rgb(0xC4141C), .26f), white = k.gloss(rgb(0xEDEDED), .28f), black = s.mat({.011f, .011f, .012f}, .34f, 0, PAINT, .7f), yellow = k.gloss(rgb(0xF6C400), .30f), green = k.gloss(rgb(0x0B8A45), .30f), brown = k.gloss(rgb(0x3B2314), .32f);
    k.body = k.fin = k.finEdge = k.duct = k.mainTop = k.flap = k.plateOut = k.frontTop = k.pylon = k.hoop = k.post = k.leg = k.tray = k.mirror = k.footplate = red; k.accent = white; k.front.push_back({red, .003f, [](V) { return -1.f; }, nullptr});
    if (car == 7) k.tcam = s.mat(rgb(0xD8E11A), .30f, 0, PAINT, .8f);
    const std::string number = car == 7 ? "N7" : "N5";
    const auto shell = [&](vector<Layer>& L, float h, const Plane& at, const Gate& g) { lay(L, "SHELL_Y", yellow, h, at, g); lay(L, "SHELL_R", red, h, at, g); lay(L, "SHELL_W", white, h, at, g); };
    const auto shield = [&](vector<Layer>& L, float h, const Plane& at, const Gate& g) { lay(L, "SF_K", black, h, at, g); lay(L, "SF_G", green, h, at, g); lay(L, "SF_R", red, h, at, g); lay(L, "SF_Y", yellow, h, at, g); };
    auto& C = k.chassis;
    lay(C, number, black, .110f, nose(.020f), TOP);
    C.push_back({white, .003f, [](V p) { return std::max(std::abs(p.x - .020f) - .078f, std::abs(p.y) - .120f - .45f * (.098f - p.x) * .5f); }, TOP});                                     // trapezoid, wider towards the screen
    shell(C, .115f, nose(.200f), TOP); lay(C, "AMD", white, .036f, nose(.325f), TOP); lay(C, "KASPERSKY", white, .036f, nose(.400f), TOP); lay(C, "PIRELLI_T", yellow, .038f, nose(.475f), TOP); lay(C, "MAHLE", white, .036f, nose(.555f), TOP); shield(C, .080f, nose(.700f), TOP);
    shield(C, .110f, flank(-.780f, .505f), SIDE);
    auto& E = k.cover;
    lay(E, "HUBLOT", white, .046f, flank(-2.190f, .712f), SPINE); lay(E, "RAYBAN", white, .265f, flank(-2.790f, .400f), POD);
    for (auto& e : {std::make_pair("UPS_T", yellow), std::make_pair("UPS_B", brown), std::make_pair("UPS_G", yellow)}) lay(E, e.first, e.second, .200f, flank(-2.330f, .395f), POD);
    shell(E, .275f, flank(-1.960f, .395f), POD);
    lay(E, number, black, .135f, flank(-3.415f, .812f), BLADE);
    static const Line tail{{-2.60f, 1.120f}, {-2.80f, 1.030f}, {-3.05f, .880f}, {-3.30f, .720f}, {-3.55f, .560f}};    // white behind this line, green and red stripes along it
    auto edge = [](V p) { return tail.over(warp(p.x), p.z) * .86f; };
    E.push_back({green, .003f, [=](V p) { return std::max(std::abs(edge(p) - .030f) - .009f, warp(p.x) + 2.60f); }, BLADE}); E.push_back({red, .003f, [=](V p) { return std::max(std::abs(edge(p) - .052f) - .009f, warp(p.x) + 2.60f); }, BLADE});
    E.push_back({white, .004f, [=](V p) { return std::max(-edge(p), warp(p.x) + 2.60f); }, BLADE});
    lay(E, "SILL", white, .030f, flank(-2.300f, .165f), POD); E.push_back({black, .003f, [](V p) { return p.z - .195f; }, [](V p, V) { return std::abs(p.y) > .30f; }});
    k.vane = black; lay(k.vaneArt, "LENOVO", white, .036f, flank(-1.262f, .235f), SIDE); k.vaneArt.push_back({red, .003f, [](V p) { return p.x + 1.080f; }, nullptr});      // the big sidepod vane is red, the boards ahead of it black
    lay(k.rear, "MAHLE", white, .060f, sideMark(.668f), PLATE); lay(k.frontPlate, "LENOVO", white, .040f, flank(.750f, .212f), FOOTPLATE);
    shield(k.halo, .046f, [](V p) { UV q = rail(p); return UV{-q.u, -q.v}; }, HOOP); for (float at : {-.330f, .330f}) lay(k.halo, at < 0 ? "KASPERSKY" : "WEICHAI", white, .028f, [=](V p) { UV q = rail(p); return UV{q.u - at, q.v}; }, HOOP);
    // Original helmet: white over red with a thin black spine.
    k.helmet = white; k.helmetTrim = black; k.suit = k.cloth(rgb(0xB3141B)); k.suitTrim = k.cloth(rgb(0xE6E6E6)); k.cuff = k.cloth(rgb(0xB3141B)); k.gloveCloth = rgb(0xB3141B); k.gloveInk = rgb(0xF0F0F0); k.gloveMark = "HORSE";
    k.helmetArt.push_back({black, .0015f, [](V p) { return std::abs(p.y) - .006f; }, [](V p, V) { return p.z > .05f; }});
    k.helmetArt.push_back({red, .0020f, [](V p) { return p.z + .012f + .18f * p.x + .035f * std::sin(p.x * 22); }, nullptr});
    return k;
}

// The other Mercedes. Bodywork, wings, wheels, cabin and team kit are the hero car's own, so only what differs is listed here.
static Look mercedes() {
    Look k = bare(); k.team = "me"; Scene& s = k.pal;
    const int blue = k.gloss(rgb(0x2E9BDC), .26f), graphite = k.gloss(rgb(0x20262B), .22f, .35f), silver = k.gloss(rgb(0xB9C0C4), .24f, .6f), teal = k.gloss(rgb(0x0B8C80), .24f, .2f);
    k.tcam = s.mat(rgb(0xD8E11A), .30f, 0, PAINT, .8f);
    lay(k.cover, "N77", blue, .200f, flank(-3.150f, .712f), [](V p, V n) { return std::abs(n.y) > .35f && std::abs(p.y) < .34f; });
    lay(k.chassis, "N77", blue, .115f, [](V p) { return UV{p.y, -(p.x + .742f)}; }, TOP);                      // behind the body map's lettering, either side of the halo post
    // An original helmet: graphite, a silver band rising to the back, a teal ring on the crown.
    k.helmet = graphite; k.helmetTrim = teal; auto band = [](V p) { return std::abs(p.z - .012f + .30f * p.x) - .021f; };
    k.helmetArt.push_back({teal, .0015f, [](V p) { return std::abs(std::hypot(p.x + .010f, p.y) - .060f) - .0045f; }, [](V p, V) { return p.z > .06f; }});
    k.helmetArt.push_back({teal, .0015f, [=](V p) { return std::abs(band(p) - .0045f) - .0020f; }, [](V p, V n) { return p.x < .075f && std::abs(n.y) + std::max(0.f, -n.x) > .3f; }});
    k.helmetArt.push_back({silver, .0020f, band, [](V p, V n) { return p.x < .075f && std::abs(n.y) + std::max(0.f, -n.x) > .3f; }});
    return k;
}
// bh_field.h carries two more teams, cars 9 and 18. Its first include (top of the file) brings the outlines, this one the liveries.
#if __has_include("bh_field.h")
#define BH_FIELD_LOOKS
#include "bh_field.h"
#define BH_FIELD 1
// Car 35 is the second Williams: the same paint with its own number and the yellow camera pod of a team's second car. williams() lays a number first on the
// nose and first on the cover; each is checked against the known 18 before it is replaced, so a change there throws instead of leaving the wrong number on.
static Look williams35() {
    Look k = williams();
    const auto renumber = [](vector<Layer>& L, float h, const Plane& at, const Gate& gate) {
        if (L.empty()) throw std::runtime_error("rival: williams() lays no number");
        vector<Layer> was, now; lay(was, "F_N18", L[0].mat, h, at, gate); lay(now, "N35", L[0].mat, h, at, gate);
        for (int i = 0; i < 4000; i++) { const V p{-3.60f + .06f * (i % 80), .02f, .40f + .012f * (i / 80)}, q{p.x, .012f * (i % 9) - .048f, p.z}; if (L[0].f(p) != was[0].f(p) || L[0].f(q) != was[0].f(q)) throw std::runtime_error("rival: williams() no longer lays its number first"); }
        L[0] = now[0]; };
    renumber(k.chassis, .094f, nose(-.030f), TOP); renumber(k.cover, .125f, flank(-3.330f, .830f), BLADE);
    k.tcam = k.pal.mat(rgb(0xD8E11A), .30f, 0, PAINT, .8f);
    return k;
}
#else
#define BH_FIELD 0
#endif
static Look look(int car) { switch (car) {
#if BH_FIELD
    case 9: return sauber(); case 18: return williams(); case 35: return williams35();
#endif
    case 11: case 31: return forceIndia(car); case 3: case 33: return redBull(car); case 5: case 7: return ferrari(car); case 27: case 55: return renault(car); case 14: case 2: return mclaren(car); case 10: case 28: return toroRosso(car); case 20: case 8: return haas(car); default: break; } throw std::logic_error("rival: no livery"); }

// Sorts aero()'s triangles into the areas this file paints, by the part each one is tagged with in aero_parts.h. Positions only limit how far the paint runs on a part.
enum Area : unsigned char { ELSEWHERE, DROPPED, FLAP_SKIN, FLAP_TRIM, MAIN_TOP, END_PLATE, FRONT_TOP, FRONT_SIDE, VANE };
static vector<unsigned char> measureWings(const Scene& a) {
    namespace P = aero_parts;
    vector<unsigned char> area(a.tris.size(), ELSEWHERE); size_t face = 0, back = 0, top = 0, plate = 0, front = 0, vane = 0;
    const P::Panel flap = P::rearFlap(); WingFrame& w = wings; w.out = unit(flap.n); w.along = unit(flap.te - flap.le);
    if (std::abs(dot(w.out, w.along)) > .01f) throw std::runtime_error("rival: aero_parts::rearFlap() is not a flat panel");
    float lo = 99, hi = -99;
    for (size_t i = 0; i < a.tris.size(); i++) { if (P::of(i) != P::REAR_FLAP) continue; const Tri& t = a.tris[i]; const float d = dot(unit(t.a.n + t.b.n + t.c.n), w.out);
        area[i] = d > 0 ? FLAP_SKIN : FLAP_TRIM; if (d < -.6f) back++; if (d < .6f) continue; face++;
        for (const Vert* v : {&t.a, &t.b, &t.c}) if (std::abs(v->p.y) > .15f && std::abs(v->p.y) < .44f) { const float s = dot(v->p - flap.le, w.along); lo = std::min(lo, s); hi = std::max(hi, s); } }
    if (face < 500 || hi - lo < .08f || hi - lo > .30f) throw std::runtime_error("rival: the upper face of the rear flap is missing from aero()");
    if (back < 500) throw std::runtime_error("rival: the back of the rear flap is missing from aero()");
    w.le = flap.le + w.along * lo; w.chord = hi - lo; w.plate.open(.26f, .90f); w.front.open(.24f, .80f);
    for (size_t i = 0; i < a.tris.size(); i++) { const P::Part p = P::of(i); const Tri& t = a.tris[i]; if (area[i] || a.mats[size_t(t.mat)].finish == STEEL) continue;
        const V c = centre(t), n = unit(t.a.n + t.b.n + t.c.n); const float y = std::abs(c.y), ahead_ = c.x - w.le.x; const bool outward = n.y * c.y > 0;
        if (p == P::OVERLAY) area[i] = DROPPED;                                                          // the hero car's lettering, stripes and films; the panel beneath is painted instead
        else if (p == P::REAR_PLATE) { if (outward && std::abs(n.y) > .5f && c.z > (ahead_ < .06f ? .190f : .262f) && (y > .455f || c.z < .60f)) { area[i] = END_PLATE; plate++; } }
        else if (p == P::BARGEBOARD) { if (outward && std::abs(n.y) > .5f) { area[i] = VANE; vane++; } }
        else if (p == P::REAR_MAIN) { if (n.z > .25f) { area[i] = MAIN_TOP; top++; } }
        else if (p == P::FRONT_PLATE && std::abs(n.y) > .55f) { if (outward) { area[i] = FRONT_SIDE; front++; } }
        else if ((p == P::FRONT_MAIN || p == P::FRONT_FLAP || ((p == P::OTHER || p == P::FRONT_PLATE) && c.x > .43f)) && y > .24f && y < .86f && n.z > .1f) { area[i] = FRONT_TOP; front++; }
        for (const Vert* v : {&t.a, &t.b, &t.c}) { if (area[i] == END_PLATE) w.plate.add(v->p.z, v->p.x); else if (area[i] == FRONT_TOP && (p == P::FRONT_MAIN || p == P::FRONT_FLAP)) w.front.add(std::abs(v->p.y), v->p.x); } }
    if (top < 500 || plate < 500 || front < 2000 || vane < 2000) throw std::runtime_error("rival: aero() no longer has the rear main plane, endplates, front wing or bargeboards");
    w.plate.close("rear endplates"); w.front.close("front wing"); return area;
}
// Parts of the donor body that belong to its own team: raised lettering, and the pair of small capped fins on the cockpit shoulders.
// The fins stand in the skin and are untextured, unlike the skin itself, so dropping them leaves no hole.
static bool shoulderFin(const Mat& q, const Tri& t) {
    if (q.tex >= 0 || !painted(q)) return false;
    for (V p : {t.a.p, t.b.p, t.c.p}) if (p.x > -.980f || p.x < -1.095f || std::abs(p.y) < .290f || std::abs(p.y) > .340f || p.z < .540f || p.z > .760f) return false;
    return true;
}
static Store build(int car) {
    Store o; const Pose rest{};
    Scene d; body(d, rest);                                                      // read first: the paint follows its profile
    d.tris.erase(std::remove_if(d.tris.begin(), d.tris.end(), [&](const Tri& t) { const Mat& q = d.mats[size_t(t.mat)]; return bh::raisedPaint(q) || shoulderFin(q, t); }), d.tris.end());
    vector<int> map(d.mats.size(), -1); vector<char> tub(d.mats.size(), 0), shell(d.mats.size(), 0); int seen = 0;
    // Textured materials are found by map name (monocoque; everything else is engine cover or airbox) and lose their maps.
    for (size_t i = 0; i < d.mats.size(); i++) if (d.mats[i].tex >= 0) (d.textures[size_t(d.mats[i].tex)].find("monocoque") != std::string::npos ? (seen |= 1, tub) : (seen |= 2, shell))[i] = 1;
    if (seen != 3) throw std::runtime_error("rival: body() no longer exposes its monocoque and cover maps");
    // The donor's centreline fin: a small untextured paint that lives only on the spine, or thin triangles in a shared one.
    vector<char> finMat(d.mats.size(), 0);
    { vector<V> lo(d.mats.size(), V{9, 9, 9}), hi(d.mats.size(), V{-9, 0, -9}); for (auto& t : d.tris) for (V p : {t.a.p, t.b.p, t.c.p}) { V &a = lo[size_t(t.mat)], &b = hi[size_t(t.mat)]; a.z = std::min(a.z, p.z); b.z = std::max(b.z, p.z); b.x = std::max(b.x, p.x); b.y = std::max(b.y, std::abs(p.y)); }
      for (size_t i = 0; i < d.mats.size(); i++) finMat[i] = d.mats[i].tex < 0 && d.mats[i].finish == PAINT && hi[i].y < .06f && hi[i].x < -1.7f && lo[i].z > .5f && hi[i].z < 1.1f && hi[i].z > 0; }
    auto fin = [&](const Tri& t) { if (finMat[size_t(t.mat)]) return true; V c = centre(t); return std::max({std::abs(t.a.p.y), std::abs(t.b.p.y), std::abs(t.c.p.y)}) < .0036f && c.x < -2.2f && c.z > .55f
        && (std::abs(t.a.n.y + t.b.n.y + t.c.n.y) > 2.1f || (!shell[size_t(t.mat)] && d.mats[size_t(t.mat)].finish == PAINT)); };
    survey(d.tris, [&](const Tri& t) { return fin(t) ? 0 : tub[size_t(t.mat)] ? 1 : shell[size_t(t.mat)] ? 2 : 0; });
    Scene k; cockpit(k, rest);
    if (cockpit_parts::fixed().empty() || k.tris.size() < cockpit_parts::fixed().size()) throw std::runtime_error("rival: cockpit() does not match cockpit_parts.h");
    rail.fit(cockpit_parts::haloLine());
    Look m = look(car); knit(m); form = m.form; broaden(); o.mats = m.pal.mats; o.rim = m.rim;
    Scene out; out.mats = o.mats;
    const Sink keep = [&](const Pt& a, const Pt& b, const Pt& c, int q) { V n = cross(b.v.p - a.v.p, c.v.p - a.v.p); if (dot(n, n) > 1e-22f) out.smooth(a.v, b.v, c.v, q); };
    // ---- bodywork
    for (size_t i = 0; i < d.mats.size(); i++) { const Mat q = d.mats[i]; if (painted(q)) continue;
        if (m.tcam >= 0 && q.finish == PAINT && std::abs(q.coat - .8f) < .01f && std::abs(q.color.x - .013f) < .001f) { map[i] = m.tcam; continue; }
        out.mats.push_back(unlit(q)); map[i] = int(out.mats.size()) - 1; }
    vector<float> ridge(400, 0.f); auto bin = [](float x) { return std::clamp(int((-2.2f - x) / .005f), 0, 399); };
    for (auto& t : d.tris) if (shell[size_t(t.mat)] && !fin(t)) for (auto* v : {&t.a, &t.b, &t.c}) if (std::abs(v->p.y) < .012f && v->p.x < -2.2f) ridge[bin(v->p.x)] = std::max(ridge[bin(v->p.x)], v->p.z);
    for (int i = 1; i < 400; i++) if (ridge[i] < .3f) ridge[i] = ridge[i - 1];
    for (int i = 398; i >= 0; i--) if (ridge[i] < .3f) ridge[i] = ridge[i + 1];
    auto spine = [&](float x) { float q = std::clamp((-2.2f - x) / .005f - .5f, 0.f, 398.f); int i = int(q); return lerp(ridge[i], ridge[i + 1], q - i); };
    for (auto& t : d.tris) {
        if (fin(t)) continue;                                                 // replaced by this car's own engine-cover blade
        Tri w{shape(t.a), shape(t.b), shape(t.c), t.mat};
        if (map[size_t(t.mat)] >= 0) { w.mat = map[size_t(t.mat)]; out.tris.push_back(w); continue; }
        cut(w, tub[size_t(t.mat)] || (!shell[size_t(t.mat)] && centre(t).x > -1.6f) ? m.chassis : m.cover, m.body, keep);
    }
    Scene skin; skin.mats = o.mats; buildParts(out, m, spine, skin);
    for (auto& t : skin.tris) cut(t, centre(t).x > 0 ? m.chassis : m.cover, m.body, keep);
    d = Scene();
    // ---- aero: remembered as pieces of the live triangles so the DRS flap still moves
    static const vector<Layer> plain;
    const float SPAN = .635f; Scene a; aero(a, rest); o.aeroTris = a.tris.size(); const vector<unsigned char> area = measureWings(a);
    const vector<Layer> inner{{m.frontTop, .003f, [=](V p) { const float y = std::abs(p.y); return std::min(y - SPAN, std::max(.4f * (foilChord(p) - .05f), y - .835f)); }, nullptr}}, pylon{{m.pylon, .003f, [](V p) { return .190f - p.z; }, nullptr}};
    for (size_t i = 0; i < a.tris.size(); i++) {
        const Tri& t = a.tris[i]; const Mat& q = a.mats[size_t(t.mat)]; V c = centre(t), n = unit(t.a.n + t.b.n + t.c.n); float y = std::abs(c.y);
        const vector<Layer>* L = &plain; int base = q.finish == STEEL ? (q.color.x < .1f ? m.dark : m.metal) : q.rough > .5f ? m.satin : q.finish == CARBON && q.rough > .3f ? m.satin : m.carbon;
        const int w = area[i];
        if (w == DROPPED) continue;
        const bool structural = q.finish == STEEL;
        if (w == END_PLATE) { L = &m.rear; base = m.plateOut; }
        else if (w == FLAP_SKIN || w == FLAP_TRIM) { L = &m.rear; base = m.flap; }
        else if (w == MAIN_TOP) base = m.mainTop;
        else if (w == VANE) { if (m.vane >= 0) { L = &m.vaneArt; base = m.vane; } }
        else if (w == FRONT_SIDE) { L = &m.frontPlate; base = m.footplate; }
        else if (w == FRONT_TOP) L = m.front.empty() ? &inner : &m.front;
        else if (!structural && c.x > .60f && y <= .24f && n.z > .1f) base = m.frontTop;
        else if (!structural && c.x > .28f && y > .035f && y < .11f && c.z > .17f) L = &pylon;
        cut(t, *L, base, [&](const Pt& p, const Pt& r, const Pt& w, int g) { o.wing.push_back({int(i), p.b, r.b, w.b, g}); });
    }
    a = Scene();
    // ---- cabin: halo and mirror shells never move, so they are painted once here in the cockpit's own frame
    o.cockpitMat.assign(k.tris.size(), KEEP); size_t hoopTris = 0, shells = 0;
    { Scene lid; lid.mats = o.mats; const Sink put = [&](const Pt& p, const Pt& r, const Pt& w, int g) { lid.smooth(p.v, r.v, w.v, g); };
      using namespace cockpit_parts;
      for (size_t i = 0; i < k.tris.size(); i++) { const Tri& t = k.tris[i]; const Mat& q = k.mats[size_t(t.mat)]; int& g = o.cockpitMat[i];
        switch (cockpit_parts::of(i)) {
            case OWN_PRINT: g = SKIP; break;                                                             // the hero car's own lettering
            case MIRROR_MOUNT: g = SKIP; break;                                                          // replaced by the sidepod struts in buildParts()
            case HALO_HOOP: g = SKIP; hoopTris++; cut(t, m.halo, m.hoop, put); break;
            case HALO_POST: g = m.post; break;
            case HALO_REAR_LEG: g = m.leg; break;
            case HALO_FITTING: if (tealish(q) || q.finish == CARBON) { g = SKIP; cut(t, m.halo, m.hoop, put); }      // accent line and flow fence take the hoop's colours
                else if (centre(t).x < -2.18f && centre(t).z < .642f && q.finish == STEEL) g = m.leg;                  // rear foot plates and their screws, painted over
                else if (centre(t).x > -1.60f && (q.finish == PAINT || q.finish == RUBBER)) g = SKIP;                // the hero car's black bands and their joints round the front; the hoop and its artwork are underneath
                break;
            case MIRROR_SHELL: g = SKIP; shells++; cut(t, m.mirrorArt, m.mirror, put); break;
            case MIRROR_TRIM: if (painted(q)) { g = SKIP; cut(t, m.mirrorArt, m.mirror, put); } break;
            case MIRROR_GLASS: break;
            default: if (painted(q)) g = tealish(q) ? m.accent : m.tray; } }
      if (hoopTris < 500 || shells < 500) throw std::runtime_error("rival: cockpit_parts.h marks no halo hoop or mirror shell");
      o.cabin = std::move(lid.tris); }
    k = Scene();
    // ---- driver: helmet shell and overalls are painted at rest and kept as pieces of the live triangles, so the artwork moves with them
    Scene g; pilot(g, rest); o.kitTris = g.tris.size(); o.kitMat.assign(g.tris.size(), KEEP); size_t shellTris = 0, clothTris = 0;
    for (size_t i = 0; i < g.tris.size(); i++) { const Tri& t = g.tris[i]; const Mat& q = g.mats[size_t(t.mat)]; const V c = centre(t); int& r = o.kitMat[i];
        const Sink piece = [&](const Pt& p, const Pt& u, const Pt& w, int e) { o.kit.push_back({int(i), p.b, u.b, w.b, e}); };
        if (q.tex >= 0) { r = SKIP; Tri h = t; for (Vert* v : {&h.a, &h.b, &h.c}) v->p = V{v->uv.u * SHEET, v->uv.v * SHEET, 0};
            cut(h, m.gloveArt, m.suit, [&](const Pt& p, const Pt& u, const Pt& w, int e) { o.glove.push_back({int(i), p.b, u.b, w.b, e}); }); }
        else if (q.finish == PAINT && onHelmet(c)) { Tri h = t; for (Vert* v : {&h.a, &h.b, &h.c}) { v->p = helmetLocal(v->p); v->n = helmetAxes(v->n); } r = SKIP; shellTris++; cut(h, m.helmetArt, m.helmet, piece); }
        else if (q.finish == PAINT) r = q.metal > .5f ? m.metal : m.helmetTrim;
        else if (q.finish == FABRIC && std::abs(q.rough - .84f) < .004f) { r = SKIP; clothTris++; cut(t, m.suitArt, m.suit, piece); }
        else if (q.finish == FABRIC && tealish(q)) r = m.suitTrim;
        else if (tealish(q)) r = m.seam; }
    if (shellTris < 5000 || clothTris < 5000) throw std::runtime_error("rival: pilot() no longer exposes its helmet shell or overalls");
    o.mats = std::move(out.mats); o.fixed = std::move(out.tris); return o;
}
static Store buildWorks() {
    Store o; o.works = true; const Pose rest{}; const Look m = mercedes(); o.mats = m.pal.mats; size_t art = 0, pods = 0, shellTris = 0;
    { Scene d; body(d, rest); o.bodyTris = d.tris.size(); o.bodyMat.assign(d.tris.size(), KEEP);
      for (size_t i = 0; i < d.tris.size(); i++) { const Tri& t = d.tris[i]; const Mat& q = d.mats[size_t(t.mat)]; if (q.finish != PAINT) continue; const V c = centre(t);
        if (q.tex < 0 && std::abs(q.coat - .8f) < .01f && std::abs(q.color.x - .013f) < .001f) { o.bodyMat[i] = m.tcam; pods++; continue; }
        const vector<Layer>* L = c.x < -2.93f && c.x > -3.37f && c.z > .56f && c.z < .86f ? &m.cover : c.x < -.65f && c.x > -.84f && c.z > .45f ? &m.chassis : nullptr; if (!L) continue;
        vector<Piece> cutUp; bool hit = false; cut(t, *L, KEEP, [&](const Pt& p, const Pt& u, const Pt& w, int g) { cutUp.push_back({int(i), p.b, u.b, w.b, g}); hit |= g != KEEP; });
        if (hit) { o.bodyMat[i] = SKIP; art++; o.bodyArt.insert(o.bodyArt.end(), cutUp.begin(), cutUp.end()); } } }
    { Scene k; cockpit(k, rest); if (cockpit_parts::fixed().empty() || k.tris.size() < cockpit_parts::fixed().size()) throw std::runtime_error("rival: cockpit() does not match cockpit_parts.h");
      o.cockpitMat.assign(k.tris.size(), KEEP); }                                                     // both cars carry the team's mirror lettering (OWN_PRINT) and mounts
    Scene g; pilot(g, rest); o.kitTris = g.tris.size(); o.kitMat.assign(g.tris.size(), KEEP);
    for (size_t i = 0; i < g.tris.size(); i++) { const Tri& t = g.tris[i]; const Mat& q = g.mats[size_t(t.mat)]; if (q.finish != PAINT || q.tex >= 0) continue;
        if (!onHelmet(centre(t))) { o.kitMat[i] = q.metal > .5f ? m.metal : m.helmetTrim; continue; }
        Tri h = t; for (Vert* v : {&h.a, &h.b, &h.c}) { v->p = helmetLocal(v->p); v->n = helmetAxes(v->n); }
        o.kitMat[i] = SKIP; shellTris++; cut(h, m.helmetArt, m.helmet, [&](const Pt& p, const Pt& u, const Pt& w, int e) { o.kit.push_back({int(i), p.b, u.b, w.b, e}); }); }
    if (!art || !pods || shellTris < 5000) throw std::runtime_error("rival: body() or pilot() no longer exposes the number panels, camera pod or helmet shell");
    return o;
}
// One lock for lookup and building: build() writes this file's shared measurements (profile, rail, wing frame, form). A finished Store never changes or moves, so callers may read it freely.
static const Store& store(int car) { static std::mutex gate; static std::unordered_map<int, Store> all; const std::lock_guard<std::mutex> hold(gate); auto it = all.find(car); if (it == all.end()) it = all.emplace(car, car == 77 ? buildWorks() : build(car)).first; return it->second; }
// Copies a donor scene's materials into s and returns the index map. swap() gives a replacement (index from base), or KEEP.
static vector<int> adopt(Scene& s, const Scene& d, int base, const std::function<int(const Mat&)>& swap) {
    vector<int> map;
    for (const Mat& q : d.mats) { int k = swap(q); if (k == KEEP) { Mat c = q; if (c.tex >= 0) c.tex = s.texture(d.textures[size_t(c.tex)]); s.mats.push_back(c); map.push_back(int(s.mats.size()) - 1); } else map.push_back(base + k); }
    return map;
}
static void mend(Scene& s, size_t first) {                 // a few sliver vertices arrive without a usable normal
    for (size_t i = first; i < s.tris.size(); i++) { Tri& t = s.tris[i];
        for (Vert* v : {&t.a, &t.b, &t.c}) { const float q = dot(v->n, v->n); if (q > .97f && q < 1.03f) continue; if (q > 1e-6f) { v->n = v->n / std::sqrt(q); continue; }
            V f = cross(t.b.p - t.a.p, t.c.p - t.a.p); const float l = len(f); v->n = l > 0 ? f / l : V{0, 0, 1}; } }
}
static void require(int car) { if (!rivalReady(car)) throw std::invalid_argument("rival: car " + std::to_string(car) + " is not modelled; no substitute is drawn"); }
static void pieces(Scene& s, const vector<Piece>& list, const vector<Tri>& src, int base, const vector<int>& own = {}, float scale = 1) {        // own: donor materials for pieces that keep them; scale: map units to metres
    auto at = [scale](const Tri& t, V b) { return Vert{t.a.p * b.x + t.b.p * b.y + t.c.p * b.z, unit(t.a.n * b.x + t.b.n * b.y + t.c.n * b.z), {(t.a.uv.u * b.x + t.b.uv.u * b.y + t.c.uv.u * b.z) * scale, (t.a.uv.v * b.x + t.b.uv.v * b.y + t.c.uv.v * b.z) * scale}}; };
    for (auto& q : list) { const Tri& t = src[size_t(q.src)]; s.tris.push_back({at(t, q.a), at(t, q.b), at(t, q.c), q.mat == KEEP ? own.at(size_t(t.mat)) : base + q.mat}); }
}
} // namespace rivalcar

bool rivalReady(int car) { switch (car) {
#if BH_FIELD
    case 9: case 18: case 35:
#endif
    case 11: case 31: case 33: case 3: case 27: case 55: case 5: case 7: case 14: case 2: case 10: case 28: case 20: case 8: return true; default: return false; } }

// The number selects both the timing-data car and its paint. Unknown cars are refused rather than substituted. Placement in the world is the caller's job.
void rivalCore(Scene& s, const Pose& p, int car) {
    using namespace rivalcar;
    require(car);
    const Store& o = store(car); const int base = int(s.mats.size()); const size_t first = s.tris.size(); s.mats.insert(s.mats.end(), o.mats.begin(), o.mats.end());
    s.tris.reserve(first + o.fixed.size() + o.wing.size() + o.kit.size() + o.cabin.size() + 2600000);
    for (Tri t : o.fixed) { t.mat += base; s.tris.push_back(t); }
    const auto all = [](const Mat&) { return KEEP; };
    if (o.works) {
        { Scene d; body(d, p); if (d.tris.size() != o.bodyTris) throw std::runtime_error("rival: body() topology depends on pose");
          const auto map = adopt(s, d, base, all);
          for (size_t i = 0; i < d.tris.size(); i++) { const int g = o.bodyMat[i]; if (g == SKIP) continue; Tri t = d.tris[i]; t.mat = g == KEEP ? map[size_t(t.mat)] : base + g; s.tris.push_back(t); }
          pieces(s, o.bodyArt, d.tris, base, map); }
        Scene a; aero(a, p); append(s, a.tris, adopt(s, a, base, all));
    } else { Scene a; aero(a, p); if (a.tris.size() != o.aeroTris) throw std::runtime_error("rival: aero() topology depends on pose"); pieces(s, o.wing, a.tris, base); }
    const size_t cabin = s.tris.size();                                          // cockpit and driver only, in their own frame and then reseated
    for (Tri t : o.cabin) { t.mat += base; s.tris.push_back(t); }
    // The dash is held in one state: no display data exists for this car, and its digits would change the triangle count between frames.
    Pose hands{}; hands.steer = p.steer; hands.paddleUp = p.paddleUp; hands.paddleDown = p.paddleDown;
    { Scene k; cockpit(k, hands); if (k.tris.size() != o.cockpitMat.size()) throw std::runtime_error("rival: cockpit() topology depends on the wheel");
      const auto map = adopt(s, k, base, all);
      for (size_t i = 0; i < k.tris.size(); i++) { const int g = o.cockpitMat[i]; if (g == SKIP) continue; Tri t = k.tris[i]; t.mat = g == KEEP ? map[size_t(t.mat)] : base + g; s.tris.push_back(t); } }
    { Scene k; pilot(k, p); if (k.tris.size() != o.kitTris) throw std::runtime_error("rival: pilot() topology depends on pose");
      const auto map = adopt(s, k, base, [&](const Mat& q) { return q.tex >= 0 && !o.works ? 0 : KEEP; });                       // the hero kit's printed map is never loaded
      for (size_t i = 0; i < k.tris.size(); i++) { const int g = o.kitMat[i]; if (g == SKIP) continue; Tri t = k.tris[i]; t.mat = g == KEEP ? map[size_t(t.mat)] : base + g; s.tris.push_back(t); }
      pieces(s, o.kit, k.tris, base); pieces(s, o.glove, k.tris, base, {}, SHEET); }
    stage::seat(s, cabin);
    mend(s, first);
}

void rivalWheels(Scene& s, const Pose& p, int car) {
    using namespace rivalcar;
    require(car);
    const size_t first = s.tris.size(); s.tris.reserve(first + 1420000);
    Scene k; const WheelMats w = wheels(k, p, compoundFor(car)); for (Mat& q : k.mats) q.emit = V{};
    if (store(car).works) { append(s, k.tris, adopt(s, k, 0, [](const Mat&) { return KEEP; })); mend(s, first); return; }
    const Mat& r = store(car).mats[size_t(store(car).rim)]; for (int i : {w.rim, w.rimEdge, w.accent, w.axleEnd}) k.mats[size_t(i)] = r;        // w.marking stays: it is the compound's colour
    append(s, k.tris, adopt(s, k, 0, [](const Mat&) { return KEEP; }));
    mend(s, first);
}

void rival(Scene& s, const Pose& p, int car) { rivalCore(s, p, car); rivalWheels(s, p, car); }
