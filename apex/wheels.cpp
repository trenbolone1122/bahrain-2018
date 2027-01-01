// Wheels, tyres, brakes and suspension.
//
// Every corner is built as if it were the LEFT side: canonical wheel space is
// (x forward, o outboard, z up) about the wheel centre. The right side is that result
// mirrored in y, with steer, roll and lateral load mirrored first and lettering
// generated with the opposite handedness so it still reads correctly.
//
// Canonical meshes are cached. Each call only transforms them, so triangle count and
// order are identical for every pose, which vertex motion blur requires.
//
// Proportions are authored from the published 305/670-13 and 405/670-13 sizes. Rim,
// brake, duct and suspension shapes are reconstructions, not measured team data.
#include "scene.h"
#include "bh_tyre.h"
#include <map>

namespace WHEELS {

constexpr float TYRE_R = .335f;

enum Slot {
    TREAD, SHOULDER, SIDEWALL, GRAIN, MOULD, MARKING, SCUFF_LIGHT, SCUFF_DARK, CRUMB, DIMPLE,
    STICKER, STICKER_INK, RIM, RIM_EDGE, TEAL, NUT, SOCKET, TITANIUM, DISC, DISC_HOLE,
    CALIPER, PISTON, DRUM, DRUM_INNER, DUCT_DARK, ARM, STEEL_PART, HOSE, GAITER,
    POLISH, WALL_DUST, WALL_SCRATCH, AXLE_END, INNER_RING, SLOTS
};

struct P2 { float x, y; };
struct Tri3 { int a, b, c, m; };
struct Mesh {
    std::vector<Vert> v;
    std::vector<Tri3> t;
    int add(V p, V n, UV uv) { v.push_back({p, n, uv}); return int(v.size()) - 1; }
    void face(int a, int b, int c, int m) {
        V g = cross(v[b].p - v[a].p, v[c].p - v[a].p);
        if (dot(g, g) < 1e-22f) return;
        if (dot(g, v[a].n + v[b].n + v[c].n) < 0) std::swap(b, c);
        t.push_back({a, b, c, m});
    }
    void quad(int a, int b, int c, int d, int m) { face(a, b, c, m); face(a, c, d, m); }
    void append(const Mesh& o) {
        int k = int(v.size());
        v.insert(v.end(), o.v.begin(), o.v.end());
        for (auto f : o.t) t.push_back({f.a + k, f.b + k, f.c + k, f.m});
    }
};

float clamp01(float x) { return std::clamp(x, 0.f, 1.f); }
float smoothstep(float a, float b, float x) { x = clamp01((x - a) / (b - a)); return x * x * (3 - 2 * x); }
float lerp(float a, float b, float t) { return a + (b - a) * t; }
float hash(int n) {
    uint32_t x = uint32_t(n) * 747796405u + 2891336453u;
    x = ((x >> ((x >> 28u) + 4u)) ^ x) * 277803737u;
    return float(((x >> 22u) ^ x) & 0xffffffu) / 16777215.f;
}
// Superellipse: exponent 2 is an ellipse, larger is a rounded box.
P2 superellipse(float u, float a, float b, float n) {
    float c = std::cos(TAU * u), s = std::sin(TAU * u);
    return {a * std::copysign(std::pow(std::abs(c), 2 / n), c), b * std::copysign(std::pow(std::abs(s), 2 / n), s)};
}

// Parametric patch with finite-difference normals. orient: +1/-1 fixes the side, 0 picks
// outward from the patch centroid (correct for closed or tube-like shapes).
template <class F>
void grid(Mesh& m, int nu, int nv, F f, int mat, float uLen, float vLen, int orient = 0, bool wrapU = true) {
    const int base = int(m.v.size());
    const float e = 2e-3f;
    V centre;
    for (int j = 0; j <= nv; j++) for (int i = 0; i <= nu; i++) {
        float u = float(i) / nu, w = float(j) / nv;
        V p = f(wrapU && i == nu ? 0.f : u, w);
        float u0 = wrapU ? u - e : std::max(0.f, u - e), u1 = wrapU ? u + e : std::min(1.f, u + e);
        auto normal = [&](float at) {
            float w0 = std::max(0.f, at - e), w1 = std::min(1.f, at + e);
            auto wrap = [&](float q) { return wrapU ? q - std::floor(q) : q; };
            return cross(f(wrap(u1), at) - f(wrap(u0), at), f(wrap(u), w1) - f(wrap(u), w0));
        };
        V n = normal(w);
        if (dot(n, n) < 1e-18f) n = normal(w < .5f ? w + .01f : w - .01f);
        m.add(p, unit(n), {u * uLen, w * vLen});
        centre += p;
    }
    centre = centre / float((nu + 1) * (nv + 1));
    float sign = float(orient);
    if (!orient) {
        float vol = 0;
        for (size_t i = base; i < m.v.size(); i++) vol += dot(m.v[i].p - centre, m.v[i].n);
        sign = vol < 0 ? -1.f : 1.f;
    }
    for (size_t i = base; i < m.v.size(); i++) m.v[i].n = m.v[i].n * sign;
    for (int j = 0; j < nv; j++) for (int i = 0; i < nu; i++) {
        int a = base + j * (nu + 1) + i;
        m.quad(a, a + 1, a + nu + 2, a + nu + 1, mat);
    }
}

V polar(float phi, float r, float o) { return {r * std::sin(phi), o, r * std::cos(phi)}; }

// Surface of revolution about the wheel axis. Profile is (o, r); corners sharper than
// ~32 degrees stay crisp. side=+1 puts the normal to the left of the profile direction.
void revolve(Mesh& m, const std::vector<P2>& p, int seg, const std::vector<int>& mats, float side) {
    const int n = int(p.size());
    auto segNormal = [&](int i) {
        float dx = p[i + 1].x - p[i].x, dy = p[i + 1].y - p[i].y, l = std::hypot(dx, dy);
        return P2{-dy / l * side, dx / l * side};
    };
    float along = 0;
    for (int i = 0; i + 1 < n; i++) {
        P2 here = segNormal(i), a = here, b = here;
        auto blend = [&](P2 q, P2& out) {
            if (q.x * here.x + q.y * here.y > .85f) {
                float x = q.x + here.x, y = q.y + here.y, l = std::hypot(x, y);
                out = {x / l, y / l};
            }
        };
        if (i > 0) blend(segNormal(i - 1), a);
        if (i + 2 < n) blend(segNormal(i + 1), b);
        float step = std::hypot(p[i + 1].x - p[i].x, p[i + 1].y - p[i].y);
        int base = int(m.v.size());
        for (int k = 0; k <= seg; k++) {
            float f = float(k) / seg, phi = k == seg ? 0.f : TAU * f, u = f * TAU * std::max(p[i].y, .02f);
            m.add(polar(phi, p[i].y, p[i].x), polar(phi, a.y, a.x), {u, along});
            m.add(polar(phi, p[i + 1].y, p[i + 1].x), polar(phi, b.y, b.x), {u, along + step});
        }
        for (int k = 0; k < seg; k++) {
            int q = base + 2 * k;
            m.quad(q, q + 2, q + 3, q + 1, mats[std::min(size_t(i), mats.size() - 1)]);
        }
        along += step;
    }
}

std::vector<P2> catmull(const std::vector<P2>& c, int sub) {
    std::vector<P2> out;
    const int n = int(c.size());
    for (int i = 0; i + 1 < n; i++) {
        P2 a = c[std::max(0, i - 1)], b = c[i], d = c[i + 1], e = c[std::min(n - 1, i + 2)];
        for (int k = 0; k < sub; k++) {
            float t = float(k) / sub, t2 = t * t, t3 = t2 * t;
            auto h = [&](float w, float x, float y, float z) {
                return .5f * (2 * x + (y - w) * t + (2 * w - 5 * x + 4 * y - z) * t2 + (3 * x - w - 3 * y + z) * t3);
            };
            out.push_back({h(a.x, b.x, d.x, e.x), h(a.y, b.y, d.y, e.y)});
        }
    }
    out.push_back(c.back());
    return out;
}

// ---------------------------------------------------------------------------------------
// Tyre
// ---------------------------------------------------------------------------------------
// Crown and shoulder are one superellipse, least-squares fitted to the tyre outlines and seam in
// the onboard reference. The fit pins the seam radius (311 mm) to about 2 mm; it says little
// about the wall below r = .26, which is authored.
constexpr float SEAM = .1525f, HALF = .186f;                                // front, half tread and half section
constexpr float sectionOf(bool rear) { return rear ? .228f : HALF; }
constexpr float seamOf(bool rear) { return rear ? .2025f : SEAM; }
// Radius lost at distance y off centre. The rear reuses the front curve, stretched in y.
float crownDrop(float y, bool rear) {
    y = std::abs(y);
    if (rear) y = y < seamOf(true) ? y * SEAM / seamOf(true) : SEAM + (y - seamOf(true)) * (HALF - SEAM) / (sectionOf(true) - seamOf(true));
    const float a = clamp01((y - .0075f) / .1785f);
    return .14f * (1 - std::pow(std::max(0.f, 1 - std::pow(a, 3.52f)), 1 / 3.52f));
}
struct Tyre {
    float half;                 // half section width
    std::vector<P2> p;          // inner bead -> tread -> outer bead
    std::vector<float> s;       // arc length
    float total = 0;

    explicit Tyre(bool rear) {
        // Complete wheel width 372 / 456 mm (rules: 370-385 / 455-470 at axle height); the 305 / 405
        // in the size marking is the tread between the seams.
        half = sectionOf(rear);
        const float seam = seamOf(rear);
        std::vector<P2> outer;
        for (float a : {0.f, .15f, .30f, .43f, .54f, .64f, .73f, .81f, .87f, .92f, .955f, .978f}) {
            const float x = a * HALF, y = x < SEAM ? x * seam / SEAM : seam + (x - SEAM) * (half - seam) / (HALF - SEAM);
            outer.push_back({y, TYRE_R - crownDrop(y, rear)});
        }
        for (P2 q : {P2{.1850f, .2430f}, {.1860f, .2260f}, {.1851f, .2105f}, {.1822f, .1975f}, {.1775f, .1865f}, {.1722f, .1782f}, {.1690f, .1715f}}) outer.push_back({q.x + half - HALF, q.y});
        std::vector<P2> control;
        for (int i = int(outer.size()) - 1; i > 0; i--) control.push_back({-outer[i].x, outer[i].y});
        control.insert(control.end(), outer.begin(), outer.end());
        p = catmull(control, 40);
        s.push_back(0);
        for (size_t i = 1; i < p.size(); i++) s.push_back(s.back() + std::hypot(p[i].x - p[i - 1].x, p[i].y - p[i - 1].y));
        total = s.back();
    }
    void at(float d, P2& pos, P2& n) const {
        d = std::clamp(d, 0.f, total);
        size_t i = std::clamp<size_t>(std::upper_bound(s.begin(), s.end(), d) - s.begin(), 1, s.size() - 1);
        float f = (d - s[i - 1]) / (s[i] - s[i - 1]);
        auto tangent = [&](size_t k) {
            size_t a = k ? k - 1 : 0, b = std::min(k + 1, p.size() - 1);
            float x = p[b].x - p[a].x, y = p[b].y - p[a].y, l = std::hypot(x, y);
            return P2{x / l, y / l};
        };
        P2 t0 = tangent(i - 1), t1 = tangent(i);
        float x = lerp(t0.x, t1.x, f), y = lerp(t0.y, t1.y, f), l = std::hypot(x, y);
        pos = {lerp(p[i - 1].x, p[i].x, f), lerp(p[i - 1].y, p[i].y, f)};
        n = {-y / l, x / l};
    }
    // Arc length of radius r on the outer (side>0) or inner wall.
    float radiusAt(float r, int side) const {
        float a = side > 0 ? total * .5f : 0, b = side > 0 ? total : total * .5f;
        for (int k = 0; k < 40; k++) {
            float mid = .5f * (a + b);
            P2 q, n;
            at(mid, q, n);
            ((q.y > r) == (side > 0) ? a : b) = mid;
        }
        return .5f * (a + b);
    }
    // Arc length where the crown is x metres off centre (signed).
    float acrossAt(float x) const {
        float a = 0, b = total;
        for (int k = 0; k < 40; k++) {
            P2 q, n;
            at(.5f * (a + b), q, n);
            (q.y > .262f ? q.x < x : q.x < 0) ? a = .5f * (a + b) : b = .5f * (a + b);
        }
        return .5f * (a + b);
    }
    Vert point(float phi, float d, float lift) const {
        P2 q, n;
        at(d, q, n);
        return {polar(phi, q.y + n.y * lift, q.x + n.x * lift), polar(phi, n.y, n.x), {phi * .30f, d}};
    }
};

// Lettering is built from ribbons: matched left/right edges with a raised top and skirts.
struct Ribbon { std::vector<P2> l, r; };
using Glyphs = std::vector<Ribbon>;

Ribbon bar(P2 a, P2 b, P2 c, P2 d) { return {{a, d}, {b, c}}; }   // a-b start edge, d-c end edge
Ribbon rect(float x0, float y0, float x1, float y1) {
    if (x1 - x0 > y1 - y0) return {{{x0, y1}, {x1, y1}}, {{x0, y0}, {x1, y0}}};
    return {{{x0, y0}, {x0, y1}}, {{x1, y0}, {x1, y1}}};
}
Ribbon arc(P2 c, P2 outer, P2 inner, float a0, float a1, int n, float power = 2.3f) {
    Ribbon r;
    for (int i = 0; i <= n; i++) {
        float u = lerp(a0, a1, float(i) / n) / 360.f;
        P2 o = superellipse(u, outer.x, outer.y, power), q = superellipse(u, inner.x, inner.y, power);
        r.l.push_back({c.x + o.x, c.y + o.y});
        r.r.push_back({c.x + q.x, c.y + q.y});
    }
    return r;
}
void put(Glyphs& out, const Glyphs& g, float x, float y, float sx, float sy, float slant = 0) {
    for (auto r : g) {
        for (auto* e : {&r.l, &r.r}) for (auto& p : *e) p = {x + sx * p.x + slant * sy * p.y, y + sy * p.y};
        out.push_back(r);
    }
}
// Bold capitals in a unit-height box.
Glyphs letter(char c, float w, float k = .19f) {
    const float h = k * .92f;
    switch (c) {
    case 'I': return {rect(0, 0, k, 1)};
    case 'L': return {rect(0, 0, k, 1), rect(k, 0, w, h)};
    case 'E': return {rect(0, 0, k, 1), rect(k, 0, w, h), rect(k, .5f - h / 2, w * .93f, .5f + h / 2), rect(k, 1 - h, w, 1)};
    case 'Z': return {rect(0, 0, w, h), rect(0, 1 - h, w, 1), bar({0, h}, {k * 1.45f, h}, {w, 1 - h}, {w - k * 1.45f, 1 - h})};
    case 'O': return {arc({w / 2, .5f}, {w / 2, .5f}, {w / 2 - k, .5f - h}, 0, 360, 56, 2.7f)};
    case 'P': case 'R': {
        const float top = 1, low = c == 'R' ? .40f : .36f, ry = (top - low) / 2, rx = std::min(.32f, w - k), cx = w - rx;
        Glyphs g = {rect(0, 0, k, 1), rect(k, 1 - h, cx, 1), rect(k, low, cx, low + h),
                    arc({cx, low + ry}, {rx, ry}, {rx - k, ry - h}, -90, 90, 22, 2.2f)};
        if (c == 'R') g.push_back(bar({w - k * 1.15f, 0}, {w + .02f, 0}, {k * 1.1f + .29f, low + .02f}, {k * 1.1f + .07f, low + .02f}));
        return g;
    }
    }
    return {};
}
// Both wordmarks are traced from the maker's own 2018 product images, in metres, y up from the baseline.
// https://archive.org/details/2018-pirelli-f1-tyres
constexpr float PRINT_BASE = .2111f;       // radius of the long wordmark's baseline at its centre
constexpr float ZERO_BASE = .2499f;        // radius of the short wordmark's baseline
Glyphs wordmarkLong() {
    // Traced on a grid of .1833 mm. The block sits almost straight across the wall; only its top bar arches.
    Glyphs g;
    g.push_back(rect(-637, 8, -498, 300));
    g.push_back(rect(-498, 264, 465, 300));
    g.push_back(rect(-498, 190, 465, 230));
    g.push_back(rect(465, 190, 600, 300));
    Ribbon cap, above, below;
    for (int i = 0; i <= 20; i++) {
        const float a = i * .0768f, c = std::cos(a), s = std::sin(a);
        cap.l.push_back({600 + 55 * s, 245 - 55 * c});
        cap.r.push_back({600 + 55 * s, 245 + 55 * c});
        above.l.push_back({448 + 17 * s, 247 + 17 * c});
        above.r.push_back({448 + 17 * s, 264});
        below.l.push_back({448 + 17 * s, 230});
        below.r.push_back({448 + 17 * s, 247 - 17 * c});
    }
    for (auto& r : {cap, above, below}) g.push_back(r);
    struct Item { char c; float x, w; };
    for (auto k : {Item{'I', -450, 87}, {'R', -313, 212}, {'E', -52, 184}, {'L', 177, 163}, {'L', 362, 165}, {'I', 545, 87}})
        put(g, letter(k.c, k.w / 368, k.c == 'I' ? .236f : .223f), k.x, 8, 368, 157);
    for (auto& r : g) for (auto* e : {&r.l, &r.r}) for (auto& q : *e) q = {q.x * .0001833f, q.y * .0001833f};
    return g;
}
Glyphs wordmarkShort() {
    // Traced on a grid of .322 mm from the unrolled wall. Heavy italics, with the initial set apart and lower.
    Glyphs g;
    put(g, letter('P', .667f, .23f), -709, -33, 270, 130, .58f);
    put(g, letter('Z', .82f, .27f), -344, -10, 250, 122, .38f);
    Glyphs e = {rect(0, .10f, 62, .90f), rect(8, 0, 212, .20f), rect(62, .40f, 192, .59f), rect(8, .80f, 172, 1)};
    e.push_back(bar({0, .10f}, {8, .10f}, {8, 0}, {7.9f, 0}));
    e.push_back(bar({7.9f, 1}, {8, 1}, {8, .90f}, {0, .90f}));
    put(g, e, -91, 0, 1, 120, .58f);
    put(g, letter('R', .69f, .23f), 149, 5, 270, 108, .58f);
    put(g, {arc({100, .5f}, {100, .5f}, {43, .25f}, 0, 360, 72, 4.2f)}, 391, 0, 1, 110, .55f);
    for (auto& r : g) for (auto* q : {&r.l, &r.r}) for (auto& k : *q) k = {k.x * .000322f, k.y * .000322f};
    return g;
}
// Thin moulded text from stroked polylines, in a .6 x 1 cell.
Glyphs smallText(const std::string& text, float weight = .12f) {
    static const std::map<char, std::vector<std::vector<P2>>> strokes = {
        {'0', {{{.3f, 0}, {.08f, .12f}, {0, .5f}, {.08f, .88f}, {.3f, 1}, {.52f, .88f}, {.6f, .5f}, {.52f, .12f}, {.3f, 0}}}},
        {'1', {{{.1f, .78f}, {.32f, 1}, {.32f, 0}}}},
        {'3', {{{.02f, .88f}, {.3f, 1}, {.56f, .84f}, {.52f, .6f}, {.24f, .53f}, {.56f, .42f}, {.58f, .16f}, {.3f, 0}, {0, .12f}}}},
        {'4', {{{.46f, 0}, {.46f, 1}, {0, .3f}, {.62f, .3f}}}},
        {'5', {{{.56f, 1}, {.08f, 1}, {.04f, .56f}, {.34f, .62f}, {.58f, .44f}, {.56f, .14f}, {.28f, 0}, {0, .1f}}}},
        {'6', {{{.5f, 1}, {.14f, .72f}, {0, .32f}, {.12f, .05f}, {.36f, 0}, {.58f, .16f}, {.56f, .46f}, {.32f, .58f}, {.03f, .42f}}}},
        {'7', {{{0, 1}, {.6f, 1}, {.2f, 0}}}},
        {'/', {{{0, -.05f}, {.5f, 1.05f}}}},
        {'-', {{{.08f, .48f}, {.52f, .48f}}}},
        {'A', {{{0, 0}, {.3f, 1}, {.6f, 0}}, {{.11f, .34f}, {.49f, .34f}}}},
        {'B', {{{0, 0}, {0, 1}, {.4f, .96f}, {.52f, .76f}, {.38f, .54f}, {.03f, .53f}}, {{.38f, .54f}, {.58f, .3f}, {.46f, .05f}, {0, 0}}}},
        {'D', {{{0, 0}, {0, 1}, {.36f, .94f}, {.6f, .5f}, {.36f, .06f}, {0, 0}}}},
        {'E', {{{.56f, 0}, {0, 0}, {0, 1}, {.56f, 1}}, {{.05f, .52f}, {.46f, .52f}}}},
        {'I', {{{.3f, 0}, {.3f, 1}}}},
        {'L', {{{0, 1}, {0, 0}, {.54f, 0}}}},
        {'N', {{{0, 0}, {0, 1}, {.58f, 0}, {.58f, 1}}}},
        {'O', {{{.3f, 0}, {.08f, .12f}, {0, .5f}, {.08f, .88f}, {.3f, 1}, {.52f, .88f}, {.6f, .5f}, {.52f, .12f}, {.3f, 0}}}},
        {'R', {{{0, 0}, {0, 1}, {.42f, .96f}, {.56f, .74f}, {.42f, .52f}, {.04f, .5f}}, {{.3f, .5f}, {.58f, 0}}}},
        {'S', {{{.56f, .86f}, {.3f, 1}, {.04f, .84f}, {.08f, .6f}, {.5f, .42f}, {.57f, .16f}, {.3f, 0}, {0, .13f}}}},
        {'T', {{{0, 1}, {.6f, 1}}, {{.3f, 1}, {.3f, 0}}}},
        {'U', {{{0, 1}, {0, .24f}, {.14f, .03f}, {.44f, .03f}, {.58f, .24f}, {.58f, 1}}}}};
    Glyphs out;
    float x = 0;
    for (char c : text) {
        auto it = strokes.find(c);
        if (it != strokes.end()) for (auto& line : it->second) {
            Ribbon r;
            const int n = int(line.size());
            for (int i = 0; i < n; i++) {
                P2 a = line[std::max(0, i - 1)], b = line[i], d = line[std::min(n - 1, i + 1)];
                auto dir = [](P2 p, P2 q) { float l = std::hypot(q.x - p.x, q.y - p.y); return l > 1e-6f ? P2{(q.x - p.x) / l, (q.y - p.y) / l} : P2{0, 0}; };
                P2 e = dir(a, b), f = dir(b, d);
                if (i == 0) e = f;
                if (i == n - 1) f = e;
                P2 m{-(e.y + f.y), e.x + f.x};
                float l = std::hypot(m.x, m.y);
                m = l > 1e-4f ? P2{m.x / l, m.y / l} : P2{-e.y, e.x};
                float miter = weight * .5f / std::max(.55f, -m.x * e.y + m.y * e.x);
                r.l.push_back({x + b.x + m.x * miter, b.y + m.y * miter});
                r.r.push_back({x + b.x - m.x * miter, b.y - m.y * miter});
            }
            out.push_back(r);
        }
        x += .82f;
    }
    return out;
}
float widthOf(const Glyphs& g) {
    float w = 0;
    for (auto& r : g) for (auto* e : {&r.l, &r.r}) for (auto& p : *e) w = std::max(w, p.x);
    return w;
}

struct TyreBuilder {
    Mesh& m;
    const Tyre& t;
    int chirality;              // +1 left car side, -1 right: direction in which text advances

    // Text or decal coordinates in metres -> wall. x advances along the arc, y points outward.
    Vert wall(float phi0, float baseRadius, int side, float x, float y, float lift) const {
        float base = t.radiusAt(baseRadius, side);
        float phi = phi0 - chirality * side * x / .247f;
        return t.point(phi, base - side * y, lift);
    }
    template <class Map>
    void ribbon(const Ribbon& r, Map map, float lift, int mat, float maxStep, int across) const {
        std::vector<P2> l, q;
        for (size_t i = 0; i + 1 < r.l.size(); i++) {
            float d = std::max(std::hypot(r.l[i + 1].x - r.l[i].x, r.l[i + 1].y - r.l[i].y), std::hypot(r.r[i + 1].x - r.r[i].x, r.r[i + 1].y - r.r[i].y));
            int n = std::max(1, int(std::ceil(d / maxStep)));
            for (int k = 0; k < n; k++) {
                float f = float(k) / n;
                l.push_back({lerp(r.l[i].x, r.l[i + 1].x, f), lerp(r.l[i].y, r.l[i + 1].y, f)});
                q.push_back({lerp(r.r[i].x, r.r[i + 1].x, f), lerp(r.r[i].y, r.r[i + 1].y, f)});
            }
        }
        l.push_back(r.l.back());
        q.push_back(r.r.back());
        const int n = int(l.size()), base = int(m.v.size());
        for (int i = 0; i < n; i++) for (int j = 0; j <= across; j++) {
            float f = float(j) / across;
            Vert v = map(lerp(l[i].x, q[i].x, f), lerp(l[i].y, q[i].y, f), lift);
            m.add(v.p, v.n, v.uv);
        }
        for (int i = 0; i + 1 < n; i++) for (int j = 0; j < across; j++) {
            int a = base + i * (across + 1) + j;
            m.quad(a, a + 1, a + across + 2, a + across + 1, mat);
        }
        auto skirt = [&](P2 a, P2 b, P2 inward) {
            Vert a1 = map(a.x, a.y, lift), b1 = map(b.x, b.y, lift), a0 = map(a.x, a.y, -.00005f), b0 = map(b.x, b.y, -.00005f), in = map(inward.x, inward.y, lift);
            V n = unit(cross(b1.p - a1.p, a1.n));
            if (dot(n, a1.p - in.p) < 0) n = -n;
            int k = m.add(a1.p, n, a1.uv);
            m.add(b1.p, n, b1.uv);
            m.add(b0.p, n, b0.uv);
            m.add(a0.p, n, a0.uv);
            m.quad(k, k + 1, k + 2, k + 3, mat);
        };
        for (int i = 0; i + 1 < n; i++) {
            skirt(l[i], l[i + 1], q[i]);
            skirt(q[i], q[i + 1], l[i]);
        }
        skirt(l[0], q[0], l[1]);
        skirt(l[n - 1], q[n - 1], l[n - 2]);
    }
    void text(const Glyphs& g, float phi0, float baseRadius, int side, float height, float lift, int mat, int across) const {
        float w = widthOf(g);
        for (auto& r : g) ribbon(r, [&](float x, float y, float h) { return wall(phi0, baseRadius, side, (x - w / 2) * height, y * height, h); }, lift, mat, .0032f / height, across);
    }
    // Outer-wall print in metres. "flat" sets the long wordmark: a nearly straight baseline and an arched top
    // edge. Otherwise the text follows the wheel.
    void print(const Glyphs& g, float phi0, float r0, bool flat, float lift, int mat, int across) const {
        for (auto& r : g) ribbon(r, [&](float x, float y, float h) {
            if (flat) y -= (.00147f + .0044f * (y * y) / (.055f * .055f)) * (x * x) / (.1168f * .1168f);
            const float turn = flat ? std::atan2(x, r0 + y) : x / .266f, radius = flat ? std::hypot(x, r0 + y) : r0 + y;
            return t.point(phi0 - chirality * turn, t.radiusAt(radius, 1), h);
        }, lift, mat, .0032f, across);
    }
    void band(float phi0, float halfAngle, float r0, float r1, int side, float lift, int mat) const {
        const int n = std::max(8, int(halfAngle * 2 / .014f));
        const float s0 = t.radiusAt(r0, side), s1 = t.radiusAt(r1, side);
        Ribbon r;
        for (int i = 0; i <= n; i++) {
            float x = lerp(-1, 1, float(i) / n);
            r.l.push_back({x, 0});
            r.r.push_back({x, 1});
        }
        ribbon(r, [&](float x, float y, float h) { return t.point(phi0 + x * halfAngle, lerp(s0, s1, y), h); }, lift, mat, 9, 3);
    }
    void ring(float radius, float width, float height, int side, int mat, int seg) const {
        const float c = t.radiusAt(radius, side);
        grid(m, seg, 3, [&](float u, float v) {
            float x = v * 2 - 1;
            return t.point(TAU * u, c + side * x * width * .5f, height * std::sqrt(std::max(0.f, 1 - x * x)) - .00004f).p;
        }, mat, TAU * radius, width, side * -1);
    }
};

Mesh buildTyre(bool rear, int chirality) {
    Mesh m;
    const Tyre t(rear);
    TyreBuilder b{m, t, chirality};
    const int SEG = 300;

    // Carcass: one patch per material band so wear lines are exact, sharing edge positions.
    // Camber works the inboard edge harder, so its wear band is wider and wraps further round.
    const float seam = seamOf(rear);
    const float wallIn = t.acrossAt(-seam), wallOut = t.acrossAt(seam);
    const float wearIn = t.acrossAt(.022f - seam), wearOut = t.acrossAt(seam - .028f);
    const float grainIn = wearIn + (rear ? .062f : .050f), grainOut = wearOut - (rear ? .040f : .030f);
    auto surface = [&](float s0, float s1, int rows, int mat, float wave) {
        const int base = int(m.v.size());
        for (int j = 0; j <= rows; j++) for (int i = 0; i <= SEG; i++) {
            float phi = i == SEG ? 0.f : TAU * i / SEG, s = lerp(s0, s1, float(j) / rows);
            // Sub-millimetre worn-surface undulation, fading to zero at band edges.
            float edge = smoothstep(0, .02f, s - s0) * smoothstep(0, .02f, s1 - s);
            auto h = [&](float a, float d) {
                return wave * edge * (std::sin(7 * a + 61 * d) + .7f * std::sin(23 * a - 94 * d + 1.3f) + .45f * std::sin(41 * a + 170 * d + 2.1f));
            };
            Vert v = t.point(phi, s, h(phi, s));
            V du = t.point(phi + .002f, s, h(phi + .002f, s)).p - t.point(phi - .002f, s, h(phi - .002f, s)).p;
            V dv = t.point(phi, s + .0005f, h(phi, s + .0005f)).p - t.point(phi, s - .0005f, h(phi, s - .0005f)).p;
            V n = unit(cross(du, dv));
            if (dot(n, v.n) < 0) n = -n;
            m.add(v.p, n, {TAU * i / SEG * TYRE_R, s});
        }
        for (int j = 0; j < rows; j++) for (int i = 0; i < SEG; i++) {
            int a = base + j * (SEG + 1) + i;
            m.quad(a, a + 1, a + SEG + 2, a + SEG + 1, mat);
        }
    };
    // Inner wall carries one unbroken compound ring, printed flat. Radii are fitted to the onboard
    // reference; it shows no lettering or gaps there, unlike the outer wall.
    const float ringIn = t.radiusAt(.2515f, -1), ringOut = t.radiusAt(.2820f, -1);
    surface(0, ringIn, 14, SIDEWALL, 0);
    surface(ringIn, ringOut, 6, INNER_RING, 0);
    surface(ringOut, wallIn, 6, SHOULDER, 0);           // turns towards the lamps like the shoulder, so it shares its finish
    surface(wallIn, wearIn, 8, SHOULDER, 0);
    surface(wearIn, grainIn, 8, GRAIN, .00010f);
    surface(grainIn, grainOut, rear ? 18 : 12, TREAD, .00011f);
    surface(grainOut, wearOut, 6, GRAIN, .00010f);
    surface(wearOut, wallOut, 8, SHOULDER, 0);
    const float dust = t.radiusAt(.2025f, 1);           // brake dust settles inside the bead moulding
    surface(wallOut, dust, 19, SIDEWALL, 0);
    surface(dust, t.total, 5, WALL_DUST, 0);

    for (int side : {-1, 1}) {
        b.ring(.1945f, .0042f, .0013f, side, MOULD, 144);
        b.ring(.2025f, .0016f, .0005f, side, MOULD, 144);
        P2 edge, n;
        t.at(side > 0 ? wallOut : wallIn, edge, n);
        b.ring(edge.y - .0050f, .0018f, .0006f, side, SHOULDER, 144);     // double line at the tread seam, matte like the shoulder
        b.ring(edge.y, .0024f, .0008f, side, SHOULDER, 144);
    }

    // Outboard compound markings, 2018 layout: one long wordmark, one short opposite, and a broad arc on each
    // side between them. At speed the arcs blur into one clear ring and the wall inside it stays dark.
    b.print(wordmarkLong(), 0, PRINT_BASE, true, .00035f, MARKING, 4);
    b.print(wordmarkShort(), PI, ZERO_BASE, false, .00035f, MARKING, 5);
    for (float at : {-1.391f, 1.391f}) b.band(at, .761f, .2555f, .2818f, 1, .00030f, MARKING);
    // Moulded black data on both walls.
    const Glyphs size = smallText(rear ? "405/670-13" : "305/670-13"), type = smallText("TUBELESS"), radial = smallText("RADIAL"), rotation = smallText("ROTATION");
    for (int k = 0; k < 2; k++) {
        const float q = k * PI + .87f;
        b.text(size, q, .2080f, 1, .0085f, .00032f, MOULD, 1);
        b.text(k ? type : rotation, k * PI - .87f, .2080f, 1, .0070f, .00028f, MOULD, 1);
        b.text(size, k * PI, .2870f, -1, .0150f, .00040f, MOULD, 1);
        b.text(type, k * PI + PI / 2, .2290f, -1, .0120f, .00035f, MOULD, 1);
        b.text(radial, k * PI + PI / 4, .2300f, -1, .0090f, .00030f, MOULD, 1);
        b.text(rotation, k * PI - PI / 4, .2300f, -1, .0090f, .00030f, MOULD, 1);
    }
    // Scanned barcode label.
    {
        const float phi = 1.39f, r = .2360f;          // clear rubber inside an arc
        auto place = [&](float x, float y, float h) { return b.wall(phi, r, 1, x, y, h); };
        b.ribbon(rect(-.0225f, 0, .0225f, .0130f), place, .00020f, STICKER, .003f, 4);
        float x = -.0195f;
        for (int i = 0; x < .0185f && i < 40; i++) {
            float w = .0004f + .0009f * hash(900 + i);
            b.ribbon(rect(x, .0030f, x + w, .0115f), place, .00032f, STICKER_INK, .003f, 1);
            x += w + .0004f + .0008f * hash(700 + i);
        }
    }

    // Tread wear: lens-shaped smears following the rolling direction, denser near the shoulders.
    const float treadS = wearOut - wearIn, midS = .5f * (wearIn + wearOut);
    const int smears = rear ? 560 : 430;
    for (int i = 0; i < smears; i++) {
        float side = hash(i * 7 + 1) < .5f ? -1.f : 1.f, spread = std::pow(hash(i * 7 + 2), .62f);
        float s = midS + side * spread * treadS * .53f, phi = TAU * hash(i * 7 + 3);
        float length = .014f + .095f * std::pow(hash(i * 7 + 4), 1.6f), width = .0006f + .0034f * std::pow(hash(i * 7 + 5), 1.8f), skew = (hash(i * 7 + 6) - .5f) * .010f;
        int mat = hash(i * 7 + 9) < .62f ? SCUFF_LIGHT : SCUFF_DARK;
        const int n = 8, base = int(m.v.size());
        for (int k = 0; k <= n; k++) {
            float x = float(k) / n * 2 - 1, w = width * std::pow(std::max(0.f, 1 - x * x), .7f) * (.8f + .4f * hash(i * 53 + k));
            for (int e : {-1, 1}) {
                Vert v = t.point(phi + x * length / TYRE_R, s + skew * x + e * w, .00022f);
                m.add(v.p, v.n, {(phi + x * length / TYRE_R) * TYRE_R, s + e * w});
            }
        }
        for (int k = 0; k < n; k++) m.quad(base + 2 * k, base + 2 * k + 1, base + 2 * k + 3, base + 2 * k + 2, mat);
    }
    // Polished streaks: where the rubber has slid on the road it closes up and turns satin.
    for (int i = 0; i < 74; i++) {
        const float s = lerp(wearIn + .006f, wearOut - .006f, hash(i * 17 + 31001)), phi = TAU * hash(i * 17 + 31002);
        const float reach = .10f + .42f * std::pow(hash(i * 17 + 31003), 1.4f), width = .0012f + .0060f * std::pow(hash(i * 17 + 31004), 2.f);
        const float drift = (hash(i * 17 + 31005) - .5f) * .006f;
        const int n = 14, base = int(m.v.size());
        for (int k = 0; k <= n; k++) {
            const float x = float(k) / n * 2 - 1, w = width * std::pow(std::max(0.f, 1 - x * x), .5f) * (.55f + .9f * hash(i * 59 + k + 32000));
            for (int e : {-1, 1}) {
                const Vert v = t.point(phi + x * reach, s + drift * x + e * w, .00016f);
                m.add(v.p, v.n, {(phi + x * reach) * TYRE_R, s + drift * x + e * w});
            }
        }
        for (int k = 0; k < n; k++) m.quad(base + 2 * k, base + 2 * k + 1, base + 2 * k + 3, base + 2 * k + 2, POLISH);
    }
    // Wall scuffs: families of near-parallel hairlines from kerbs and handling, crossing the print,
    // plus loose single scratches. Most sit high on the outer wall, a few on the inner.
    for (int i = 0; i < 132; i++) {
        const int family = i < 104 ? i / 13 : 100 + i, side = family == 3 || family == 6 || i % 9 == 8 ? -1 : 1;
        const bool single = i >= 104;
        const float r0 = single ? lerp(.215f, .305f, hash(family * 19 + 41001)) : lerp(.276f, .306f, hash(family * 19 + 41001));
        const float phi = TAU * hash(family * 19 + 41002) + (single ? 0 : (hash(i * 19 + 41003) - .5f) * .34f);
        const float lean = (hash(family * 19 + 41004) - .5f) * (single ? .055f : .022f), reach = (.010f + .060f * std::pow(hash(i * 19 + 41005), 1.7f)) / r0;
        const float s = t.radiusAt(r0, side) + (single ? 0 : (hash(i * 19 + 41006) - .5f) * .018f), width = .00014f + .00042f * std::pow(hash(i * 19 + 41007), 2.f);
        const int n = 6, base = int(m.v.size());
        for (int k = 0; k <= n; k++) {
            const float x = float(k) / n * 2 - 1, w = width * std::sqrt(std::max(0.f, 1 - x * x)) * (.6f + .8f * hash(i * 61 + k + 42000));
            for (int e : {-1, 1}) {
                const Vert v = t.point(phi + x * reach, s + lean * x * reach + e * w, .00044f);
                m.add(v.p, v.n, {(phi + x * reach) * r0, s + e * w});
            }
        }
        for (int k = 0; k < n; k++) m.quad(base + 2 * k, base + 2 * k + 1, base + 2 * k + 3, base + 2 * k + 2, WALL_SCRATCH);
    }
    // Graining: short raised ridges lying across the rolling direction, in the two edge bands.
    const int ridges = rear ? 900 : 760;
    for (int i = 0; i < ridges; i++) {
        const bool inner = hash(i * 13 + 21001) < .64f;
        const float lo = inner ? wearIn : grainOut, hi = inner ? grainIn : wearOut;
        const float s = lerp(lo + .004f, hi - .002f, hash(i * 13 + 21002)), phi = TAU * hash(i * 13 + 21003);
        const float reach = .0022f + .0062f * hash(i * 13 + 21004), width = .0005f + .0008f * hash(i * 13 + 21005);
        const float height = .00025f + .00035f * hash(i * 13 + 21006), bow = (hash(i * 13 + 21007) - .5f) * .0050f;
        const int n = 5, base = int(m.v.size());
        for (int k = 0; k <= n; k++) {
            const float x = float(k) / n * 2 - 1, taper = std::sqrt(std::max(0.f, 1 - x * x));
            for (int e = -1; e <= 1; e++) {
                const float a = phi + (bow * x * x + e * width * taper) / TYRE_R;
                Vert v = t.point(a, s + reach * x, .00006f + (e ? 0.f : height * taper));
                const V along = polar(phi + PI / 2, 1, 0);
                m.add(v.p, unit(v.n + along * (e * .75f)), {a * TYRE_R, s + reach * x});
            }
        }
        for (int k = 0; k < n; k++) for (int e = 0; e < 2; e++) {
            const int q = base + 3 * k + e;
            m.quad(q, q + 1, q + 4, q + 3, hash(i * 13 + 21009) < .5f ? GRAIN : SCUFF_DARK);
        }
    }
    // Rubber pick-up: rolled crumbs stuck to the shoulders.
    // One in four has rolled into a string, lying across the direction of travel.
    for (int i = 0; i < 180; i++) {
        const bool string = i % 4 == 0;
        float side = hash(i * 11 + 5003) < .42f ? 1.f : -1.f, q = hash(i * 11 + 5001);
        float s = midS + side * treadS * (.36f + .21f * q), phi = TAU * hash(i * 11 + 5002);
        float len0 = (string ? .0028f : .0009f) + (string ? .0052f : .0026f) * std::pow(hash(i * 11 + 5004), 2.2f), wid = string ? .0005f + .0005f * hash(i * 11 + 5005) : len0 * (.35f + .3f * hash(i * 11 + 5005)), turn = (hash(i * 11 + 5006) - .5f) * 1.6f + (string ? PI / 2 : 0);
        Vert c = t.point(phi, s, 0);
        V along = polar(phi + PI / 2, 1, 0), acrossDir = unit(cross(c.n, along));
        V a = along * std::cos(turn) + acrossDir * std::sin(turn), d = cross(c.n, a);
        grid(m, 8, 4, [&](float u, float v) {
            float th = (v - .5f) * PI, k = 1 + .22f * std::sin(TAU * u * 2 + i) * std::cos(th) + .16f * std::sin(TAU * u * 3 + 2.f * i) * std::cos(th);
            return c.p + a * (len0 * k * std::cos(th) * std::cos(TAU * u)) + d * (wid * k * std::cos(th) * std::sin(TAU * u)) + c.n * (wid * .55f * std::sin(th) + wid * .25f);
        }, CRUMB, .01f, .005f);
    }
    // Wear-depth indicator holes.
    for (int i = 0; i < 4; i++) for (int j = -1; j <= 1; j++) {
        float phi = TAU * (i + .13f) / 4, s = midS + j * treadS * .36f;
        const int n = 20, base = m.add(t.point(phi, s, .00020f).p, t.point(phi, s, 0).n, {0, 0});
        for (int k = 0; k <= n; k++) {
            float a = TAU * k / n;
            Vert v = t.point(phi + .0016f * std::cos(a) / TYRE_R, s + .0016f * std::sin(a), .00020f);
            m.add(v.p, v.n, {.0016f * std::cos(a), .0016f * std::sin(a)});
        }
        for (int k = 0; k < n; k++) m.face(base, base + 1 + k, base + 2 + k, DIMPLE);
    }
    return m;
}

// ---------------------------------------------------------------------------------------
// Rotating metal and carbon: rim, spokes, nut, disc
// ---------------------------------------------------------------------------------------
// Half width over the lips: 348.0 / 429.3 mm mounting width plus a 9 mm lip each side.
float lipOf(bool rear) { return rear ? .2237f : .1830f; }
// Inboard face of the brake can.
float backOf(bool rear) { return rear ? -.2117f : -.1950f; }

template <class C, class S>
void loft(Mesh& m, int around, int along, C centre, S section, V refA, int mat, float girth, float length) {
    // centre(t) -> point, section(u,t) -> offset (x along refA-ish, y along the binormal)
    grid(m, around, along, [&](float u, float t) {
        float t0 = std::max(0.f, t - .01f), t1 = std::min(1.f, t + .01f);
        V d = unit(centre(t1) - centre(t0)), a = unit(refA - d * dot(refA, d)), b = cross(d, a);
        P2 q = section(u, t);
        return centre(t) + a * q.x + b * q.y;
    }, mat, girth, length);
}

Mesh buildRotor(bool rear) {
    Mesh m;
    const float L = lipOf(rear);
    // Rim: outer lip, teal pinstripe on the lip face, deep barrel, inner lip.
    // The reference shows teal over the whole visible lip, straight against the tyre.
    std::vector<P2> lip = {{L - .0155f, .1688f}, {L - .0145f, .1748f}, {L - .0105f, .1782f}, {L - .0055f, .1790f}};
    std::vector<P2> stripe = {{L - .0055f, .1790f}, {L - .0015f, .1770f}, {L, .1733f}, {L - .0012f, .1696f}, {L - .0028f, .1679f}, {L - .0050f, .1664f}};
    std::vector<P2> barrel = {{L - .0050f, .1664f}, {L - .0120f, .1648f}, {L - .0250f, .1632f}, {L - .0450f, .1620f}, {L - .0800f, .1604f}, {0, .1592f},
        {-L + .0600f, .1592f}, {-L + .0300f, .1606f}, {-L + .0120f, .1640f}, {-L + .0040f, .1673f}, {-L, .1728f}, {-L + .0015f, .1770f},
        {-L + .0055f, .1790f}, {-L + .0105f, .1782f}, {-L + .0145f, .1748f}, {-L + .0155f, .1688f}};
    revolve(m, catmull(lip, 4), 240, {RIM_EDGE}, 1);
    revolve(m, catmull(stripe, 3), 240, {TEAL}, 1);
    revolve(m, catmull(barrel, 2), 180, {RIM}, 1);

    // Ten Y spokes. Stem and forks overlap inside the metal so the junction is filled.
    const float hubO = L - .078f, rimO = L - .034f;
    auto offsetAt = [&](float r) { float t = clamp01((r - .034f) / .130f); return lerp(hubO, rimO, t) + .010f * std::sin(PI * t); };
    for (int k = 0; k < 10; k++) {
        const float phi = TAU * k / 10;
        auto path = [&](float r, float sweep) { return polar(phi + sweep, r, offsetAt(r)); };
        const V tangent = polar(phi + PI / 2, 1, 0);
        loft(m, 24, 9, [&](float t) { return path(lerp(.034f, .108f, t), 0); }, [&](float u, float t) {
            float w = lerp(.0112f, .0084f, smoothstep(0, .6f, t)) + .0034f * smoothstep(.6f, 1, t), d = lerp(.0125f, .0088f, t);
            return superellipse(u, w, d, 4.2f);
        }, tangent, RIM, .06f, .074f);
        for (int e : {-1, 1}) loft(m, 20, 11, [&](float t) {
            float r = lerp(.094f, .1665f, t);
            return path(r, e * (.030f + .128f * smoothstep(0, 1, t) * (.35f + .65f * t)));
        }, [&](float u, float t) {
            float flare = smoothstep(.78f, 1, t);
            return superellipse(u, lerp(.0068f, .0060f, t) + .0062f * flare, lerp(.0084f, .0072f, t) + .0050f * flare, 4.0f);
        }, tangent, RIM, .04f, .072f);
    }
    // Hub flange behind the nut, with drive-peg heads between spokes.
    revolve(m, catmull({{hubO - .016f, .052f}, {hubO + .002f, .0515f}, {hubO + .0085f, .0480f}, {hubO + .0105f, .0420f}, {hubO + .0100f, .0310f}}, 3), 120, {RIM}, 1);
    for (int k = 0; k < 10; k++) {
        V c = polar(TAU * (k + .5f) / 10, .0445f, hubO + .0095f);
        grid(m, 20, 6, [&](float u, float v) {
            float th = v * PI / 2;
            return c + V{.0033f * std::cos(th) * std::cos(TAU * u), .0022f * std::sin(th), .0033f * std::cos(th) * std::sin(TAU * u)};
        }, STEEL_PART, .02f, .005f, 0);
    }
    // Single castellated nut: twelve lugs on the crown, conical flank, open socket.
    const float N0 = hubO + .0095f, N1 = N0 + .027f;
    grid(m, 240, 13, [&](float u, float v) {
        float c = std::cos(TAU * u * 12), lug = smoothstep(-.35f, .35f, c), up = smoothstep(.42f, .50f, v);
        float r = lerp(.0360f, .0305f, smoothstep(0, .42f, v)) - .0036f * (1 - lug) * up;
        float bevel = smoothstep(.93f, 1, v);
        return polar(TAU * u, r - .0022f * bevel, lerp(N0, N1, v));
    }, NUT, .21f, .03f, 0);
    grid(m, 240, 3, [&](float u, float v) {
        float lug = smoothstep(-.35f, .35f, std::cos(TAU * u * 12));
        return polar(TAU * u, lerp(.0283f - .0036f * (1 - lug), .0205f, v), N1 - .0006f * v);
    }, NUT, .18f, .01f, 0);
    revolve(m, {{N1 - .0006f, .0205f}, {N1 - .0022f, .0192f}, {N1 - .0230f, .0186f}}, 96, {NUT, SOCKET}, 1);
    revolve(m, {{N1 - .0230f, .0186f}, {N1 - .0230f, .0060f}, {N1 - .0170f, .0050f}, {N1 - .0165f, .0001f}}, 64, {SOCKET, AXLE_END, AXLE_END}, 1);
    revolve(m, {{N0 + .0004f, .0372f}, {N0 + .0030f, .0372f}, {N0 + .0034f, .0355f}}, 120, {TEAL}, 1);
    for (int e : {0, 1}) {     // spring-loaded nut retainers
        V c = polar(PI * e + .4f, .0196f, N1 - .0075f);
        grid(m, 16, 10, [&](float u, float v) {
            float th = (v - .5f) * PI;
            return c + V{.0026f * std::cos(th) * std::cos(TAU * u), .0046f * std::sin(th), .0026f * std::cos(th) * std::sin(TAU * u)};
        }, STEEL_PART, .02f, .01f);
    }

    // Carbon disc with three rows of radial vents, floating on a titanium bell.
    const float D = L - .125f, T = .016f;
    revolve(m, {{D - T, .0790f}, {D - T, .1378f}, {D - T + .0012f, .1390f}, {D + T - .0012f, .1390f}, {D + T, .1378f}, {D + T, .0790f}, {D + T - .001f, .0780f}, {D - T + .001f, .0780f}, {D - T, .0790f}}, 160, {DISC}, 1);
    for (int row = 0; row < 3; row++) for (int k = 0; k < 90; k++) {
        float phi = TAU * (k + .5f * (row & 1)) / 90, o = D + (row - 1) * .0098f;
        V c = polar(phi, .13915f, o), a = polar(phi + PI / 2, 1, 0), n = polar(phi, 1, 0);
        int base = m.add(c, n, {0, 0});
        for (int i = 0; i <= 12; i++) {
            float q = TAU * i / 12;
            m.add(c + a * (.0026f * std::cos(q)) + V{0, .0026f * std::sin(q), 0}, n, {.0026f * std::cos(q), .0026f * std::sin(q)});
        }
        for (int i = 0; i < 12; i++) m.face(base, base + 1 + i, base + 2 + i, DISC_HOLE);
    }
    revolve(m, catmull({{D + .0100f, .0800f}, {D + .0130f, .0740f}, {D + .0170f, .0660f}, {D + .0270f, .0560f}, {hubO - .014f, .0500f}}, 3), 96, {TITANIUM}, 1);
    for (int k = 0; k < 12; k++) {
        float phi = TAU * k / 12;
        V c = polar(phi, .0775f, D);
        grid(m, 18, 8, [&](float u, float v) {
            float edge = smoothstep(0, .12f, v) * smoothstep(0, .12f, 1 - v);
            return c + V{(.0040f + .0016f * edge) * std::cos(TAU * u), lerp(-.0190f, .0190f, v), (.0040f + .0016f * edge) * std::sin(TAU * u)};
        }, TITANIUM, .03f, .04f);
    }
    return m;
}

// ---------------------------------------------------------------------------------------
// Non-rotating assembly that steers with the wheel: caliper, drum, duct, winglets, horn
// ---------------------------------------------------------------------------------------
// Aerofoil strip from a to b. chord is the full chord vector at the root.
void vane(Mesh& m, V a, V b, V chordA, V chordB, float thick, float camber, float curl, int mat) {
    grid(m, 30, 12, [&](float u, float t) {
        float x = .5f * (1 - std::cos(TAU * u)), side = u < .5f ? 1.f : -1.f;   // 0 = leading edge
        float body = thick * 2.6f * (.2969f * std::sqrt(x) - .126f * x - .3516f * x * x + .2843f * x * x * x - .0980f * x * x * x * x);
        V chord = mix(chordA, chordB, t), n = unit(cross(chord, b - a));
        if (n.z < 0) n = -n;
        V base = mix(a, b, t) + V{0, 0, curl * t * t};
        return base + chord * (.5f - x) + n * (camber * 4 * x * (1 - x) + side * std::max(body, .00035f));
    }, mat, 2 * len(chordA), len(b - a));
}

Mesh buildUpright(bool rear) {
    Mesh m;
    const float L = lipOf(rear), D = L - .125f, back = backOf(rear);
    // Drum: carbon can around the disc, open to the spokes, closed inboard.
    std::vector<P2> outside = {{L - .0980f, .1535f}, {L - .1000f, .1548f}, {L - .1100f, .1550f}, {-L * .5f, .1550f}, {back + .016f, .1545f}, {back + .0060f, .1520f},
        {back, .1450f}, {back - .0030f, .1340f}, {back - .0060f, .1100f}, {back - .0105f, .0750f}, {back - .0120f, .0420f}, {back - .0120f, .0002f}};
    std::vector<P2> inside = {{L - .0980f, .1535f}, {L - .0990f, .1512f}, {L - .1100f, .1505f}, {D, .1500f}, {D - .040f, .1495f}, {D - .0460f, .1400f}, {D - .0465f, .0300f}};
    revolve(m, catmull(outside, 3), 180, {DRUM}, -1);
    revolve(m, catmull(inside, 2), 120, {DRUM_INNER}, 1);
    // Raised bolted band round the back plate.
    revolve(m, {{back - .0085f, .0980f}, {back - .0125f, .0970f}, {back - .0135f, .0900f}, {back - .0120f, .0830f}}, 160, {DRUM}, -1);
    for (int k = 0; k < 14; k++) {
        V c = polar(TAU * k / 14, .0905f, back - .0132f);
        grid(m, 16, 5, [&](float u, float v) {
            float th = v * PI / 2;
            return c + V{.0030f * std::cos(th) * std::cos(TAU * u), -.0019f * std::sin(th), .0030f * std::cos(th) * std::sin(TAU * u)};
        }, TITANIUM, .02f, .004f);
    }

    // Six-piston caliper straddling the disc, behind the axle.
    const float mid = -1.72f, span = .62f;
    for (int e : {-1, 1}) grid(m, 40, 26, [&](float u, float v) {
        float end = std::pow(std::max(0.f, 1 - std::pow(std::abs(2 * v - 1), 7.f)), .5f);
        P2 q = superellipse(u, .0255f * (.35f + .65f * end), .0135f * (.45f + .55f * end), 4);
        return polar(mid + (v * 2 - 1) * span, .1190f + q.x, D + e * .0325f + q.y);
    }, CALIPER, .08f, .15f);
    for (int k = -1; k <= 1; k++) {
        grid(m, 28, 14, [&](float u, float v) {         // bridges over the disc edge
            P2 q = superellipse(u, .0115f, .0030f, 4);
            return polar(mid + k * .44f + q.x / .144f, .1446f + q.y, D + (v * 2 - 1) * .0400f);
        }, CALIPER, .03f, .08f);
        grid(m, 40, 8, [&](float u, float v) {          // piston caps
            float a = v * .5f * PI, r = .0150f * std::cos(a * .98f);
            return polar(mid + k * .37f, .1180f, D + .0445f + .0040f * std::sin(a)) + V{r * std::cos(TAU * u), 0, r * std::sin(TAU * u)};
        }, PISTON, .09f, .02f);
    }

    if (!rear) {
        // Inlet scoop on the leading side: outer skin, rolled lip, dark throat.
        grid(m, 56, 34, [&](float u, float v) {
            float t = v < .62f ? v / .62f : 1 - (v - .62f) / .38f;    // 0 at drum, 1 at mouth
            float wall = v < .56f ? 0 : v > .68f ? 1 : smoothstep(.56f, .68f, v);
            float x = lerp(-.030f, .152f, t) + .004f * std::sin(PI * clamp01((v - .56f) / .12f));
            float grow = smoothstep(0, 1, t);
            P2 q = superellipse(u, lerp(.0190f, .0335f, grow) - .0034f * wall, lerp(.0760f, .0920f, grow) - .0034f * wall, 3.6f);
            return V{x, lerp(back - .010f, back - .0525f, smoothstep(0, .8f, t)) + q.x, lerp(.014f, .036f, t) + q.y};
        }, DRUM, .45f, .30f, 0);
        grid(m, 48, 4, [&](float u, float v) {          // radiator-style mesh blanking deep in the throat
            P2 q = superellipse(u, .0270f * (1 - v), .0835f * (1 - v), 3.6f);
            return V{.060f, lerp(back - .010f, back - .0525f, .75f) + q.x, .025f + q.y};
        }, DUCT_DARK, .3f, .05f, 1);
        for (int k = 0; k < 2; k++) {                    // mouth splitters
            float z = .036f + (k ? .031f : -.031f);
            vane(m, {.118f, back - .0845f, z}, {.118f, back - .0205f, z}, {.055f, 0, 0}, {.055f, 0, 0}, .0030f, 0, 0, DRUM);
        }
        // Two stacked winglets between the lower wishbone and the 160 mm limit for duct parts.
        for (int k = 0; k < 2; k++) {
            const float z = -.1480f + .0110f * k, reach = back - .0725f - .0045f * k;
            vane(m, {-.004f - .004f * k, back + .004f, z + .006f}, {-.020f - .004f * k, reach, z}, {.092f, .004f, -.006f}, {.080f, .020f, -.008f}, .0030f, .0050f, -.002f, DRUM);
        }
        vane(m, {-.022f, back - .0760f, -.1555f}, {-.034f, back - .0830f, -.1260f}, {.084f, .020f, 0}, {.074f, .014f, 0}, .0026f, .0040f, 0, DRUM);
        // Horn carrying the raised upper wishbone joint.
        loft(m, 36, 18, [&](float t) { return V{lerp(-.004f, -.015f, t), lerp(back - .004f, back - .0285f, smoothstep(0, 1, t)) , lerp(.090f, .186f, t)}; }, [&](float u, float t) {
            float close = std::sqrt(std::max(0.f, 1 - std::pow(clamp01((t - .82f) / .18f), 2.f)));
            return superellipse(u, lerp(.046f, .024f, smoothstep(0, .8f, t)) * std::max(close, .03f), lerp(.0100f, .0125f, t) * std::max(close, .03f), 2.6f);
        }, {1, 0, 0}, DRUM, .14f, .11f);
        // Dark entry pocket and rolled collar where the lower wishbone passes into the can, long
        // enough for the arm's sweep across the back plate at full lock.
        auto pocket = [&](float a, float k, float y) { P2 q = superellipse(a, .078f * k, .0215f * k, 3.2f); return V{-.012f + q.x, y, -.1040f + q.y}; };
        grid(m, 48, 3, [&](float u, float v) { return pocket(u, std::max(1 - v, .001f), back - .0146f); }, DUCT_DARK, .17f, .02f, 1);
        grid(m, 64, 8, [&](float u, float v) { float a = PI * v; return pocket(u, 1 + .16f * (v - .5f), back - .0060f - .0112f * std::sin(a)); }, DRUM, .20f, .03f);
        // Steering arm boss.
        loft(m, 24, 10, [&](float t) { return V{lerp(.070f, .116f, t), lerp(back + .004f, back - .0105f, t), lerp(-.092f, -.111f, t)}; }, [&](float u, float t) {
            return superellipse(u, lerp(.020f, .0120f, t), lerp(.022f, .0110f, t), 2.5f);
        }, {0, 0, 1}, TITANIUM, .06f, .05f);
    } else {
        // Vertical inlet close to the wall and two vane cascades filling the tyre/diffuser gap.
        grid(m, 56, 32, [&](float u, float v) {
            float t = v < .62f ? v / .62f : 1 - (v - .62f) / .38f, wall = smoothstep(.56f, .68f, v), grow = smoothstep(0, 1, t);
            float x = lerp(-.010f, .150f, t) + .004f * std::sin(PI * clamp01((v - .56f) / .12f));
            P2 q = superellipse(u, lerp(.0150f, .0245f, grow) - .0030f * wall, lerp(.0600f, .0880f, grow) - .0030f * wall, 3.4f);
            return V{x, lerp(back - .010f, back - .0425f, smoothstep(0, .8f, t)) + q.x, lerp(.030f, .070f, t) + q.y};
        }, DRUM, .40f, .28f, 0);
        grid(m, 48, 4, [&](float u, float v) {
            P2 q = superellipse(u, .0185f * (1 - v), .0780f * (1 - v), 3.4f);
            return V{.066f, lerp(back - .010f, back - .0425f, .78f) + q.x, .052f + q.y};
        }, DUCT_DARK, .3f, .04f, 1);
        // Rows leave gaps for the lower wishbone and toe link; those below the diffuser roofline
        // stop short of its edge.
        for (float z : {-.100f, -.080f, -.060f, -.004f, .018f, .040f}) {
            const bool low = z < -.03f;
            // The can sits inside the rim here, so roots stay within its radius and widen inboard.
            const float x = -std::min(.096f, std::sqrt(.150f * .150f - z * z) - .0260f), reach = back - (low ? .0225f : .0740f);
            vane(m, {x, back + .006f, z + (low ? .003f : .009f)}, {x - .012f, reach, z}, {.045f, .004f, -.012f}, {.066f, .012f, -.024f}, .0030f, .0070f, .003f, DRUM);
        }
        for (float z : {-.096f, -.073f, -.050f}) vane(m, {.080f, back + .006f, z + .003f}, {.084f, back - .0225f, z}, {.046f, -.002f, -.006f}, {.062f, -.010f, -.011f}, .0028f, .0055f, .002f, DRUM);
        vane(m, {-.098f, back - .0215f, -.112f}, {-.112f, back - .0215f, -.052f}, {.072f, .004f, 0}, {.066f, .004f, 0}, .0026f, .0020f, 0, DRUM);
        // Upright extension for the upper wishbone and pullrod.
        loft(m, 36, 18, [&](float t) { return V{lerp(0, -.012f, t), lerp(back - .004f, back - .0125f, smoothstep(0, 1, t)), lerp(.080f, .160f, t)}; }, [&](float u, float t) {
            float close = std::sqrt(std::max(0.f, 1 - std::pow(clamp01((t - .82f) / .18f), 2.f)));
            return superellipse(u, lerp(.052f, .032f, smoothstep(0, .8f, t)) * std::max(close, .03f), .0120f * std::max(close, .03f), 2.6f);
        }, {1, 0, 0}, DRUM, .15f, .10f);
    }
    return m;
}

// ---------------------------------------------------------------------------------------
// Placement
// ---------------------------------------------------------------------------------------
struct Affine {
    V x, y, z, o;
    V dir(V d) const { return x * d.x + y * d.y + z * d.z; }
    V operator()(V p) const { return dir(p) + o; }
};
struct Corner {
    bool rear;
    int side;                   // +1 left, -1 right
    float spin, steer, camber, deflection, ay, ax;
    V centre, lower, axis;      // wheel centre, kingpin point and unit axis (left-type, ground frame)
    const Pose& pose;
    float cs, sn, cc, sc;

    Corner(const Pose& p, bool rear, int side) : rear(rear), side(side), pose(p) {
        spin = std::fmod(rear ? p.spinR : p.spinF, TAU);
        steer = rear ? 0 : (side > 0 ? p.frontL : -p.frontR);
        camber = (rear ? 1.8f : 3.4f) * PI / 180;
        ay = std::clamp(p.ay * side, -45.f, 45.f);
        ax = std::clamp(p.ax, -55.f, 25.f);
        // Loaded deflection: static, aero load with speed, then lateral and longitudinal transfer.
        float aero = std::min(1.f, p.speed * p.speed / 8100.f);
        deflection = (rear ? .0080f : .0070f) + .0045f * aero - .0000700f * ay + (rear ? 1.f : -1.f) * .0000450f * ax;
        deflection = std::clamp(deflection, .0035f, .0170f);
        centre = rear ? V{-3.725f, .772f, TYRE_R} : V{0, .814f, TYRE_R};     // 2.000 m over the tyres on both axles
        lower = rear ? V{-3.720f, .5938f, .213f} : V{.010f, .6300f, .215f};
        axis = rear ? V{0, 0, 1} : unit(V{-.015f, .5905f, .515f} - lower);
        cs = std::cos(spin); sn = std::sin(spin); cc = std::cos(camber); sc = std::sin(camber);
        // Drop the hub so the crown circle sits exactly `deflection` below the road.
        V a = dir({0, 1, 0});
        float low = steered(centre).z - TYRE_R * std::sqrt(std::max(0.f, 1 - a.z * a.z));
        lift = -deflection - low;
        hub = {dir({1, 0, 0}), dir({0, 1, 0}), dir({0, 0, 1}), ground({})};
        car = {normalToCar({1, 0, 0}), normalToCar({0, 1, 0}), normalToCar({0, 0, 1}), toCar({})};
        lateral = unit(V{hub.y.x, hub.y.y, 0});     // bulge stays parallel to the road
    }
    float lift = 0;
    Affine hub, car;            // unspun wheel -> ground, left-type ground -> car
    V lateral;
    V rolled(V p) const { return {p.x * cs + p.z * sn, p.y, p.z * cs - p.x * sn}; }              // +spin: top moves forward
    V cambered(V p) const { return {p.x, p.y * cc - p.z * sc, p.y * sc + p.z * cc}; }            // top leans inboard
    V steered(V p) const { return lower + rot(p - lower, axis, steer); }
    V dir(V d) const { return rot(cambered(d), axis, steer); }                                   // canonical, already spun
    V ground(V p) const { V q = steered(centre + cambered(p)); q.z += lift; return q; }
    V toCar(V g) const {
        g.y *= side;
        return dirToCar(V{g.x, g.y, g.z - pose.heave});
    }
    V dirToCar(V d) const { return rot(rot(d, {0, 1, 0}, pose.pitch), {1, 0, 0}, -pose.roll); }
    V normalToCar(V n) const { n.y *= side; return dirToCar(n); }
    // Carcass deformation: the casing under the rim compresses onto the road, the wall
    // bulges, and the patch shears toward the ground force.
    V deform(V p) const {
        V g = hub(p);
        float r = std::hypot(p.x, p.z);
        if (p.z > -.05f || r < .18f) return g;
        const float w = smoothstep(.186f, .312f, r), half = sectionOf(rear);
        // Each strip of tread flattens by its own depth below the road, so a rounded crown still
        // lays down a full patch. The wall bulge follows the load on the centre line.
        auto depth = [&](float R) { const float z = hub({p.x / r * R, p.y, p.z / r * R}).z, k = .0022f; return .5f * (-z + std::sqrt(z * z + k * k)); };
        const float push = depth(TYRE_R - crownDrop(p.y, rear)), load = depth(TYRE_R);
        const float below = smoothstep(.25f, 1, -p.z / r);
        g.z += push * w;
        float bulge = load * .75f * 4 * w * (1 - w) * std::copysign(smoothstep(.35f, .95f, std::abs(p.y) / half), p.y);
        g += lateral * bulge;
        float shear = w * below * below;
        g.y += shear * ay * (rear ? .00020f : .00024f);
        g.x += shear * ax * (rear ? .00012f : .00010f);
        g.z = std::max(g.z, 0.f);
        return g;
    }
};

void emit(Scene& s, const Mesh& m, const std::vector<Vert>& v, const std::array<int, SLOTS>& mats, bool mirror) {
    const size_t first = s.tris.size();
    s.tris.resize(first + m.t.size());
    Tri* out = s.tris.data() + first;
    for (const auto& f : m.t) *out++ = {v[f.a], v[mirror ? f.c : f.b], v[mirror ? f.b : f.c], mats[f.m]};
}

void emitTyre(Scene& s, const Mesh& m, const Corner& c, const std::array<int, SLOTS>& mats) {
    std::vector<Vert> out(m.v.size());
    for (size_t i = 0; i < m.v.size(); i++) {
        V p = c.rolled(m.v[i].p), n = c.rolled(m.v[i].n);
        V g = c.deform(p), q = c.hub.dir(n);
        if (p.z < -.05f) {                  // re-derive the normal through the deformation
            V a = unit(cross(n, std::abs(n.y) < .8f ? V{0, 1, 0} : V{1, 0, 0})), b = cross(n, a);
            const float e = 4e-4f;
            V d = cross(c.deform(p + a * e) - c.deform(p - a * e), c.deform(p + b * e) - c.deform(p - b * e));
            if (dot(d, d) > 1e-18f) { d = unit(d); q = dot(d, q) < 0 ? -d : d; }
        }
        out[i] = {c.car(g), c.car.dir(q), m.v[i].uv};
    }
    emit(s, m, out, mats, c.side < 0);
}

void emitRigid(Scene& s, const Mesh& m, const Corner& c, bool spins, const std::array<int, SLOTS>& mats) {
    auto image = [&](V d) { return c.car.dir(c.hub.dir(spins ? c.rolled(d) : d)); };
    const Affine a{image({1, 0, 0}), image({0, 1, 0}), image({0, 0, 1}), c.car(c.hub.o)};
    std::vector<Vert> out(m.v.size());
    for (size_t i = 0; i < m.v.size(); i++) out[i] = {a(m.v[i].p), a.dir(m.v[i].n), m.v[i].uv};
    emit(s, m, out, mats, c.side < 0);
}

// Streamwise teardrop arm between a (inboard) and b (outboard). `thick` is the true maximum
// thickness; 2018 rules cap chord / thickness at 3.5 (technical regulations, article 10.3.1c).
void arm(Mesh& m, V a, V b, float chord, float thick, int mat, float tilt = -.05f) {
    V d = unit(b - a), x = unit(V{1, 0, tilt}), n = unit(cross(d, x));
    if (n.z < 0) n = -n;
    grid(m, 36, 26, [&](float u, float t) {
        float s = .5f * (1 - std::cos(TAU * u)), sgn = u < .5f ? 1.f : -1.f;
        float ends = smoothstep(0, .10f, t) * smoothstep(0, .12f, 1 - t);
        float c = chord * lerp(.55f, 1, ends), h = thick * lerp(1.15f, 1, ends);
        float body = h * 5.f * (.2969f * std::sqrt(s) - .126f * s - .3516f * s * s + .2843f * s * s * s - .1036f * s * s * s * s);
        return mix(a, b, t) + x * (c * (.40f - s)) + n * (sgn * body);
    }, mat, 2.1f * chord, len(b - a));
}
void ball(Mesh& m, V c, float r, int mat) {
    grid(m, 28, 16, [&](float u, float v) {
        float th = (v - .5f) * PI;
        return c + V{std::cos(th) * std::cos(TAU * u), std::cos(th) * std::sin(TAU * u), std::sin(th)} * r;
    }, mat, .06f, .03f);
}
template <class C>
void hose(Mesh& m, C path, float r, int mat, int along, float length) {
    loft(m, 14, along, path, [&](float u, float) { return superellipse(u, r, r, 2); }, {.31f, .22f, .92f}, mat, TAU * r, length);
}
void rod(Mesh& m, V a, V b, float r, int mat) {
    V d = unit(b - a), u = unit(cross(d, std::abs(d.z) < .8f ? V{0, 0, 1} : V{1, 0, 0})), w = cross(d, u);
    grid(m, 32, 6, [&](float q, float t) {
        float e = smoothstep(0, .08f, t) * smoothstep(0, .08f, 1 - t);
        return mix(a, b, t) + (u * std::cos(TAU * q) + w * std::sin(TAU * q)) * (r * lerp(.82f, 1, e));
    }, mat, TAU * r, len(b - a));
}

// Inboard ends are car-local and buried in the skin of body.cpp; outboard ends are left-type
// ground points on the upright. wheels_mount_test.cpp checks both against the real meshes.
struct Link { const char* name; V in, out; bool steers; float chord, thick, joint; };
const V FRONT_HOSE{-.026f, .6055f, .455f};
const Link FRONT_LINKS[] = {
    {"front upper wishbone fwd", {.170f, .078f, .490f}, {-.015f, .5905f, .515f}, false, .058f, .0170f, .0150f},
    {"front upper wishbone aft", {-.420f, .168f, .512f}, {-.015f, .5905f, .515f}, false, .058f, .0170f, .0150f},
    {"front lower wishbone fwd", {.168f, .062f, .386f}, {.010f, .6300f, .215f}, false, .064f, .0185f, .0170f},
    {"front lower wishbone aft", {-.450f, .150f, .376f}, {.010f, .6300f, .215f}, false, .064f, .0185f, .0170f},
    {"front pushrod", {-.060f, .090f, .540f}, {-.004f, .6105f, .236f}, false, .046f, .0150f, .0140f},
    {"front track rod", {.250f, .066f, .420f}, {.116f, .6085f, .224f}, true, .044f, .0130f, .0125f}};
const Link REAR_LINKS[] = {
    {"rear upper wishbone fwd", {-3.250f, .140f, .420f}, {-3.737f, .5478f, .492f}, false, .066f, .0192f, .0165f},
    {"rear upper wishbone aft", {-3.800f, .090f, .460f}, {-3.737f, .5478f, .492f}, false, .066f, .0192f, .0165f},
    {"rear lower wishbone fwd", {-3.150f, .130f, .214f}, {-3.720f, .5938f, .213f}, false, .072f, .0208f, .0180f},
    {"rear lower wishbone aft", {-3.720f, .070f, .226f}, {-3.720f, .5938f, .213f}, false, .072f, .0208f, .0180f},
    {"rear pullrod", {-3.380f, .130f, .170f}, {-3.700f, .5418f, .462f}, false, .044f, .0150f, .0145f},
    {"rear toe link", {-3.880f, .070f, .300f}, {-3.845f, .5888f, .300f}, false, .048f, .0140f, .0140f}};

// Links join chassis pickups (fixed in the car frame) to the planted upright, so they are
// rebuilt per pose. Built left-type in the car frame, then mirrored.
void emitLinks(Scene& s, const Corner& c, const std::array<int, SLOTS>& mats) {
    Mesh m;
    auto outer = [&](V g, bool steers) {        // left-type ground point -> left-type car frame
        if (steers) g = c.steered(g);
        g.z += c.lift;
        V q = c.toCar(g);
        q.y *= c.side;
        return q;
    };
    for (const Link& l : c.rear ? REAR_LINKS : FRONT_LINKS) {
        const V end = outer(l.out, l.steers);
        arm(m, l.in, end, l.chord, l.thick, ARM);
        ball(m, end, l.joint, TITANIUM);
    }
    if (!c.rear) {
        const V exit = outer(FRONT_HOSE, true);
        for (int k = 0; k < 2; k++) hose(m, [&](float t) {      // brake line and sensor loom with steering slack
            V a = V{-.200f - .012f * k, .120f, .512f};
            return mix(a, exit + V{-.010f * k, 0, 0}, t) + V{-.030f * std::sin(PI * t), 0, (.016f + .005f * k) * std::sin(PI * t) * (1 - .4f * t)};
        }, k ? .0026f : .0038f, HOSE, 40, .5f);
    } else {
        // Driveshaft with convoluted boots at both joints.
        const V in{-3.660f, .090f, .320f}, hub = outer({-3.725f, .6038f, .330f}, false);
        rod(m, in, hub, .0210f, STEEL_PART);
        const V d = unit(hub - in);
        for (int e = 0; e < 2; e++) {
            const V u = unit(cross(d, {0, 0, 1})), w = cross(d, u);
            grid(m, 40, 30, [&](float q, float t) {
                float r = lerp(.0440f, .0235f, t) + .0028f * std::sin(TAU * 5 * t);
                V p = e ? hub - d * (.085f * t) : in + d * (.085f * t);
                return p + (u * std::cos(TAU * q) + w * std::sin(TAU * q)) * r;
            }, GAITER, .2f, .085f);
        }
        const V exit = outer({-3.760f, .5588f, .440f}, false);
        for (int k = 0; k < 2; k++) hose(m, [&](float t) {
            V a{-3.560f - .012f * k, .120f, .455f};
            return mix(a, exit, t) + V{0, 0, (.022f + .006f * k) * std::sin(PI * t)};
        }, k ? .0026f : .0038f, HOSE, 40, .5f);
    }
    for (auto& v : m.v) { v.p.y *= c.side; v.n.y *= c.side; }
    emit(s, m, m.v, mats, c.side < 0);
}

// Sidewall ink, linear RGB at a printable reflectance. Yellow follows the R:G:B of the hero's inner ring
// in the onboard frames, corrected for the grade and haze. Red follows the maker's 2018 product image.
// White is authored.
V markingColour(Compound c) {
    switch (c) {
    case Compound::Medium: return {.66f, .66f, .64f};
    case Compound::Supersoft: return {.58f, .0185f, .0128f};
    case Compound::Soft: break;
    }
    return {.62f, .56f, .042f};
}

std::array<int, SLOTS> materials(Scene& s, Compound compound) {
    std::array<int, SLOTS> k{};
    // tex -2: procedural detail follows UVs in metres, so it turns with the wheel.
    auto turning = [&](V c, float rough, float metal, int finish, float coat = 0) { return s.mat(c, rough, metal, finish, coat, {}, -2); };
    // Rubber is near neutral. Worn tread is an even matte: the onboard frames show no streaks or sheen on it,
    // so smears and polish differ from it only slightly. The shoulder is darker and just as matte: the clip falls
    // off to black there, and a glossier finish draws a pale floodlight band along it. Tread and shoulder values
    // are fitted to those frames, not measured rubber. The lettered wall keeps the mould's gloss.
    k[TREAD] = turning({.0110f, .0110f, .0112f}, .90f, 0, RUBBER);
    k[SHOULDER] = turning({.0060f, .0060f, .0061f}, .94f, 0, RUBBER);
    k[SIDEWALL] = turning({.0125f, .0126f, .0131f}, .36f, 0, RUBBER);
    k[MOULD] = turning({.0150f, .0151f, .0156f}, .34f, 0, PLAIN);
    k[GRAIN] = turning({.0145f, .0144f, .0145f}, .93f, 0, RUBBER);
    k[MARKING] = turning(markingColour(compound), .46f, 0, PLAIN);
    // The inner ring reads duller than clean ink. Factor and matte finish are fitted on yellow in the onboard
    // frames of the event02 and turf01 tests and assumed for red and white. The cause (dirt, or a broken print blurred by spin)
    // is not visible in the clip.
    k[INNER_RING] = turning(markingColour(compound) * .40f, .95f, 0, PLAIN);
    k[SCUFF_LIGHT] = turning({.0170f, .0168f, .0169f}, .92f, 0, RUBBER);
    k[SCUFF_DARK] = turning({.0085f, .0085f, .0087f}, .86f, 0, RUBBER);
    k[CRUMB] = turning({.0130f, .0130f, .0133f}, .58f, 0, RUBBER);
    k[POLISH] = turning({.0100f, .0101f, .0104f}, .82f, 0, RUBBER);
    k[WALL_DUST] = turning({.0270f, .0255f, .0240f}, .70f, 0, RUBBER);
    k[WALL_SCRATCH] = turning({.0520f, .0515f, .0520f}, .74f, 0, RUBBER);
    k[AXLE_END] = turning({.36f, .60f, .030f}, .40f, 0, PLAIN);       // lime axle end, visible in the livery reference
    k[DIMPLE] = turning({.0030f, .0030f, .0030f}, .95f, 0, PLAIN);
    k[STICKER] = turning({.62f, .60f, .55f}, .48f, 0, PLAIN);
    k[STICKER_INK] = turning({.010f, .010f, .010f}, .50f, 0, PLAIN);
    k[RIM] = turning({.190f, .194f, .202f}, .34f, .90f, PLAIN, .20f);
    k[RIM_EDGE] = turning({.170f, .174f, .181f}, .24f, .90f, STEEL, .20f);
    k[TEAL] = turning(rgb(0x00D2BE), .26f, 0, PAINT, .9f);
    k[NUT] = turning({.42f, .43f, .45f}, .24f, 1, STEEL);
    k[SOCKET] = turning({.050f, .050f, .052f}, .50f, .8f, PLAIN);
    k[TITANIUM] = turning({.40f, .37f, .34f}, .32f, 1, STEEL);
    // Discs never emit. Glow follows disc temperature, which lags the pedal by seconds, and Pose carries
    // no thermal history; driving it from p.brake makes it read as a brake light. Traffic does the same.
    k[DISC] = turning({.060f, .058f, .056f}, .42f, .15f, PLAIN);
    k[DISC_HOLE] = turning({.004f, .004f, .004f}, .9f, 0, PLAIN);
    k[CALIPER] = s.mat({.17f, .17f, .175f}, .34f, 1, STEEL);
    k[PISTON] = s.mat({.45f, .43f, .40f}, .26f, 1, STEEL);
    k[DRUM] = s.mat({.0230f, .0235f, .0245f}, .34f, 0, CARBON, .55f);
    k[DRUM_INNER] = s.mat({.0160f, .0160f, .0165f}, .62f, 0, CARBON);
    k[DUCT_DARK] = s.mat({.0050f, .0050f, .0055f}, .85f, 0, PLAIN);
    // Tight lacquer over near-black cloth. Uncoated satin spread the floodlights into an even grey, and a broad
    // lacquer (.27) read as white; a narrow one keeps them to a thin line.
    k[ARM] = s.mat({.0085f, .0089f, .0098f}, .12f, 0, CARBON, 1.f);
    k[STEEL_PART] = s.mat({.36f, .36f, .37f}, .25f, 1, STEEL);
    k[HOSE] = s.mat({.10f, .10f, .105f}, .42f, .7f, STEEL);
    k[GAITER] = s.mat({.014f, .014f, .014f}, .55f, 0, RUBBER);
    return k;
}

} // namespace WHEELS

WheelMats wheels(Scene& s, const Pose& p, Compound compound) {
    using namespace WHEELS;
    // [rear][right side]: lettering differs in handedness, metalwork does not.
    static const Mesh tyres[2][2] = {{buildTyre(false, 1), buildTyre(false, -1)}, {buildTyre(true, 1), buildTyre(true, -1)}};
    static const Mesh rotors[2] = {buildRotor(false), buildRotor(true)};
    static const Mesh uprights[2] = {buildUpright(false), buildUpright(true)};
    const auto mats = materials(s, compound);
    size_t count = 0;
    for (int r = 0; r < 2; r++) count += tyres[r][0].t.size() + tyres[r][1].t.size() + 2 * rotors[r].t.size() + 2 * uprights[r].t.size();
    s.tris.reserve(s.tris.size() + count + 60000);
    for (int rear = 0; rear < 2; rear++) for (int side : {1, -1}) {
        const Corner c(p, rear, side);
        emitTyre(s, tyres[rear][side < 0], c, mats);
        emitRigid(s, rotors[rear], c, true, mats);
        emitRigid(s, uprights[rear], c, false, mats);
        emitLinks(s, c, mats);
    }
    return {mats[RIM], mats[RIM_EDGE], mats[TEAL], mats[MARKING], mats[AXLE_END]};
}

void wheels(Scene& s, const Pose& p) { wheels(s, p, Compound::Soft); }
