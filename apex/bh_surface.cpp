// Painted markings, kerbs, rubber and paving joints of the Bahrain main straight and Turns 1 to 3. Owner: surface_artist.
//
// Everything is placed with road(s), so it follows changes to bh_track.h. d is metres from the road centre, positive to the
// driver's left. Heights are above ground(): rubber 1.1 to 2.8 mm, paint 3 to 4 mm, kerbs solid up to 50 mm.
// Measured on flattened clip frames 20, 167, 242 and 290: grid boxes, start line, bands beside the pit wall. Turn 1 (kerb blocks,
// divider, line across, doughnuts, braking marks, grey panels) is traced from an overhead map made from frames 492 to 719 with the
// solved camera in bh_camera_data.h. Pit exit and hatching come from the onboard frames, scaled along the road between the start line
// and that map; good to about +-3 m along. Authored: grid numerals, other single skid marks, pit lane lines out of shot.
// All materials are dry: no clearcoat anywhere.
#include "bh_surface_wear.h"
#include "bh_track.h"
#include <cstdint>
#include <initializer_list>
#include <unordered_map>
namespace bh {
namespace {
constexpr float LINE = .22f;                      // edge line and pit exit lines
constexpr float BAND_IN = -89.f, WALL_END = 395.f;   // bands at the foot of the pit wall, and the end of that wall
constexpr float POLE = 246.6f, START_LINE = 249.f;   // front of the first grid box, on the left, and the line ahead of it
constexpr float DIV1 = 661.f;                    // line across the road at the end of the divider
// Pit exit line, dead straight in the world, measured on frames 333, 387 and 404. The wide stem runs along +X at STEM_Y up to DIV1. The
// thin line comes in from the pit wall as y = THIN_Y + THIN_SLOPE (x - 560) and meets the stem in a sharp corner.
constexpr float STEM_Y = .449f, STEM_W = .275f, THIN_Y = -.579f, THIN_SLOPE = .0945f, THIN_W = .27f, CORNER_X = 560 + (STEM_Y - THIN_Y) / THIN_SLOPE;
constexpr float H_PAINT = .003f;
constexpr float VIEW_X = 825.1f, VIEW_Z = 8.05f;   // camera of frame 333, from which ridges() and lip() take the slope of the view
constexpr int LEVELS = 81;                        // road shades 1 % apart, from V_MIN to V_MIN + LEVELS / 100 of the plain asphalt
constexpr float V_MIN = .34f, V_STEP = .01f;

float sat(float x) { return std::clamp(x, 0.f, 1.f); }
float ramp(float a, float b, float x) { float t = sat((x - a) / (b - a)); return t * t * (3 - 2 * t); }
uint32_t hash(uint32_t x) { x ^= x >> 16; x *= 0x7feb352du; x ^= x >> 15; x *= 0x846ca68bu; return x ^ (x >> 16); }
float rnd(int a, int b = 0, int c = 0) { return (hash(uint32_t(a) * 73856093u ^ hash(uint32_t(b) * 19349663u ^ hash(uint32_t(c) + 101u))) >> 8) / 16777216.f; }
float noise(float x, float y, int seed) {
    float fx = std::floor(x), fy = std::floor(y), u = x - fx, v = y - fy; int i = int(fx), j = int(fy);
    u = u * u * (3 - 2 * u); v = v * v * (3 - 2 * v);
    float a = rnd(i, j, seed), b = rnd(i + 1, j, seed), c = rnd(i, j + 1, seed), d = rnd(i + 1, j + 1, seed);
    return (a + (b - a) * u) * (1 - v) + (c + (d - c) * u) * v;
}
float gauss(float x, float w) { return std::exp(-.5f * x * x / (w * w)); }
float edgeAt(double s, int side) { Road r = road(s); return side > 0 ? r.wl : -r.wr; }
V at(double s, float d, float h) { Road r = road(s); V p = r.p + r.left * d; p.z = ground(p.x, p.y) + h; return p; }

struct Key { float s, v; };
template <size_t N> float keyed(const Key (&k)[N], float s) {   // monotone between keys, flat outside
    if (s <= k[0].s) return k[0].v;
    for (size_t i = 1; i < N; i++) if (s < k[i].s) return k[i - 1].v + (k[i].v - k[i - 1].v) * ramp(k[i - 1].s, k[i].s, s);
    return k[N - 1].v;
}

// Racing line. from: +1 measured in from the left edge, -1 from the right edge, 0 from the centre.
float racingLine(float s) {
    struct L { float s; int from; float v; };
    static const L k[] = {{-640, 0, 0}, {-520, 1, 2.4f}, {-484, -1, 1.9f}, {-450, 0, 0}, {-425, 1, 2.6f}, {-401, -1, 1.9f}, {-330, 1, 2.2f}, {-150, 1, 3.4f}, {80, 1, 4.6f},
        {300, 1, 4.6f}, {500, 1, 3.4f}, {600, 1, 2.1f}, {664, 1, 2.1f}, {682, 1, 2.6f}, {700, 1, 3.4f}, {722, -1, 1.9f}, {758, 0, .8f}, {790, -1, 3.2f}, {821, 1, 1.9f}, {862, 0, -1.5f}, {900, -1, 2.6f},
        {938, -1, 1.6f}, {1010, 0, 2.f}, {1100, 1, 2.6f}, {1450, 1, 2.2f}, {1503, -1, 1.8f}, {1600, 1, 2.2f}, {1800, 1, 3.f}};
    static const std::vector<Key> q = [] { std::vector<Key> o; for (auto& e : k) o.push_back({e.s, e.from ? edgeAt(e.s, e.from) - e.from * e.v : e.v}); return o; }();
    if (s <= q.front().s) return q.front().v;
    for (size_t i = 1; i < q.size(); i++) if (s < q[i].s) return q[i - 1].v + (q[i].v - q[i - 1].v) * ramp(q[i - 1].s, q[i].s, s);
    return q.back().v;
}
constexpr Key STRENGTH[] = {{-640, .20f}, {-520, .30f}, {-401, .34f}, {-300, .23f}, {-60, .15f}, {240, .15f}, {480, .17f}, {600, .27f}, {665, .33f}, {700, .28f}, {722, .22f}, {760, .25f},
    {821, .33f}, {880, .25f}, {938, .27f}, {1040, .18f}, {1380, .19f}, {1480, .32f}, {1503, .34f}, {1600, .22f}};

// Starts, smears and scuffs over the grid, from the survey in bh_surface_wear.h.
constexpr float WEAR_GAIN = .13f;   // share of it laid as colour; ridges() adds the rest
// The survey and arcs() below were traced on frame 333 through an earlier lens; this carries a road position back into them, so that they
// lie where the clip shows them through the lens in bh_camera_data.h.
constexpr float FIT[8] = {1.133166f, -0.269058f, -0.341169f, -0.009296f, 0.998539f, -0.088129f, 0.007359f, -0.039818f};
Key traced(float s, float d) {
    const float x = (s - 170) / 100, y = d / 5, w = 1 + FIT[6] * x + FIT[7] * y;
    return {170 + 100 * (FIT[0] * x + FIT[1] * y + FIT[2]) / w, 5 * (FIT[3] * x + FIT[4] * y + FIT[5]) / w};
}
float wear(float s, float d) {
    const Key o = traced(s, d); s = o.s; d = o.v;
    const float x = (s - WEAR_S) / WEAR_DS, y = (d - WEAR_D) / WEAR_DD; const int i = int(std::floor(x)), j = int(std::floor(y)); const float u = x - i, v = y - j;
    auto at = [](int a, int b) { if (a < 0 || b < 0 || a >= WEAR_NS || b >= WEAR_ND) return 0.f; const char c = WEAR[a][b]; return .01f * float(c <= '9' ? c - '0' : c <= 'Z' ? c - 'A' + 10 : c - 'a' + 36); };
    return (at(i, j) * (1 - v) + at(i, j + 1) * v) * (1 - u) + (at(i + 1, j) * (1 - v) + at(i + 1, j + 1) * v) * u;
}

// Single marks beside and across the grid, traced on frame 333 through a lens fitted to the painted boxes: width, strength, points (s, d).
struct Arc { float width, k; std::vector<Key> p; };
const std::vector<Arc>& arcs() {
    static const std::vector<Arc> A = {
        {.36f, .56f, {{193.5f, -6.67f}, {187.9f, -6.77f}, {182.8f, -6.80f}, {180.3f, -6.73f}, {178.f, -6.57f}, {172.2f, -6.27f}, {167.4f, -5.96f}, {162.1f, -5.64f}, {156.6f, -5.33f}, {152.1f, -4.99f}}},   // the long one from the red band
        {.34f, .60f, {{190.6f, -6.72f}, {192.5f, -6.57f}, {194.7f, -6.45f}}}, {.30f, .40f, {{187.1f, -7.02f}, {189.5f, -6.98f}, {193.7f, -6.88f}, {196.2f, -6.71f}}},
        {.40f, .62f, {{176.5f, -5.93f}, {181.1f, -5.79f}, {185.7f, -5.66f}, {187.6f, -5.50f}}}, {.26f, .45f, {{189.f, -5.95f}, {188.f, -5.75f}, {187.f, -5.50f}}},
        {.42f, .46f, {{227.2f, -7.05f}, {228.7f, -6.95f}, {227.5f, -6.74f}, {223.5f, -6.46f}, {217.1f, -6.08f}, {211.6f, -5.69f}, {205.f, -5.30f}, {197.8f, -5.01f}}},
        {.44f, .55f, {{208.f, -5.54f}, {203.4f, -5.37f}, {197.6f, -5.19f}, {189.9f, -5.05f}}},
        {.25f, .58f, {{248.f, -5.41f}, {239.4f, -5.39f}, {231.2f, -5.32f}, {222.5f, -5.21f}, {215.4f, -5.08f}, {209.9f, -4.90f}}},   // the hooks at the corner of the patch
        {.27f, .62f, {{267.f, -5.27f}, {260.f, -5.30f}, {253.4f, -5.29f}, {249.4f, -5.14f}, {244.4f, -4.95f}, {240.1f, -4.75f}}},
        {.55f, .60f, {{268.4f, -6.91f}, {267.5f, -6.51f}, {266.6f, -6.12f}, {264.2f, -5.73f}, {262.2f, -5.45f}, {258.4f, -5.30f}}}, {.60f, .38f, {{276.6f, -6.81f}, {275.8f, -6.42f}, {273.1f, -6.15f}, {271.5f, -5.76f}, {270.6f, -5.17f}, {271.2f, -4.56f}}},
        {.26f, .32f, {{270.5f, -6.33f}, {278.3f, -6.29f}, {284.f, -6.19f}, {288.5f, -6.04f}, {292.8f, -5.82f}, {296.9f, -5.59f}}}, {.24f, .22f, {{269.8f, -6.12f}, {277.3f, -6.04f}, {284.3f, -5.89f}}},
        {.26f, .32f, {{271.6f, -5.80f}, {278.4f, -5.75f}, {283.9f, -5.63f}, {289.1f, -5.44f}, {293.8f, -5.16f}}}, {.24f, .22f, {{269.4f, -5.64f}, {276.8f, -5.54f}, {282.3f, -5.40f}}},
        {.80f, .26f, {{289.6f, -6.66f}, {288.1f, -6.29f}, {287.6f, -5.80f}, {286.f, -5.03f}, {284.4f, -4.26f}, {284.2f, -3.67f}}},
        {.32f, .40f, {{267.3f, -3.98f}, {272.5f, -3.76f}, {277.6f, -3.62f}, {281.6f, -3.45f}, {284.8f, -3.30f}}}, {.28f, .24f, {{276.5f, -3.38f}, {282.7f, -3.09f}, {289.f, -2.66f}}},
        {.36f, .52f, {{127.7f, -5.04f}, {120.8f, -4.90f}, {114.7f, -4.68f}, {111.9f, -4.38f}, {107.2f, -4.21f}}}, {.32f, .46f, {{100.4f, -4.64f}, {98.7f, -4.32f}, {104.1f, -4.12f}, {112.3f, -3.98f}}},
        {.40f, .52f, {{136.8f, -4.95f}, {132.2f, -4.73f}, {133.1f, -4.44f}, {141.4f, -4.23f}, {153.2f, -4.08f}}}};
    return A;
}
// Light lost to that rubber when seen at the flat angle of frame 333: the survey, broken up into blotches and slanting streaks, and the marks.
float load(float s, float d) {
    const float slant = d + .055f * s, blot = .70f + .60f * noise(s / 7.5f, d / .42f, 13), streak = .80f + .40f * noise(slant / .34f, s / 11.f, 14), fine = .88f + .24f * noise(s / 1.4f, d / .14f, 15);
    const float torn = d + .17f * (noise(s / 3.1f, d / .37f, 17) - .5f) + .08f * (noise(s / .9f, d / .12f, 18) - .5f);   // ragged edges
    float light = 1 - sat(1.22f * wear(s, torn) * blot * streak * fine);
    const Key o = traced(s, d); s = o.s; d = o.v;
    if (s > 90 && s < 300) for (const Arc& a : arcs()) {
        float best = 1e9f, along = 0; const int n = int(a.p.size()) - 1;
        for (int i = 0; i < n; i++) {
            const Key p = a.p[i], q = a.p[i + 1]; const float x = q.s - p.s, y = q.v - p.v, t = sat(((s - p.s) * x + (d - p.v) * y) / std::max(x * x + y * y, 1e-6f)), g = std::hypot(s - p.s - x * t, d - p.v - y * t);
            if (g < best) { best = g; along = (i + t) / n; }
        }
        if (best < a.width) light *= 1 - a.k * (1 - ramp(.36f * a.width, .66f * a.width, best)) * ramp(0, .06f, along) * (1 - .6f * ramp(.8f, 1, along)) * (.74f + .46f * noise(s / 2.3f, d / .5f, 16));
    }
    return 1 - light;
}

// Fraction of the road colour lost to rubber at (s, d).
float rubber(float s, float d, float wl, float wr, float line, float strength) {
    float e = d - line, wob = .12f * (noise(s / 31.f, 0, 3) - .5f);
    float k = strength * (.52f * gauss(e, 1.55f) + .40f * (gauss(e - .80f - wob, .30f) + gauss(e + .80f - wob, .30f)));
    if (s > -60 && s < 60) k += ramp(-60, -10, s) * (1 - ramp(30, 60, s)) * (.13f * gauss(d + 3.8f, .85f) + .08f * gauss(d - 3.2f, .85f));   // the two grid columns
    if (s > 590 && s < 735) k += .07f * ramp(590, 650, s) * (1 - ramp(706, 735, s)) * gauss(e + 2.7f, 1.0f);      // inside braking lane
    if (s > 575 && s < 716) k += .24f * ramp(575, 640, s) * (1 - ramp(700, 716, s)) * gauss(e, .42f);             // the one dark band into Turn 1
    if (s > 700 && s < 1010) k += .07f * ramp(700, 740, s) * (1 - ramp(960, 1010, s)) * gauss(e, 3.4f);
    // The clip shows the main straight almost even from above, so the streaks along it are weaker there than in the braking zones.
    const float calm = ramp(-420, -300, s) * (1 - ramp(520, 590, s));
    k *= (1 - .45f * calm) * (.50f + .30f * calm + (.62f - .46f * calm) * noise(s / 46.f, d / .16f, 5) + .38f * noise(s / 9.f, d / .55f, 6));
    if (s > 40 && s < 480) k = 1 - (1 - k) * (1 - (WEAR_GAIN + .07f * ramp(290, 330, s)) * wear(s, d));
    return sat(k) * sat((wl - LINE - .05f - d) / .35f) * sat((d + wr - LINE - .05f) / .35f);
}

struct Paint {
    Scene& S; int white, clean, edge, edgeFar, band, bandRed, start, yellow, red, green, greenRub[4], apronRub[4], grey, orange, joint, ridge, post, postWhite, kerbR[4], kerbW[4], dullR[4], dullW[4], farOrange, farYellow, oldWhite[5], oldYellow[5], lipm, rub[LEVELS + 1];   // rub: the road in 1 % steps of brightness
    int asphalt, road_;
    explicit Paint(Scene& s) : S(s) {
        auto P = [&](V c, float r) { return S.mat(c, r, 0, ROADPAINT); };
        white = P({.62f, .62f, .595f}, .60f); start = P({.66f, .66f, .635f}, .58f); yellow = P({.60f, .40f, .045f}, .60f);
        clean = P({.455f, .452f, .472f}, .68f); edge = P({.550f, .546f, .562f}, .65f); edgeFar = P({.305f, .303f, .308f}, .72f); band = P({.420f, .418f, .432f}, .70f); bandRed = P({.300f, .034f, .043f}, .68f);   // off the racing line: dulled, few chips
        red = P({.33f, .030f, .048f}, .62f);
        green = S.mat(RUNOFF_TINT, .84f,0,RUNOFF,0,{},S.texture("assets/verge_grass.ppm"));
        for (int i = 0; i < 4; i++) {   // the same grass, and track_artist's run-off asphalt, with rubber rubbed into them
            float k = .90f - .10f * i; Mat g = S.mats[green]; g.color = g.color * k; S.mats.push_back(g); greenRub[i] = int(S.mats.size()) - 1;
            apronRub[i] = S.mat(V(.60f, .605f, .59f) * (k - .02f), .87f, 0, ASPHALT, 0, {}, S.texture("assets/road.ppm"));
        }
        grey = P({.175f, .190f, .215f}, .78f); orange = P({.55f, .17f, .025f}, .65f);
        for (int i = 0; i < 4; i++) { float k = 1.03f - .055f * i; kerbR[i] = P(V(.34f, .030f, .048f) * k, .62f + .02f * i); kerbW[i] = P(V(.655f, .650f, .625f) * k, .60f + .02f * i); }
        // Outside of the last corner, read on frame 306 against the road beside it: a faded kerb and two patches on the run-off.
        for (int i = 0; i < 4; i++) { float k = 1.05f - .06f * i; dullR[i] = P(V(.195f, .115f, .105f) * k, .72f); dullW[i] = P(V(.245f, .201f, .185f) * k, .72f); }
        farOrange = P({.272f, .176f, .080f}, .75f); farYellow = P({.328f, .247f, .063f}, .75f);
        joint = S.mat({.085f, .086f, .082f}, .90f, 0, ASPHALT);
        ridge = S.mat({.030f, .030f, .031f}, .95f); lipm = S.mat({.15f, .148f, .143f}, .95f);
        for (int i = 0; i < 5; i++) { const float k = .13f * i; oldWhite[i] = P(mix(V(.62f, .62f, .595f), V(.13f, .13f, .125f), k), .62f + .04f * i); oldYellow[i] = P(mix(V(.60f, .40f, .045f), V(.13f, .125f, .105f), k), .62f + .04f * i); }
        post = S.mat({.50f, .035f, .025f}, .55f); postWhite = S.mat({.66f, .66f, .64f}, .55f);
        road_ = S.texture("assets/road.ppm");
        for (int i = 0; i <= LEVELS; i++) {   // the road's own texture, lighter or darker in steps too small to see
            float v = V_MIN + V_STEP * i, k = std::max(0.f, 1 - v); V c = ASPHALT_TINT * v; float grey_ = (c.x + c.y + c.z) / 3;
            rub[i] = S.mat(mix(c, V(grey_, grey_, grey_), .6f * k), .90f - .10f * k, 0, ASPHALT, 0, {}, road_);
        }
    }
    int shade(float v) const { return std::clamp(int((v - V_MIN) / V_STEP + .5f), 0, LEVELS); }
    Vert vert(V p) const { return {p, groundNormal(p.x, p.y), roadUV(p.x, p.y)}; }
    void face(V a, V b, V c, V d, int m) { S.smooth(vert(a), vert(b), vert(c), m); S.smooth(vert(a), vert(c), vert(d), m); }   // a b c d counter-clockwise from above

    // Strip between two offsets given as functions of s. Rows match the road mesh.
    template <class A, class B> void strip(float s0, float s1, A right, B left, float h, int m, float step = .5f) {
        int n = std::max(1, int(std::ceil((s1 - s0) / step - 1e-3f)));
        for (int i = 0; i < n; i++) {
            float a = s0 + (s1 - s0) * i / n, b = s0 + (s1 - s0) * (i + 1) / n, ra = right(a), rb = right(b), la = left(a), lb = left(b);
            int w = std::max(1, int(std::ceil(std::max(la - ra, lb - rb) / 1.8f)));
            if (la - ra < 1e-4f && lb - rb < 1e-4f) continue;
            for (int j = 0; j < w; j++) {
                float u = float(j) / w, v = float(j + 1) / w;
                face(at(a, ra + (la - ra) * u, h), at(b, rb + (lb - rb) * u, h), at(b, rb + (lb - rb) * v, h), at(a, ra + (la - ra) * v, h), m);
            }
        }
    }
    void rect(float s0, float s1, float d0, float d1, float h, int m) { strip(s0, s1, [=](float) { return d0; }, [=](float) { return d1; }, h, m, 2.f); }

    // ---- Kerbs ----------------------------------------------------------------------------------------
    struct Block { float len; bool red; float w0, w1; };
    // Solid kerb standing outside the edge line; lengths are measured along the road edge itself. Returns the s where it ends.
    float kerb(int side, float s, const std::vector<Block>& blocks, int seed, bool dull = false) {
        static const float X[6] = {0, .10f, .55f, .92f, 1, 1}, Z[6] = {.004f, .012f, .034f, .050f, .046f, -.030f};
        for (size_t b = 0; b < blocks.size(); b++) {
            const Block& k = blocks[b]; int n = std::max(1, int(std::ceil(k.len / .35f))), m = (dull ? k.red ? dullR : dullW : k.red ? kerbR : kerbW)[int(rnd(int(b), seed) * 3.99f)];
            for (int i = 0; i < n; i++) {
                float rate = len(at(s + .05, edgeAt(s + .05, side), 0) - at(s, edgeAt(s, side), 0)) / .05f, t = s + k.len / n / std::max(rate, .15f);
                V p[2][6], q[2][6];
                for (int e = 0; e < 2; e++) {
                    float u = float(i + e) / n, w = std::max(k.w0 + (k.w1 - k.w0) * u, .02f), se = e ? t : s, hs = sat(w / .55f); Road r = road(se); V up = groundNormal(r.p.x, r.p.y);
                    for (int j = 0; j < 6; j++) {
                        p[e][j] = at(se, edgeAt(se, side) + side * w * X[j], Z[j] * (j == 5 ? 1.f : hs));
                        int a = std::max(j - 1, 0), c = std::min(j + 1, 4); float slope = j == 5 ? 0 : (Z[c] - Z[a]) * hs / std::max((X[c] - X[a]) * w, .02f);
                        q[e][j] = unit(up - r.left * (side * std::clamp(slope, -1.f, 1.f)));
                    }
                }
                Road r = road(s);
                for (int j = 0; j < 5; j++) {
                    V back = r.left * float(side), n0 = j == 4 ? back : q[0][j], n1 = j == 4 ? back : q[1][j], n2 = j == 4 ? back : q[1][j + 1], n3 = j == 4 ? back : q[0][j + 1];
                    auto uv = [](V v) { return UV{v.x, v.y}; };
                    Vert A{p[0][j], n0, uv(p[0][j])}, B{p[1][j], n1, uv(p[1][j])}, C{p[1][j + 1], n2, uv(p[1][j + 1])}, D{p[0][j + 1], n3, uv(p[0][j + 1])};
                    if (side > 0) { S.smooth(A, B, C, m); S.smooth(A, C, D, m); } else { S.smooth(A, C, B, m); S.smooth(A, D, C, m); }
                }
                s = t;
            }
        }
        return s;
    }

    // ---- Rubber ---------------------------------------------------------------------------------------
    static float base(float s, float d) { Road r = road(s); return rubber(s, d, r.wl, r.wr, racingLine(s), keyed(STRENGTH, s)); }
    void field(float s0, float s1, float ds) {
        constexpr float DD = .125f, H = .0011f;
        int rows = int((s1 - s0) / ds + .5f);
        for (int i = 0; i < rows; i++) {
            float a = s0 + i * ds, b = a + ds, m = a + ds / 2; Road R = road(m), ra = road(a), rb = road(b); float line = racingLine(m), st = keyed(STRENGTH, m);
            int n = int((R.wl + R.wr) / DD), from = 0, was = -2;
            auto P = [&](const Road& r, float d) { V p = r.p + r.left * d; p.z = ground(p.x, p.y) + H; return p; };
            for (int j = 0; j <= n; j++) {
                int l = -1; if (j < n) { float d = -R.wr + (j + .5f) * DD, k = rubber(m, d, R.wl, R.wr, line, st); if (k > .004f) l = shade((1 - k) * roadTone(m, d)); }
                if (l == was && j - from < 12) continue;
                if (was >= 0) { float d0 = -R.wr + from * DD, d1 = -R.wr + j * DD; face(P(ra, d0), P(rb, d0), P(rb, d1), P(ra, d1), rub[was]); }
                from = j; was = l;
            }
        }
    }
    // The clip shows the starts dark at the flat angle of frame 333 and almost clean from above (242, 293), as rubber that sits on
    // top of the road does. Low rubber ridges across the road do the same: they hide the road behind them only when seen from far off.
    void ridges(float s0, float s1) {
        constexpr float GAP = .25f, DD = .125f, H = .0010f, TOP = .0031f;
        int row = 0;
        for (float s = s0; s < s1; s += GAP, row++) {
            const float x = s + .10f * (rnd(row, 1, 91) - .5f), flat = VIEW_Z / (VIEW_X - x), shift = DD * (rnd(row, 2, 92) - .5f); const Road R = road(x);
            auto P = [&](float o, float z) { V p = R.p + R.left * o; p.z = ground(p.x, p.y) + z; return p; };
            // The height is set at the corners of each piece and slopes between them, and every row starts at another place, so that no edge
            // of a mark lines up into steps along the road.
            auto rise = [&](float d) { const float k = WEAR_GAIN * wear(x, d), hidden = (load(x, d) - k) / (.76f - k); return std::min(sat((hidden - .03f) * 1.03f) * flat * GAP, TOP); };
            float h = 0;
            for (float d = -7.06f + shift; d < 5.2f; d += DD) {
                const float m = d + DD / 2, next = rise(d + DD), h0 = h; h = next; if (h0 <= 0 && next <= 0) continue;
                const bool box = x < POLE && (std::abs(m + 5.f) < .12f || std::abs(m + 2.89f) < .12f);   // over the painted boxes: lower, so that they show through
                const float z0 = box ? H_PAINT + .0001f : H, g = box ? .8f : 1.f; const V a = P(d, z0), b = P(d + DD, z0), c = P(d + DD, z0 + next * g), e = P(d, z0 + h0 * g);
                if (h0 <= 0) S.tri(a, b, c, ridge); else if (next <= 0) S.tri(a, b, e, ridge); else S.quad(a, b, c, e, ridge);
            }
        }
    }
    int marks = 0;
    std::unordered_map<int64_t, float> laid;   // light left by the marks so far, on a 6 cm world grid, so that crossing marks darken each other
    static int64_t cell(float x, float y) { return (int64_t(std::floor(x / .06f)) << 32) ^ int64_t(uint32_t(int32_t(std::floor(y / .06f)))); }
    // One tyre mark along points given as (s, d). Each mark has its own height, so crossing marks never share a plane.
    void mark(const std::vector<Key>& p, float width, float strength, float fadeIn, float fadeOut) {
        static const float E[7] = {-1.f, -.82f, -.62f, -.2f, .28f, .70f, 1.f}, W[6] = {.35f, .8f, 1.f, .86f, .92f, .4f};
        float h = .00125f + .0000085f * (marks % 160); int id = marks++; std::unordered_map<int64_t, float> mine; std::vector<V> c; std::vector<float> l{0};
        for (auto& q : p) c.push_back(at(q.s, q.v, h));
        for (size_t i = 1; i < c.size(); i++) l.push_back(l.back() + len(c[i] - c[i - 1]));
        auto side = [&](size_t i) { V t = c[std::min(i + 1, c.size() - 1)] - c[i ? i - 1 : 0]; return unit(V(-t.y, t.x, 0)); };
        for (size_t i = 0; i + 1 < c.size(); i++) {
            float x = .5f * (l[i] + l[i + 1]), f = ramp(0, fadeIn, x) * ramp(0, fadeOut, l.back() - x) * (.66f + .5f * noise(x / 1.7f, float(id), 9)); V sa = side(i), sb = side(i + 1);
            float m = .5f * (p[i].s + p[i + 1].s), o = .5f * (p[i].v + p[i + 1].v), under = base(m, o), tone = roadTone(m, o);
            for (int j = 0; j < 6; j++) {
                float g = strength * f * W[j], below = 0;
                if (g < .008f) continue;
                auto Q = [&](size_t n, V sd, float e) { V v = c[n] + sd * (e * width / 2); v.z = ground(v.x, v.y) + h; return v; };
                const V q0 = Q(i, sa, .5f * (E[j] + E[j + 1])), q1 = Q(i + 1, sb, .5f * (E[j] + E[j + 1]));
                for (int n = 0; n < 45; n++) { V v = q0 + (q1 - q0) * (.1f + .2f * (n % 5)); auto z = laid.find(cell(v.x + .05f * (n / 5 % 3 - 1), v.y + .05f * (n / 15 - 1))); below += (z == laid.end() ? 1.f : z->second) / 45; }
                const float left = std::min(below, 1 - g) * (1 - .4f * std::min(1 - below, g));   // rubber on rubber: the darker one, and a little more
                for (int n = 0; n < 5; n++) { V v = q0 + (q1 - q0) * (.1f + .2f * n); float& z = mine.emplace(cell(v.x, v.y), 1.f).first->second; z = std::min(z, left); }
                const int k = shade((1 - under) * left * tone);
                face(Q(i, sa, E[j]), Q(i + 1, sb, E[j]), Q(i + 1, sb, E[j + 1]), Q(i, sa, E[j + 1]), rub[k]);
            }
        }
        for (auto& e : mine) { auto z = laid.emplace(e.first, 1.f).first; z->second = std::min(z->second, e.second); }
    }
    // Both tyres of an axle, following the racing line plus an offset that drifts from o0 to o1.
    void pair(float s0, float length, float o0, float o1, float strength, float bend = 0, float width = .30f) {
        int n = std::max(4, int(length / .8f));
        for (int w : {-1, 1}) {
            std::vector<Key> p;
            for (int i = 0; i <= n; i++) { float t = float(i) / n, s = s0 + length * t; Road r = road(s); p.push_back({s, std::clamp(racingLine(s) + o0 + (o1 - o0) * t + bend * t * t + w * .80f, -r.wr + .45f, r.wl - .45f)}); }
            mark(p, width, strength, length * .25f, length * .35f);
        }
    }
    // Position in road coordinates of a world point near s.
    static Key locate(V w, float s) { for (int i = 0; i < 12; i++) { Road r = road(s); s += std::clamp(dot(w - r.p, r.forward) * .7f, -3.f, 3.f); } Road r = road(s); return {s, dot(w - r.p, r.left)}; }
    // Marks and lines traced on the overhead map, as world x, y. Catmull-Rom through the points.
    using Pts = std::vector<V>;
    static Pts curve(const Pts& q, float step) {
        Pts o; int n = int(q.size());
        for (int i = 0; i + 1 < n; i++) {
            V a = i ? q[i - 1] : q[0] * 2 - q[1], b = q[i], c = q[i + 1], d = i + 2 < n ? q[i + 2] : q[n - 1] * 2 - q[n - 2]; int m = std::max(1, int(len(c - b) / step));
            for (int k = 0; k < m; k++) { float u = float(k) / m; o.push_back((b * 2 + (c - a) * u + (a * 2 - b * 5 + c * 4 - d) * (u * u) + (b * 3 - a - c * 3 + d) * (u * u * u)) * .5f); }
        }
        o.push_back(q.back()); return o;
    }
    void trace(const Pts& q, float width, float strength, float fadeIn = .8f, float fadeOut = .8f) {
        std::vector<Key> p; float s = q[0].x;
        auto flush = [&] { if (p.size() > 4) mark(p, width, strength, fadeIn, fadeOut); p.clear(); };
        for (V w : curve(q, .22f)) { Key k = locate(w, s); s = k.s; Road r = road(s); if (k.v > r.wl - .3f || k.v < -r.wr + .3f) flush(); else p.push_back(k); }
        flush();
    }
    void line(const Pts& q, float width, float h, int m) {
        Pts c = curve(q, .5f); auto z = [&](V p) { p.z = ground(p.x, p.y) + h; return p; };
        auto n = [&](size_t k) { V d = c[std::min(k + 1, c.size() - 1)] - c[k ? k - 1 : 0]; return unit(V(-d.y, d.x, 0)) * (width / 2); };
        for (size_t i = 0; i + 1 < c.size(); i++) face(z(c[i] - n(i)), z(c[i + 1] - n(i + 1)), z(c[i + 1] + n(i + 1)), z(c[i] + n(i)), m);
    }
    // s where the outer edge of the edge line passes closest to a world point.
    static float edgeNear(int side, float x, float y, float s0 = 560, float s1 = 860) {
        float best = 1e9f, o = s0; auto t = [&](float s) { float q = len(at(s, edgeAt(s, side), 0) - V(x, y, ground(x, y))); if (q < best) { best = q; o = s; } };
        for (float s = s0; s < s1; s += .5f) t(s);
        for (float c = o - .5f, i = 0; i <= 20; i++) t(c + .05f * i);
        return o;
    }

    // ---- Grid -----------------------------------------------------------------------------------------
    void numeral(int digit, float s, float d) {   // read by a driver looking along the road; s is the foot, d the left side
        static const int SEG[10] = {0x3f, 0x06, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 0x07, 0x7f, 0x6f}; const float w = .17f, h = .30f, t = .035f, z = H_PAINT; int m = SEG[digit];
        auto r = [&](float x0, float x1, float y0, float y1) { rect(s + y0, s + y1, d - x1, d - x0, z, white); };
        if (m & 1) r(0, w, h - t, h);
        if (m & 2) r(w - t, w, h / 2 + t / 2, h - t);
        if (m & 4) r(w - t, w, t, h / 2 - t / 2);
        if (m & 8) r(0, w, 0, t);
        if (m & 16) r(0, t, t, h / 2 - t / 2);
        if (m & 32) r(0, t, h / 2 + t / 2, h - t);
        if (m & 64) r(0, w, h / 2 - t / 2, h / 2 + t / 2);
    }
    // Old paint: small pieces that have darkened, or are gone, by chance and where rubber lies on them.
    void worn(float s0, float s1, float d0, float d1, float h, const int (&m)[5], float age, int seed) {
        const int n = std::max(1, int((s1 - s0) / .10f + .5f)), w = std::max(1, int((d1 - d0) / .10f + .5f));
        for (int i = 0; i < n; i++) for (int j = 0; j < w; j++) {
            const float a = s0 + (s1 - s0) * i / n, b = s0 + (s1 - s0) * (i + 1) / n, p = d0 + (d1 - d0) * j / w, q = d0 + (d1 - d0) * (j + 1) / w, x = (a + b) / 2, y = (p + q) / 2;
            const float gone = age + .55f * (noise(x / .33f, y / .24f, seed) - .5f) + .30f * (rnd(i, j, seed) - .5f) + .45f * wear(x, y); if (gone > .80f) continue;
            face(at(a, p, h), at(b, p, h), at(b, q, h), at(a, q, h), m[std::clamp(int(gone / .80f * 5), 0, 4)]);
        }
    }
    // Rough edge on the far side of a line across the road. From far down the straight it hides the line, as the coarse stones do in the clip.
    void lip(float s, float width, float d0, float d1, float share) {
        const int n = std::max(1, int((d1 - d0) / .11f)); const float flat = VIEW_Z / (VIEW_X - s);
        for (int j = 0; j < n; j++) {
            const float a = d0 + (d1 - d0) * j / n, b = d0 + (d1 - d0) * (j + 1) / n, h = H_PAINT + width * flat * share * (.7f + .45f * rnd(j, int(s * 10), 95));
            S.quad(at(s, a, .0012f), at(s, b, .0012f), at(s, b, h), at(s, a, h), lipm);
        }
    }
    void grid() {
        for (int i = 0; i < 34; i++) {   // 26 boxes with a yellow mark, then plain ones back across the timing line
            const float front = POLE - 8.f * i, c = i % 2 ? -3.94f : 3.73f, half = 1.10f, arm = 3.45f, thick = .21f;
            worn(front - thick, front, c - half, c + half, H_PAINT, oldWhite, .24f, 101 + i); lip(front + .004f, thick, c - half, c + half, .9f);
            for (int k : {-1, 1}) { float o = c + k * (half - .05f); worn(front - arm, front - thick, o - .05f, o + .05f, H_PAINT, oldWhite, .60f, 141 + 2 * i + (k > 0)); }
            if (i < 26) { worn(front - .67f, front - .43f, c - half - 1.46f, c - half + .56f, H_PAINT + .0005f, oldYellow, .26f, 211 + i); lip(front - .426f, .24f, c - half - 1.46f, c - half + .56f, .95f); }
            int no = i + 1; float x = c + (no > 9 ? .20f : .085f);
            if (no > 9) { numeral(no / 10, front + .09f, x); x -= .23f; }
            numeral(no % 10, front + .09f, x);
            for (int k : {-1, 1}) if (i < 20 && (i % 2 == 0 || i > 23)) {   // wheelspin on the way out of the box
                float L = 13 + 17 * rnd(i, k, 21), st = .05f + .08f * rnd(i, 7, 22), y = c + k * .78f, drift = .5f * (rnd(i, 3, 23) - .5f); std::vector<Key> p;
                for (int n = 0; n <= 20; n++) { float t = n / 20.f; p.push_back({front - 4.5f + L * t, y + drift * t * t}); }
                mark(p, .36f, st, .5f, L * .7f);
            }
        }
    }
};
}   // namespace

void surface(Scene& S) {
    Paint P(S);
    auto R = [](float s) { return -road(s).wr; };
    auto L = [](float s) { return road(s).wl; };

    // Edge lines. The right one opens where the pit entry lane leaves the road.
    P.strip(-640, 1800, [&](float s) { return L(s) - LINE + .09f * ramp(706, 716, s); }, L, H_PAINT, P.edge);
    P.strip(-640, -202, R, [&](float s) { return R(s) + LINE; }, H_PAINT, P.edgeFar);   // worn: frame 306 reads 155 where the full white gave 200
    P.strip(-172, 1800, R, [&](float s) { return R(s) + LINE; }, H_PAINT, P.edge);

    // Timing line, start line, grid.
    P.worn(-.13f, .13f, R(0) + LINE + .001f, L(0) - LINE - .001f, H_PAINT + .0001f, P.oldWhite, .40f, 97); P.lip(.134f, .26f, R(0) + LINE + .001f, L(0) - LINE - .001f, .85f);
    P.worn(START_LINE -.13f, START_LINE + .13f, R(START_LINE) + LINE + .001f, L(START_LINE) - LINE - .001f, H_PAINT + .0001f, P.oldWhite, .40f, 98); P.lip(START_LINE + .134f, .26f, R(START_LINE) + LINE + .001f, L(START_LINE) - LINE - .001f, .85f);
    P.grid();

    // Pit exit. One thin line runs from the painted border past the end of the pit wall, across the edge line and up to the middle of
    // the road, where it becomes the solid divider that ends at the line across the road.
    const float X = LINE + .001f;
    auto offset = [](float s, auto y) { const Road r = road(s); float d = 0; for (int i = 0; i < 3; i++) d = (y(r.p.x + r.left.x * d) - r.p.y) / r.left.y; return d; };   // of a line given as y(x) in the world
    auto stem = [&](float s) { return offset(s, [](float) { return STEM_Y; }); };
    auto thin = [&](float s) { return offset(s, [](float x) { return THIN_Y + THIN_SLOPE * (x - 560); }); };
    static const Key EDGE0[] = {{405.9f, 4.44f}, {411.7f, 4.85f}, {417.6f, 5.16f}, {423.4f, 5.26f}, {429.3f, 5.26f}};
    auto border = [&](float s) { return std::max(0.f, std::min(keyed(EDGE0, s), R(s) - thin(s) - THIN_W / 2)); };   // outer edge of the outermost red, outward from the edge line
    auto diagonal = [&](float s) { return s < 440 ? std::max(thin(s), R(s) - keyed(EDGE0, s) - THIN_W / 2) : thin(s); };
    float TIP = 470; while (border(TIP) > 0 && TIP < 520) TIP += .05f;   // where the border closes on the edge line
    float CORNER = CORNER_X; for (int i = 0; i < 4; i++) { const Road r = road(CORNER); CORNER += CORNER_X - (r.p.x + r.left.x * stem(CORNER)); }
    P.strip(405.9f, CORNER, [&](float s) { return diagonal(s) - THIN_W / 2; }, [&](float s) { return diagonal(s) + THIN_W / 2; }, H_PAINT + .0004f, P.clean);
    // The far part is painted narrower: frames 404 and 420 both read .27 m up to x = 618 and .25 m from x = 630 on.
    auto half = [](float s) { return .5f * (STEM_W - .024f * ramp(617, 631, s)); };
    P.strip(CORNER, DIV1, [&](float s) { return stem(s) - half(s); }, [&](float s) { return stem(s) + half(s); }, H_PAINT + .0004f, P.clean);
    P.strip(DIV1, DIV1 + .30f, [&](float s) { return R(s) + X; }, [&](float s) { return L(s) - X; }, H_PAINT, P.clean);

    // Bands beside the pit wall, outward from the edge line: red, white, and red to the foot of the wall. Past the wall the inner red and
    // white run on, a border of red, white and red lies along the thin line, and white fills the gap until the line cuts them off.
    {
        auto lay = [&](float s0, float s1, auto a, auto b, int m) { P.strip(s0, s1, [&](float s) { return R(s) - .001f - std::max(a(s), b(s)); }, [&](float s) { return R(s) - .001f - a(s); }, H_PAINT, m); };
        auto to = [](float v) { return [v](float) { return v; }; };
        const float r1 = .59f, w2 = 1.22f, r3 = 1.80f, V0 = 405.9f, WALL = -7.5f - PIT_WALL_Y - .004f;
        lay(BAND_IN, V0, to(0), to(r1), P.bandRed); lay(BAND_IN, V0, to(r1), to(w2), P.band); lay(BAND_IN, WALL_END, to(w2), to(WALL), P.bandRed); lay(WALL_END, V0, to(w2), to(r3), P.bandRed);
        auto upTo = [&](float v) { return [&, v](float s) { return std::min(v, border(s)); }; };
        auto past = [&](float w, float v) { return [&, w, v](float s) { return std::min(std::max(border(s) - w, v), std::max(border(s), v)); }; };
        lay(V0, TIP, to(0), upTo(r1), P.bandRed);                                       // inner red, last to close
        lay(V0, TIP, to(r1), [&](float s) { return std::clamp(border(s) - .59f, r1, w2); }, P.band);
        lay(V0, TIP, to(w2), [&](float s) { return std::clamp(border(s) - 1.22f, w2, r3); }, P.bandRed);
        lay(V0, TIP, to(r3), past(1.81f, r3), P.band);                                 // fill
        lay(V0, TIP, past(1.81f, r3), past(1.22f, r3), P.bandRed);
        lay(V0, TIP, past(1.22f, w2), past(.59f, w2), P.band);
        lay(V0, TIP, past(.59f, r1), past(0, r1), P.bandRed);
    }

    // Hatching right of the pit exit: a thin line that leaves the edge line, then five wide stripes. All veer away behind s = 552 and
    // run up to the grass, which cuts them off on a slant.
    {
        auto veer = [](float s) { return .085f * std::max(0.f, 552.f - s); };
        P.strip(470, 549, [&](float s) { return R(s) - .125f - veer(s + 2) - .125f; }, [&](float s) { return R(s) - .125f - veer(s + 2) + .125f; }, H_PAINT + .0002f, P.edge);
        // Front edge of the grass, the same points as in track_artist's bh_track.cpp. Frame 1320 shows each stripe running up to it.
        const float TURF[][2] = {{579.8f, -14.5f}, {583, -11}, {588, -9.5f}, {591.2f, -8.7f}, {594.4f, -8}, {598, road(598).p.y - road(598).wr - .03f}};
        auto turf = [&](float s) { int i = 1; while (i < 5 && s > TURF[i][0]) i++; return TURF[i - 1][1] + (TURF[i][1] - TURF[i - 1][1]) * (s - TURF[i - 1][0]) / (TURF[i][0] - TURF[i - 1][0]) - road(s).p.y; };
        for (float e : {1.05f, 2.3f, 3.45f, 4.6f, 5.8f}) {
            auto mid = [&](float s) { return R(s) - e - veer(s); }; float s1 = 579; while (turf(s1) < mid(s1) + .30f && s1 < 598) s1 += .05f;
            P.strip(468.f + 1.5f * e, s1, [&](float s) { return std::max(mid(s) - .30f, turf(s)); }, [&](float s) { return mid(s) + .30f; }, H_PAINT, P.edge);
        }
    }

    // Pit entry and the pit lane lines clear of the garages.
    {
        auto lane = [&](float s0, float s1, float o) { P.strip(s0, s1, [=](float s) { return pit(s).p.y + o - .06f; }, [=](float s) { return pit(s).p.y + o + .06f; }, H_PAINT, P.clean, 1.f); };
        lane(-112, -62, -1.80f); lane(-112, -62, 1.80f); lane(428, 446, -1.80f);   // past s = 406 the painted border is the left line
        auto entry = [](float s) { return -.1f - 6.8f * (s + 194) / 79.f; };
        P.strip(-194, -109.5f, [&](float s) { return entry(s) - .06f; }, [&](float s) { return entry(s) + .06f; }, H_PAINT + .0004f, P.clean, 1.f);
        P.strip(-113.1f, -112.9f, [](float) { return -13.5f; }, [](float) { return -7.0f; }, H_PAINT + .0006f, P.clean);
        Paint::Pts q; for (auto& e : PIT_ENTRY_EDGE) q.push_back(V(e[0], e[1] + .06f, 0)); P.line(q, .12f, H_PAINT + .0002f, P.clean);
    }

    // White lines either side of the service road behind the pit exit: x, and metres out from the edge line.
    {
        auto along = [&](std::initializer_list<Key> k) { Paint::Pts q; for (Key e : k) q.push_back(V(e.s, road(e.s).p.y + R(e.s) - e.v, 0)); return q; };
        P.line(along({{619.3f, -.1f}, {622.6f, .45f}, {626.f, 1.4f}, {630.f, 3.5f}, {633.4f, 6.2f}, {637.2f, 10.5f}, {640.7f, 17.6f}, {643.9f, 26.4f}, {645.3f, 32.f}}), .30f, H_PAINT + .0002f, P.white);
        P.line(along({{646.3f, .05f}, {650.1f, 8.1f}, {652.6f, 16.9f}, {655.1f, 25.f}, {657.3f, 32.4f}}), .30f, H_PAINT + .0002f, P.white);
    }

    // Tyre marks that run on past the kerbs, over grass or run-off asphalt. shade: that surface's four darker versions.
    auto scuff = [&](const Paint::Pts& q, float width, int depth, const int (&shade)[4], float h) {
        static int id = 0; id++; Paint::Pts c = Paint::curve(q, .25f); int n = int(c.size()); static const float E[5] = {-1.f, -.62f, .05f, .66f, 1.f}; static const int W[4] = {-1, 0, 0, -1};
        auto z = [&](V p) { p.z = ground(p.x, p.y) + h + .00001f * (id % 40); return p; };
        auto side = [&](int k) { V d = c[std::min(k + 1, n - 1)] - c[std::max(k - 1, 0)]; return unit(V(-d.y, d.x, 0)) * (width / 2); };
        for (int k = 0; k + 1 < n; k++) {
            float end = std::min({k * .25f, (n - 2 - k) * .25f, 1.f}); V a = side(k), b = side(k + 1);
            for (int j = 0; j < 4; j++) {
                int d = depth + W[j] - (end < .5f) - (noise(k * .19f, float(id), 71) < .34f); if (d < 0) continue;
                P.face(z(c[k] + a * E[j]), z(c[k + 1] + b * E[j]), z(c[k + 1] + b * E[j + 1]), z(c[k] + a * E[j + 1]), shade[std::min(d, 3)]);
            }
        }
    };

    // Turn 1 outside: 26 red blocks on the approach, a long white piece at the bend, then a narrow kerb round to Turn 2.
    using B = Paint::Block; float endT1;
    {
        std::vector<B> b{{4.6f, false, .05f, 1.35f}};
        for (int i = 0; i < 26; i++) { b.push_back({2.15f, true, 1.35f, 1.35f}); if (i < 25) b.push_back({2.274f, false, 1.35f, 1.35f}); }
        b.push_back({6.1f, false, 1.35f, .57f}); endT1 = P.kerb(1, Paint::edgeNear(1, 597.7f, 8.1f), b, 1);
        const float T2 = 801.f; float run = 0; for (float s = endT1; s < T2; s += .25f) run += len(at(s + .25, L(s + .25f), 0) - at(s, L(s), 0));
        int n = std::max(2, int(run / 2.24f + .5f)); if (n % 2 == 0) n++; b.clear();
        for (int i = 0; i < n; i++) b.push_back({run / n * (i % 2 ? 1.03f : .97f), i % 2 == 0, .57f, .57f});
        float s = P.kerb(1, endT1, b, 2);
        b.clear(); b.push_back({3.f, false, .57f, 1.45f}); for (int i = 0; i < 29; i++) b.push_back({.95f, i % 2 == 0, 1.45f, 1.45f}); b.push_back({2.6f, false, 1.45f, .05f});
        P.kerb(1, s, b, 3);
    }
    // Turn 1 inside: white wedge, then red and white round the apex, tapering out along the edge line.
    {
        std::vector<B> b{{4.9f, false, .04f, 1.35f}, {2.7f, true, 1.45f, 1.45f}, {2.8f, false, 1.4f, 1.35f}, {2.6f, true, 1.4f, 1.4f}, {2.7f, false, 1.4f, 1.25f}, {4.6f, true, 1.25f, .03f}};
        P.kerb(-1, Paint::edgeNear(-1, 703.2f, -8.2f), b, 4);
        V p(710.5f, -12.03f, ground(710.5f, -12.03f) - .01f); const V Z(0, 0, 1);   // flexible marker post behind the apex, .72 m, foot on the ground
        for (int i = 0; i < 5; i++) S.cyl(p + Z * (.144f * i), p + Z * (.144f * (i + 1)), .050f, i % 2 ? P.postWhite : P.post, 20, i == 4);
    }
    // Last corner outside, back to where the cream run-off starts, 1.5 m wide and 1.2 m at the near end. Block length from an aerial photo.
    {
        const float S0 = -545, S1 = -231; float run = 0; for (float s = S0; s < S1; s += .25f) run += len(at(s + .25f, L(s + .25f), 0) - at(s, L(s), 0));
        const int n = int(run / 2.18f + .5f); std::vector<B> b;
        for (int i = 0; i < n; i++) { const float a = i < 1 ? .05f : 1.5f - .3f * ramp(.75f, 1, float(i) / n), e = i == n - 1 ? .05f : 1.5f - .3f * ramp(.75f, 1, float(i + 1) / n); b.push_back({run / n, i % 2 == 0, a, e}); }
        P.kerb(1, S0, b, 6, true);
        auto patch = [&](float s0, float s1, float a0, float a1, float b0, float b1, int m) {   // metres outside the left line at s0 and s1
            P.strip(s0, s1, [&](float s) { return L(s) + a0 + (a1 - a0) * (s - s0) / (s1 - s0); }, [&](float s) { return L(s) + b0 + (b1 - b0) * (s - s0) / (s1 - s0); }, -.0045f, m, 1.f);
        };
        patch(-302, -282, 4.0f, 3.75f, 5.35f, 4.9f, P.farYellow); patch(-273, -231, 3.6f, 3.35f, 4.5f, 3.7f, P.farOrange);
    }
    // Turn 3 inside, long blocks.
    float endT3;
    { std::vector<B> b{{2.2f, false, .05f, 1.f}}; for (int i = 0; i < 19; i++) b.push_back({2.2f, i % 2 == 0, 1.f, 1.f}); b.push_back({2.2f, false, 1.f, .05f}); endT3 = P.kerb(-1, 911, b, 5); }

    // Painted green behind the narrow kerbs, and the thin strip on the other edge.
    // Its outer edge is traced: frame 640 for the first seven points after x = 720, the overhead map for the rest down to y = -29. The start
    // lies on track_artist's verge, which has the same finish; the inner edge runs under the kerb, so nothing can show between them.
    {
        const Paint::Pts edge{{709, 10.6f}, {714, 11.2f}, {718.6f, 11.1f}, {721.8f, 9.2f}, {723.6f, 7.8f}, {725.3f, 6.2f}, {727.4f, 4.1f}, {728.7f, 2.5f}, {729.5f, .4f}, {730.2f, -2}, {730.8f, -4.5f}, {730.8f, -7},
            {730.6f, -10}, {730.2f, -12.9f}, {729.5f, -16.8f}, {728.2f, -20.8f}, {726.3f, -24.9f}, {723.5f, -28.9f}};
        std::vector<Key> o; float q = Paint::edgeNear(1, 709, 8.1f, 690, 720);
        for (V w : Paint::curve(edge, .5f)) { Key k = Paint::locate(w, q); if (o.empty() || k.s > o.back().s + .05f) o.push_back({k.s, k.v - L(k.s)}); q = k.s; }
        auto outer = [&](float s) {
            if (s >= o.back().s) return std::max(o.back().v + (2.25f - o.back().v) * ramp(o.back().s, o.back().s + 8, s), 0.f) + 1.9f * ramp(790, 806, s) - 3.7f * ramp(826, 846, s);
            size_t i = 1; while (i + 1 < o.size() && s > o[i].s) i++;
            return o[i - 1].v + (o[i].v - o[i - 1].v) * sat((s - o[i - 1].s) / (o[i].s - o[i - 1].s));
        };
        // track_artist's mat runs 2.4 m out under this strip, 3.1 m at its end; a rounded maximum of the two leaves no corner where their edges cross.
        auto wide = [&](float s) { float a = outer(s), m = (2.4f + .8f * ramp(743, 751, s)) * ramp(706, 717, s) * (1 - ramp(752, 774, s)); return m > 0 ? .5f * (a + m + std::sqrt((a - m) * (a - m) + .16f * sat(m))) : a; };
        P.strip(o.front().s, 846, [&](float s) { return L(s) + .45f; }, [&](float s) { return L(s) + std::max(.45f, wide(s)); }, H_PAINT, P.green, .25f);
        // Tyre marks over the run-off. They lie between the run-off asphalt and both greens, start under the green and so end exactly at its
        // edge. The clip shows no marks on the green itself.
        scuff({{723.9f, 6.3f}, {725.5f, 7.3f}, {727.5f, 7.75f}, {729.5f, 7.2f}, {731.4f, 6.1f}, {733.2f, 4.4f}}, .30f, 3, P.apronRub, -.0060f); scuff({{724.6f, 5.2f}, {726.2f, 6.1f}, {727.4f, 6.25f}, {728.6f, 5.7f}, {729.8f, 4.8f}}, .28f, 2, P.apronRub, -.0060f);
        scuff({{727.7f, 3.4f}, {729.3f, 1.9f}, {729.9f, 1.2f}, {730.5f, .2f}, {731.2f, -1.6f}}, .30f, 2, P.apronRub, -.0060f); scuff({{728.2f, -.1f}, {730.2f, .8f}, {731.6f, 1.25f}, {733.1f, 1.2f}}, .28f, 3, P.apronRub, -.0060f);
        scuff({{728.1f, .9f}, {729.9f, 1.8f}, {731.2f, 2.5f}, {733.1f, 3.0f}}, .28f, 2, P.apronRub, -.0060f);
        scuff({{727.4f, -17.8f}, {729.6f, -18.2f}, {731.4f, -18.7f}, {733.0f, -19.6f}}, .32f, 3, P.apronRub, -.0060f); scuff({{727.0f, -19.4f}, {729.0f, -20.0f}, {730.8f, -20.9f}, {732.0f, -21.9f}}, .32f, 2, P.apronRub, -.0060f);
    }
    // Old marks across the grass inside Turn 1, from the overhead map.
    scuff({{709.f, -10.6f}, {708.3f, -11.5f}, {706.3f, -14.9f}, {704.2f, -19.3f}, {703.4f, -22}}, .34f, 3, P.greenRub, .0016f); scuff({{707.6f, -9.7f}, {707.2f, -10.3f}, {704.95f, -14.4f}, {703.6f, -16.8f}}, .34f, 2, P.greenRub, .0016f);
    scuff({{703.6f, -9.9f}, {706.3f, -10.9f}, {708.7f, -11.6f}, {710.6f, -12.4f}}, .32f, 3, P.greenRub, .0016f); scuff({{705.6f, -9.4f}, {708, -10.2f}, {710.3f, -11.2f}}, .32f, 2, P.greenRub, .0016f);
    scuff({{710.0f, -14.8f}, {708.9f, -15.2f}, {707.9f, -16}}, .30f, 2, P.greenRub, .0016f); scuff({{708.7f, -18.5f}, {707.5f, -19.3f}, {707.0f, -20.1f}}, .30f, 2, P.greenRub, .0016f);
    auto behind3 = [&](float s) { return .02f + 1.03f * sat((s - 911) / 2.1f) * sat((endT3 - s) / 2.1f); };
    P.strip(748, 1010, [&](float s) { return R(s) - behind3(s) - 1.0f * ramp(748, 756, s) * (1 - ramp(1000, 1010, s)); }, [&](float s) { return R(s) - behind3(s); }, H_PAINT, P.green);

    // Pale grey panels on the run-off outside Turn 1 (the third runs on out of the map), and the thin orange line across the grass.
    {
        auto quad = [&](V a, V b, V c, V d, int m) { auto z = [](V p) { p.z = ground(p.x, p.y) + H_PAINT; return p; }; const int n = std::max(1, int(std::max(len(b - a), len(c - b)) / 1.5f));
            auto at2 = [&](int i, int j) { const float u = float(i) / n, v = float(j) / n; return z((a * (1 - u) + b * u) * (1 - v) + (d * (1 - u) + c * u) * v); };   // small pieces, so that they follow the hill
            for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) P.face(at2(i, j), at2(i + 1, j), at2(i + 1, j + 1), at2(i, j + 1), m); };
        quad({732.f, -13.6f}, {736.1f, -13.9f}, {737.5f, 9.f}, {733.3f, 9.f}, P.grey);
        quad({720.75f, -36.4f}, {723.9f, -38.6f}, {734.75f, -17.9f}, {731.75f, -15.75f}, P.grey);
        quad({708.4f, -58.3f}, {710.6f, -60.4f}, {721.5f, -40.f}, {719.2f, -38.f}, P.grey);
        quad({699.53f, 9.6f}, {699.60f, 9.6f}, {699.60f, 15.5f}, {699.53f, 15.5f}, P.orange);
    }

    // Rubber: a soft field over the whole road, then single marks.
    P.field(-420, 690, 1.f); P.field(690, 770, .25f); P.field(770, 960, .5f); P.field(960, 1560, 1.f);
    P.ridges(40, 306);
    // Traced on the map: braking marks into Turn 1. Frame 580 shows them faint from above, fading in and out over many metres.
    P.trace({{574, 6.35f}, {600, 6.4f}, {620, 6.4f}, {646, 6.45f}}, .30f, .25f, 26, 22);
    P.trace({{612, 6.2f}, {626, 6.6f}, {634, 6.85f}, {646, 7.0f}}, .26f, .20f, 14, 12);
    P.trace({{624, 5.85f}, {645, 5.95f}, {661, 6.0f}, {672, 5.8f}, {690, 5.3f}}, .36f, .27f, 22, 22);
    P.trace({{612, 5.4f}, {640, 5.35f}, {661, 4.65f}, {671, 4.5f}, {688, 3.9f}}, .28f, .18f, 24, 18);
    P.trace({{628, 2.9f}, {650, 3.05f}, {666, 3.15f}, {671, 2.9f}, {678, 2.15f}, {684, 1.35f}}, .22f, .22f, 18, 14);
    P.trace({{622, 2.25f}, {645, 2.4f}, {662, 2.32f}, {675, 2.05f}, {681, 1.9f}, {689, 1.9f}}, .22f, .22f, 18, 14);
    P.trace({{632, 1.75f}, {655, 1.65f}, {669, 1.25f}, {680, .75f}, {690, 0.f}, {695.5f, -.3f}, {703, -.9f}}, .22f, .32f, 20, 14);
    P.trace({{661.5f, 2.9f}, {663.5f, 2.45f}, {668.6f, 1.35f}, {671.8f, .35f}, {674.5f, -.35f}}, .20f, .18f, 5, 4);
    P.trace({{672.2f, -2.8f}, {673.2f, -3.05f}, {675.7f, -3.8f}, {679.6f, -5.1f}}, .24f, .26f, 3, 4);
    P.trace({{676.5f, -1.1f}, {679.3f, -1.7f}, {688.5f, -4.f}, {697.5f, -6.4f}, {701.0f, -7.6f}}, .26f, .40f, 7, 5);
    P.trace({{688.5f, -5.1f}, {690.7f, -5.8f}, {694.3f, -6.95f}, {698, -7.75f}}, .24f, .24f, 4, 4);
    P.trace({{608, -.3f}, {625, 1.2f}, {632, 2.4f}, {639.5f, 3.4f}, {645, 4.1f}, {657, 5.0f}}, .46f, .12f, 16, 16);
    P.trace({{692, 5.2f}, {700, 3.7f}, {706, 2.9f}, {710, 2.05f}, {714.5f, .75f}}, .30f, .17f, 7, 6);
    // The car that locked up and ran wide, retraced on frame 640: a double line from the outer tyre, a softer one from the inner.
    P.trace({{701, 4.6f}, {706, 3.35f}, {710, 2.2f}, {712, 1.55f}, {714, .7f}, {716, -.06f}, {718, -1.22f}, {719.5f, -2.5f}, {720.5f, -3.5f}, {721.5f, -4.7f}, {723, -6.15f}, {724.2f, -7.15f}}, .22f, .36f, 9, .8f);
    P.trace({{710.6f, 2.35f}, {712.4f, 1.62f}, {714.3f, .82f}, {716.3f, .02f}, {718.2f, -1.1f}, {719.8f, -2.45f}, {720.7f, -3.35f}, {721.8f, -4.65f}, {723.3f, -6.1f}, {724.3f, -6.95f}}, .13f, .26f, 4, 1.2f);
    P.trace({{710, .95f}, {712, .5f}, {713.9f, -.15f}, {715.5f, -.7f}, {716.8f, -1.3f}, {718, -2.4f}, {719, -3.2f}, {720, -4.1f}, {721, -5.45f}, {722.2f, -7.1f}, {723.4f, -8.4f}}, .24f, .26f, 6, .8f);
    // Traced on driver's-eye frames 1400 and 1430 (position good to about +-0.5 m), run back along the braking zone where they leave the picture.
    P.trace({{632, 1.0f}, {650, .95f}, {668, .75f}, {681, .59f}, {684.4f, .24f}, {686.4f, 0}, {689.2f, -.46f}, {691.4f, -.77f}, {696, -1.5f}, {699, -2.1f}}, .24f, .40f, 24, 7);
    P.trace({{664, -5.0f}, {674, -4.95f}, {684, -5.19f}, {688.2f, -5.81f}, {695, -6.72f}}, .22f, .24f, 9, 5);
    P.trace({{661, -3.9f}, {671, -3.75f}, {680.5f, -3.65f}, {683.4f, -3.53f}, {687.2f, -3.39f}, {691, -3.5f}}, .24f, .18f, 9, 7);
    P.trace({{692, 1.6f}, {696, 1.2f}, {699.9f, -.03f}, {701, -.79f}, {702.5f, -1.78f}, {703.7f, -3.0f}, {704.3f, -4.2f}}, .22f, .16f, 5, 5);
    P.trace({{693, .7f}, {698.5f, -.57f}, {699.9f, -1.04f}, {701.7f, -1.85f}, {703.3f, -3.1f}}, .22f, .17f, 5, 4);
    P.trace({{694, -.2f}, {698.9f, -1.28f}, {700.8f, -1.93f}, {703, -3.0f}, {704.9f, -4.4f}}, .22f, .16f, 5, 5);
    P.trace({{690, .1f}, {694, -.7f}, {698.3f, -1.79f}, {700.7f, -2.47f}, {703.05f, -3.16f}, {705.2f, -4.19f}, {707, -5.6f}, {708.2f, -7.3f}}, .24f, .26f, 7, 6);
    P.trace({{693, -1.0f}, {698.7f, -2.48f}, {702, -3.47f}, {703.6f, -4.04f}, {705.45f, -5.15f}, {707, -6.8f}}, .24f, .16f, 6, 5);
    P.trace({{688, -.6f}, {693, -1.5f}, {697.9f, -2.64f}, {699.5f, -3.15f}, {700.6f, -3.53f}, {702.3f, -4.18f}, {704.35f, -5.34f}, {705.5f, -6.32f}, {706.6f, -7.6f}}, .24f, .28f, 7, 6);
    P.trace({{693.5f, -3.55f}, {697.9f, -3.78f}, {699.5f, -4.1f}, {700.7f, -4.39f}, {701.6f, -4.75f}}, .18f, .36f, 1, .3f);
    P.trace({{693, -4.45f}, {699.6f, -4.83f}, {700.7f, -4.97f}, {702.4f, -5.12f}}, .26f, .18f, 2, 1);
    // The heavy crossing pair on the way out of Turn 1, frames 1506 and 1540; the two frames differ by about 0.7 m, this runs between them.
    P.trace({{714.5f, -21.8f}, {714.6f, -23.4f}, {714.52f, -25.0f}, {714.3f, -26.5f}, {713.85f, -28.4f}, {713.1f, -31.0f}, {712.05f, -34.0f}, {711.3f, -36.1f}, {710.55f, -38.0f}, {709.9f, -39.0f}, {709.1f, -39.7f}}, .32f, .56f, 1.5f, .35f);
    P.trace({{714.0f, -21.4f}, {714.15f, -22.8f}, {714.2f, -24.6f}, {714.14f, -26.6f}, {713.9f, -28.6f}, {713.45f, -30.9f}, {712.6f, -33.9f}, {711.75f, -36.3f}, {711.2f, -38.1f}, {710.4f, -39.9f}}, .30f, .50f, 1.2f, .6f);
    // Doughnuts by the outside kerb: every loop that can be told apart on frame 640, flattened to the ground.
    P.trace({{721.42f, 1}, {721.25f, 1.9f}, {721.5f, 2.7f}, {722, 3.35f}, {722.8f, 3.9f}, {723.5f, 4.07f}, {724.3f, 3.85f}, {724.9f, 3.3f}, {725.4f, 2.5f}, {725.72f, 1.6f}, {725.68f, .9f}}, .2f, .42f, .7f, .7f);
    P.trace({{721.6f, 3.05f}, {721.68f, 2.4f}, {721.85f, 1.6f}, {722.2f, 1}, {722.9f, .4f}, {723.9f, .1f}, {724.9f, .15f}, {725.8f, .5f}, {726.4f, .85f}}, .18f, .38f, .7f, .7f);
    P.trace({{721.75f, 2.6f}, {722.05f, 3.3f}, {723, 3.78f}, {724, 3.65f}, {724.7f, 3.1f}, {725.15f, 2.4f}, {725.35f, 1.6f}}, .17f, .36f, .7f, .7f);
    P.trace({{722.1f, 1.4f}, {722.7f, 1.55f}, {723.3f, 1.58f}, {724, 1.35f}, {724.6f, .9f}, {725, .5f}}, .15f, .34f, .7f, .7f);
    P.trace({{722.3f, 1.75f}, {723, 2.05f}, {723.8f, 1.9f}, {724.4f, 1.6f}}, .14f, .22f, .7f, .7f);
    P.trace({{721.3f, .6f}, {721.8f, .2f}, {722.2f, -.25f}, {723, -.72f}, {724.2f, -.93f}, {725.2f, -.7f}, {726.1f, -.4f}, {726.8f, -.05f}}, .17f, .33f, .7f, .7f);
    P.trace({{720.3f, -.6f}, {720.8f, -1.1f}, {721.5f, -1.55f}, {722.5f, -1.7f}, {723.5f, -1.4f}, {724.2f, -.95f}}, .15f, .18f, .7f, .7f);
    P.trace({{720.25f, -2.62f}, {720.6f, -2.15f}, {721.2f, -1.95f}, {722, -1.92f}, {722.9f, -2.15f}, {723.7f, -2.55f}, {724.4f, -3.1f}, {725.4f, -4.3f}, {726.1f, -5.3f}}, .17f, .32f, .7f, .7f);
    P.trace({{720.22f, -2.45f}, {720.6f, -2.95f}, {721.3f, -3.15f}, {722, -3.12f}, {723.4f, -2.95f}}, .18f, .4f, .7f, .7f);
    P.trace({{725.95f, -.7f}, {725.75f, -1.3f}, {725.3f, -2.05f}, {724.4f, -3.2f}, {723.5f, -3.95f}, {722.5f, -4.4f}, {721.3f, -4.6f}, {720.45f, -4.42f}, {720.05f, -4}}, .18f, .33f, .7f, .7f);
    P.trace({{717.9f, -.95f}, {717.6f, -.6f}, {717.35f, -.1f}, {717.25f, .8f}, {717.3f, 1.6f}, {717.5f, 2.3f}, {718, 2.95f}, {718.7f, 3.25f}, {719.4f, 3.2f}, {720.1f, 2.95f}, {720.7f, 2.4f}, {721.15f, 2.15f}}, .2f, .3f, .7f, .7f);
    P.trace({{717.6f, 2}, {718.4f, 2.35f}, {719.1f, 2.3f}, {719.7f, 2}, {720.6f, 1.95f}}, .16f, .24f, .7f, .7f);
    P.trace({{720, 3.15f}, {719.62f, 2.2f}, {719.55f, 1.2f}, {719.7f, .3f}, {719.9f, -.6f}, {720.35f, -1.45f}}, .2f, .27f, .7f, .7f);
    P.trace({{718.85f, 2.1f}, {718.78f, .9f}, {718.55f, 0}, {718.45f, -1}}, .2f, .2f, .7f, .7f);
    P.trace({{718.05f, 1.75f}, {717.85f, .8f}, {717.6f, .05f}}, .18f, .16f, .7f, .7f);
    P.trace({{719.95f, 3}, {720.6f, 3.6f}, {721.3f, 3.75f}, {722, 3.6f}, {722.5f, 3.15f}}, .17f, .3f, .7f, .7f);
    P.trace({{720.2f, 3.45f}, {720.9f, 4.25f}, {721.7f, 4.65f}, {722.7f, 4.86f}}, .2f, .28f, .7f, .7f);
    P.trace({{720.7f, 4.1f}, {722, 4}, {723, 4.12f}}, .15f, .2f, .7f, .7f);
    P.trace({{719.6f, 3.3f}, {720.5f, 4}, {721.2f, 4.7f}, {721.9f, 5.4f}}, .2f, .26f, .7f, .7f);
    P.trace({{715.8f, 1.45f}, {717.7f, 1.3f}, {718.9f, 1.05f}, {720.2f, .85f}, {721.4f, .55f}}, .16f, .2f, .7f, .7f);
    P.trace({{722.9f, 3.7f}, {723.25f, 2.9f}, {723.35f, 2.1f}, {723.3f, 1.3f}}, .15f, .15f, .7f, .7f);
    P.trace({{721, -.05f}, {720.5f, .4f}, {720.55f, 1}}, .15f, .14f, .7f, .7f);
    // Wide marks along the outside of the corner.
    P.trace({{727, -2.5f}, {726.55f, -3.9f}, {726.45f, -5.65f}, {727, -7.9f}, {727.45f, -10.1f}}, .30f, .18f, 1.5f, 2);
    P.trace({{727.35f, -3.4f}, {727.7f, -5.65f}, {727.8f, -8}}, .28f, .14f, 1.5f, 2);
    P.trace({{724.9f, -10.35f}, {725.35f, -12.2f}, {725.45f, -13.7f}, {725.3f, -16.3f}}, .32f, .22f, 1, 1.5f);
    P.trace({{726.05f, -11.1f}, {726.45f, -13.2f}, {726.4f, -15.8f}, {726.2f, -17.1f}}, .32f, .22f, 1, .6f);
    P.trace({{721.2f, -8}, {722.2f, -9.4f}, {723.7f, -12}}, .28f, .12f, 1.5f, 1.5f);
    P.trace({{722.25f, -19.95f}, {723.4f, -18.8f}, {724.85f, -18.05f}, {726.4f, -17.8f}}, .30f, .30f, .8f, .3f);
    P.trace({{723, -21.1f}, {723.9f, -20.15f}, {725, -19.5f}, {726.1f, -19.4f}}, .30f, .26f, .8f, .3f);
    for (int i = 0; i < 18; i++) {   // arcs through Turns 2 and 3
        float a = 752 + 169 * rnd(i, 1, 41); P.pair(a, 13 + 24 * rnd(i, 2, 41), 5.2f * (rnd(i, 3, 41) - .5f), 5.2f * (rnd(i, 4, 41) - .5f), .14f + .24f * rnd(i, 5, 41), 2.2f * (rnd(i, 6, 41) - .5f), .28f);
    }
    for (int i = 0; i < 10; i++) P.pair(-60 + 640 * rnd(i, 1, 51), 18 + 40 * rnd(i, 2, 51), -5.5f * rnd(i, 3, 51), -5.5f * rnd(i, 4, 51), .03f + .05f * rnd(i, 5, 51), 0, .30f);
    // One car's S-shaped skid by the pit wall, traced on frame 333, placed through the live lens.
    P.mark({{330.3f, -5.38f}, {332.0f, -5.54f}, {335.2f, -5.59f}, {338.2f, -5.51f}, {342.1f, -5.32f}, {347.2f, -5.06f}, {354.1f, -4.71f}, {361.3f, -4.36f}, {369.2f, -4.02f}, {377.7f, -3.72f}, {387.3f, -3.41f}, {395.3f, -3.17f},
            {399.7f, -3.04f}, {403.0f, -2.98f}, {407.0f, -3.00f}, {410.1f, -3.14f}, {412.4f, -3.34f}, {414.7f, -3.54f}}, .33f, .56f, 1.f, 14.f);
    P.mark({{327.4f, -6.76f}, {330.0f, -6.84f}, {333.6f, -6.84f}, {337.9f, -6.79f}, {346.6f, -6.61f}, {353.8f, -6.24f}, {361.0f, -5.87f}, {368.8f, -5.55f}, {379.3f, -5.22f}, {388.0f, -4.95f}, {393.7f, -4.73f}, {397.3f, -4.61f},
            {401.2f, -4.61f}, {403.9f, -4.72f}, {406.6f, -4.94f}, {408.8f, -5.19f}, {412.2f, -5.46f}, {418.6f, -5.61f}}, .33f, .60f, 1.f, 16.f);

    // Paving joints: sealed seams along the road and the day joints across it.
    auto seam = [&](float s) { return L(s) - 6.55f + .05f * (noise(s / 7.f, 0, 61) - .5f); };
    P.strip(-640, 700, [&](float s) { return seam(s) - .009f; }, [&](float s) { return seam(s) + .009f; }, .00285f, P.joint, 1.f);
    for (float s : {-262.f, -118.f, 71.f, 336.f, 517.f, 676.f}) P.strip(s, s + .018f, [&](float q) { return R(q) + X; }, [&](float q) { return L(q) - X; }, .00288f, P.joint);
}
}   // namespace bh
