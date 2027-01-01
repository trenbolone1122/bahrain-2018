// Trackside signage of the Sakhir straight and Turns 1 to 4, race weekend of April 2018.
//
// What stands where is read from the reference clip; positions along the road are good to about 6 m where noted as measured, across it to
// about 0.5 m. Marks are published artwork held as outlines (sources in bh_sign_marks.h and brand_marks.h).
// Steelwork, fixings and backs are authored reconstructions. sign() does not depend on time;
// display() holds the one screen whose advert changes.
#include <map>
#include <tuple>
#include "bh_sign.h"
#include "bh_sign_kit.h"
#include "bh_sign_pitboards.h"
#include "bh_sign_burst.h"
#include "bh_barrier.h"
namespace bh {
namespace sg {
constexpr float DECK = .10f;     // top of the walkway behind the pit wall, which ends with the wall at x 395
constexpr float LED = 1.55f;     // radiance of full white on a screen; floodlit white paint is about 1
constexpr float GANTRY_X = 279, LIGHTS2_X = 286, TOWER_X = 368, EXIT_X = 396.4f, FAR_BRIDGE_X = -300, PIT_LED_X = -106, T3_GANTRY_S = 1085;

static Mats materials(Scene& S) {
    Mats m;
    auto ink = [&](unsigned h, float r = .42f, float c = .08f) { return S.mat(rgb(h), r, 0, PLAIN, c); };
    auto led = [&](V c, float e) { return S.mat({.018f, .018f, .020f}, .55f, 0, PLAIN, 0, c * e); };
    m.galv = S.mat({.52f, .535f, .54f}, .47f, 1, STEEL); m.alu = S.mat({.77f, .78f, .79f}, .33f, 1, STEEL); m.bolt = S.mat({.62f, .62f, .60f}, .36f, 1, STEEL);
    m.steel = S.mat({.60f, .61f, .61f}, .42f, 0, PAINT, .12f); m.dark = S.mat({.012f, .012f, .013f}, .62f, 0, PLAIN);
    m.black = S.mat({.020f, .020f, .022f}, .38f, 0, PAINT, .12f); m.plastic = S.mat({.030f, .031f, .033f}, .52f, 0, PLAIN);
    m.back = S.mat({.42f, .425f, .43f}, .60f, 0, FABRIC); m.rubber = S.mat({.020f, .020f, .020f}, .85f, 0, RUBBER);
    m.concrete = S.mat({.35f, .345f, .33f}, .90f, 0, CONCRETE);
    m.white = ink(0xf1f1ee); m.bridge = ink(0xe9eaea, .5f, .04f); m.green = ink(0x006039); m.crown = ink(0xd6c63a, .34f, .16f);
    m.yellow = ink(0xf6cf00); m.pirelli = ink(0xc8141c); m.dhl = ink(0xc9081c); m.gold = ink(0xa38e5d); m.navy = ink(0x1e2947);
    
    m.floorRed = S.mat(rgb(0x8a2a2e), .80f, 0, ROADPAINT); m.floorInk = S.mat(rgb(0xd6d6d2), .72f, 0, ROADPAINT);
    // Ground logo in Turn 1: each ink runs from sound paint to worn paint, measured on clip frame 650.
    for (int i = 0; i < TONES; i++) { const float t = float(i) / (TONES - 1); m.goldWear[i] = S.mat(mix(rgb(0x7f765f), rgb(0xb4ad9e), t), .74f, 0, PLAIN); m.navyWear[i] = S.mat(mix(rgb(0x4c5676), rgb(0x8a93aa), t), .74f, 0, PLAIN); m.sheetWear[i] = S.mat(mix(rgb(0xe2e4ea), rgb(0xd2d5de), t), .74f, 0, PLAIN); }
    m.bezel = S.mat({.012f, .012f, .013f}, .30f, 0, PAINT, .2f); m.lensOff = S.mat({.055f, .006f, .005f}, .10f, 0, PLAIN, .9f);
    m.lampGreen = led({0, 1, .78f}, 1.35f); m.lampRim = led({0, 1, .78f}, 1.15f); m.lampEdge = led({0, 1, .80f}, .70f);   // turquoise as on frames 446 to 491; brighter than this it burns out to white
    m.tower = S.mat({.008f, .060f, .042f}, .46f, 0, PLAIN, .06f); m.ledRolex = led({.88f, .92f, 0}, 1.10f); m.signGold = S.mat({.82f, .76f, .035f}, .36f, 0, PLAIN, .12f); m.screen = S.mat({.010f, .010f, .011f}, .55f, 0, PLAIN);
    m.ledWhite = led({.93f, .97f, 1}, LED); m.ledYellow = led({1, .76f, .02f}, LED); m.ledRed = led({.80f, .02f, .03f}, LED); m.ledPirelli = led({.86f, .015f, .02f}, LED);
    m.ledBlue = led({.18f, .55f, 1}, LED); m.ledOrange = led({1, .30f, .01f}, LED); m.ledPale = led({.55f, .80f, 1}, LED); m.ledGrey = led({.05f, .052f, .055f}, LED); m.ledGold = led({1, .86f, .08f}, LED);
    m.dial = led({.80f, .92f, .92f}, .85f);
    return m;
}

// ---- Artwork ---------------------------------------------------------------------------------------------
static void mark(Scene& S, const Sheet& q, const char* id, const char* part, float x, float y, float k, float lift, int m) {
    for (const auto& t : bhmarks::triangles(id, part, .0006f / k)) {
        P2 a[3]; for (int i = 0; i < 3; i++) a[i] = {x + t[i].x * k, y + t[i].y * k};
        drape(S, q, a[0], a[1], a[2], lift, m);
    }
}
// The mark's own box is centred on (x, y).
static void centred(Scene& S, const Sheet& q, const char* id, const char* part, float x, float y, float k, float lift, int m) {
    const auto* b = bhmarks::find(id, part); if (b) mark(S, q, id, part, x - (b->x0 + b->x1) * .5f * k, y - (b->y0 + b->y1) * .5f * k, k, lift, m);
}
// Falcon left of the word, Arabic above the word, as one line-up.
static void gulfAir(Scene& S, const Mats& M, const Sheet& q, float x, float y, float k, float lift) {
    const auto *f = bhmarks::find("GULFAIR", "FALCON"), *w = bhmarks::find("GULFAIR", "WORD"); if (!f || !w) return;
    const float ox = x - (f->x0 + w->x1) * .5f * k, oy = y - (f->y0 + f->y1) * .5f * k;
    mark(S, q, "GULFAIR", "FALCON", ox, oy, k, lift, M.gold); mark(S, q, "GULFAIR", "ARABIC", ox, oy, k, lift, M.gold); mark(S, q, "GULFAIR", "WORD", ox, oy, k, lift, M.navy);
}
static void rolex(Scene& S, const Sheet& q, float x, float y, float k, float lift, int m) {   // crown over the word, box centred
    const auto *w = bhmarks::find("ROLEX", "WORD"), *c = bhmarks::find("ROLEX", "CROWN"); if (!w || !c) return;
    const float ox = x - w->x1 * .5f * k, oy = y - (w->y0 + c->y1) * .5f * k;
    mark(S, q, "ROLEX", "WORD", ox, oy, k, lift, m); mark(S, q, "ROLEX", "CROWN", ox, oy, k, lift, m);
}
static void dhl(Scene& S, const Sheet& q, float x, float y, float k, float lift, int m) {
    const float ox = x - bhmarks::find("DHL", "STRIPES")->x1 * .5f * k, oy = y - .5f * k;
    mark(S, q, "DHL", "LETTERS", ox, oy, k, lift, m); mark(S, q, "DHL", "STRIPES", ox, oy, k, lift, m);
}
// Flat sheet of thickness 2t whose printed face passes through q.
static void slab(Scene& S, const Sheet& q, float w, float h, float t, int m) { block(S, q.o - q.n * (t + .002f), q.r, q.u, q.n, {w * .5f, h * .5f, t}, .002f, m); }
static Sheet facing(V o, V n) { n = unit(n); return {o, unit(cross(Z, n)), Z, n, nullptr}; }   // upright board, reader looks along -n
static void rim(Scene& S, const Sheet& q, float w, float h, float b, int m) {
    for (float s : {-1.f, 1.f}) {
        block(S, q.o + q.u * (s * (h * .5f + b * .5f)) - q.n * .012f, q.r, q.u, q.n, {w * .5f + b, b * .5f, .026f}, .003f, m);
        block(S, q.o + q.r * (s * (w * .5f + b * .5f)) - q.n * .012f, q.r, q.u, q.n, {b * .5f, h * .5f, .026f}, .003f, m);
    }
}
static void post(Scene& S, const Mats& M, V foot, float h, float r = .045f) {
    S.cyl(foot - Z * .05f, foot + Z * h, r, M.galv, 20); S.cyl(foot, foot + Z * .015f, r * 2.6f, M.galv, 24);
    for (int i = 0; i < 4; i++) bolt(S, foot + rot(V{r * 2.f, 0, 0}, Z, PI * (.25f + .5f * i)) + Z * .015f, Z, .009f, M.bolt);
}

// ---- Light panels ------------------------------------------------------------------------------------------
// One black panel with two columns of four lamps, all off, on the face towards oncoming cars. c is the centre, n the travel direction.
static void lightPanel(Scene& S, const Mats& M, V c, V n, float w, float h) {
    const V r = unit(cross(Z, n)); block(S, c, r, Z, n, {w * .5f, h * .5f, .055f}, .012f, M.black);
    for (float s : {-1.f}) for (int i = 0; i < 4; i++) for (float x : {-.235f, .235f}) {
        const V d = n * s, p = c + r * (x * w) + Z * (h * (.375f - .25f * i)) + d * .055f; const float a = std::min(w * .19f, h * .10f);
        S.cyl(p, p + d * .008f, a * 1.14f, M.bezel, 28); S.sphere(p + d * .006f, V{a, a, a}, M.lensOff, 24, 12);
        std::vector<V> e; for (int j = 0; j <= 14; j++) { float g = PI * j / 14; e.push_back(r * (a * 1.16f * std::cos(g)) + Z * (a * 1.16f * std::sin(g))); }
        for (int j = 0; j < 14; j++) {
            const V g0 = unit(e[j]), g1 = unit(e[j + 1]); const float d0 = .03f + .07f * std::sin(PI * j / 14), d1 = .03f + .07f * std::sin(PI * (j + 1) / 14);
            for (float t : {1.f, -1.f}) { const V k0 = p + e[j] - g0 * (t < 0 ? .002f : 0), k1 = p + e[j + 1] - g1 * (t < 0 ? .002f : 0);
                S.smooth({k0, g0 * t, {}}, {k1, g1 * t, {}}, {k1 + d * d1, g1 * t, {}}, M.bezel); S.smooth({k0, g0 * t, {}}, {k1 + d * d1, g1 * t, {}}, {k0 + d * d0, g0 * t, {}}, M.bezel); }
        }
    }
}
// Traffic light head, three round lamps on both faces; lit is the lamp that is on, -1 for none.
static void signalHead(Scene& S, const Mats& M, V c, float w, float h, int lit) {
    const V n{1, 0, 0}, r{0, 1, 0}; block(S, c, r, Z, n, {w * .5f, h * .5f, .07f}, .014f, M.black);
    for (float s : {-1.f, 1.f}) for (int i = 0; i < 3; i++) {
        const V d = n * s, p = c + Z * (h * (.32f - .32f * i)) + d * .07f; const float a = w * .33f;
        S.cyl(p, p + d * .008f, a * 1.12f, M.bezel, 32);
        if (i == lit) {   // hot centre of the lens, and its spill on the housing
            S.sphere(p + d * .016f, V{.0125f, a * .52f, a * .52f}, S.mat({.018f, .018f, .020f}, .55f, 0, PLAIN, 0, V{.25f, 2.8f, 2.3f}), 24, 12);
            const Sheet q = facing(c + Z * (h * (.32f - .32f * i)) + d * .0715f, d); const float r[3] = {a * 1.10f, a * 1.30f, w * .485f};
            for (int k = 0; k < 2; k++) for (int j = 0; j < 40; j++) { auto at = [&](int e, float R) { const float t = 2 * PI * e / 40; return P2{R * std::cos(t), R * std::sin(t)}; }; const P2 A = at(j, r[k]), B = at(j, r[k + 1]), C = at(j + 1, r[k + 1]), D = at(j + 1, r[k]); const int m = k ? M.lampEdge : M.lampRim; drape(S, q, A, B, C, .001f, m); drape(S, q, A, C, D, .001f, m); }
        }
        S.sphere(p + d * .006f, V{.018f, a, a} * (i == lit ? 1.14f : 1.f), i == lit ? M.lampGreen : M.plastic, 28, 14);
    }
}

// ---- Gulf Air gantry with the start lights -------------------------------------------------------------------
static void startGantry(Scene& S, const Mats& M) {
    const float X = GANTRY_X, y0 = -9.9f, y1 = 14.0f, w = y1 - y0, mid = (y0 + y1) * .5f, h = 2.05f, bot = 6.7f, top = bot + h, D = .55f; const V Y{0, 1, 0}, F{1, 0, 0};
    for (float s : {-1.f, 1.f}) {
        Sheet q = facing({X + s * (D + .06f), mid, bot + h * .5f}, F * s); slab(S, q, w, h, .004f, M.back);
        panel(S, q, -w * .5f, -h * .5f, w * .5f, h * .5f, 0, M.white); rim(S, q, w, h, .035f, M.alu);
        for (int i = -1; i <= 1; i++) gulfAir(S, M, q, i * 7.75f + (s < 0 ? .75f : 0), 0, .42f, .003f);
        for (int i = 1; i < 10; i++) panel(S, q, -w * .5f + w * i / 10 - .002f, -h * .5f, -w * .5f + w * i / 10 + .002f, h * .5f, .0015f, M.back);   // sheet joints
    }
    // Box truss: straight bottom chords, top chords in a shallow arch of 0.8 m.
    const int n = 26; auto arch = [&](float y) { const float u = (y - mid) / (w * .5f); return top - .10f + .8f * (1 - u * u); };
    for (int i = 0; i < n; i++) {
        const float a = y0 + w * i / n, b = y0 + w * (i + 1) / n, za = arch(a), zb = arch(b), z0 = bot + .12f;
        for (float s : {-D, D}) {
            S.cyl({X + s, a, z0}, {X + s, b, z0}, .07f, M.steel, 20, false); S.cyl({X + s, a, za}, {X + s, b, zb}, .07f, M.steel, 20, false); S.sphere({X + s, b, zb}, {.07f, .07f, .07f}, M.steel, 20, 10);
            S.cyl({X + s, a, i & 1 ? z0 : za}, {X + s, b, i & 1 ? zb : z0}, .035f, M.steel, 14, false); S.cyl({X + s, a, z0}, {X + s, a, za}, .030f, M.steel, 14, false);
        }
        S.cyl({X - D, a, z0}, {X + D, a, z0}, .03f, M.steel, 12, false); S.cyl({X - D, a, za}, {X + D, a, za}, .03f, M.steel, 12, false);
        S.cyl({X + (i & 1 ? -D : D), a, za}, {X + (i & 1 ? D : -D), b, zb}, .026f, M.steel, 12, false); S.cyl({X + (i & 1 ? -D : D), a, z0}, {X + (i & 1 ? D : -D), b, z0}, .026f, M.steel, 12, false);
    }
    // Legs: four chords that open from one footing into a V under the end of the truss.
    for (float side : {-1.f, 1.f}) {
        const float foot = side < 0 ? -11.55f : 16.2f, g = side < 0 ? DECK : 0, in = side < 0 ? y0 : y1, out = side < 0 ? -12.6f : 17.0f, zt = top - .10f;
        block(S, {X, foot, g + .10f}, F, Y, Z, {.50f, .50f, .10f}, .02f, M.concrete); block(S, {X, foot, g + .215f}, F, Y, Z, {.42f, .42f, .015f}, .003f, M.galv);
        V base[4], head[4]; int j = 0;
        for (float sx : {-1.f, 1.f}) for (int o = 0; o < 2; o++) { base[j] = {X + sx * .26f, foot + (o ? side : -side) * .20f, g + .23f}; head[j++] = {X + sx * D, o ? out : in, zt}; }
        for (int k = 0; k < 4; k++) { S.cyl(base[k], head[k], .075f, M.steel, 22); S.cyl(base[k], base[k] + Z * .02f, .15f, M.galv, 24); for (int b = 0; b < 4; b++) bolt(S, base[k] + rot(V{.115f, 0, 0}, Z, PI * (.25f + .5f * b)) + Z * .02f, Z, .012f, M.bolt); }
        const int bays = 8; const int pairs[4][2] = {{0, 1}, {2, 3}, {0, 2}, {1, 3}};
        for (int i = 0; i < bays; i++) { const float a = .05f + .93f * i / bays, b = .05f + .93f * (i + 1) / bays;
            for (auto& p : pairs) { const int u = i & 1 ? p[0] : p[1], v = i & 1 ? p[1] : p[0]; S.cyl(mix(base[u], head[u], a), mix(base[v], head[v], b), .030f, M.steel, 14, false); if (i) S.cyl(mix(base[u], head[u], a), mix(base[v], head[v], a), .026f, M.steel, 12, false); } }
        for (int k : {0, 2}) S.cyl(head[k], head[k + 1], .06f, M.steel, 18);
        for (int k : {1, 3}) S.cyl(head[k], {head[k].x, in, bot + .12f}, .045f, M.steel, 16);
    }
    // Dark boxes hung under the banner on the pit side; blank in every frame.
    auto hung = [&](float a, float b, float lo, float hi) {
        block(S, {X, (a + b) * .5f, (lo + hi) * .5f}, F, Y, Z, {.09f, (b - a) * .5f, (hi - lo) * .5f}, .012f, M.black);
        for (float s : {-.09f, .09f}) block(S, {X + s * 1.06f, (a + b) * .5f, (lo + hi) * .5f}, F, Y, Z, {.004f, (b - a) * .5f - .05f, (hi - lo) * .5f - .05f}, 0, M.screen);
        for (float y : {a + .2f, b - .2f}) if (hi < bot + .1f) S.cyl({X, y, hi - .02f}, {X, y, bot + .12f}, .022f, M.galv, 14);
        for (float y : {a + .2f, b - .2f}) S.cyl({X - D, y, bot + .12f}, {X + D, y, bot + .12f}, .03f, M.steel, 12);
    };
    hung(-5.0f, -3.2f, 5.3f, 6.4f); hung(-9.4f, -6.4f, 6.22f, 6.68f);
    // Light frame, measured on onboard frames 1118 to 1130: a long top tube, a lower tube and three pale hangers. The
    // green board covers the middle of the lower tube; the five light panels hang under it.
    const float gw = 2.80f, gh = .68f, gz = 5.36f + gh * .5f, zu = 6.04f, zl = 5.38f, yc = .1f, half = 2.57f;
    S.cyl({X - .20f, yc - half - .5f, zu}, {X - .20f, yc + half + 2.6f, zu}, .038f, M.steel, 20); S.cyl({X - .20f, yc - half, zl}, {X - .20f, yc + half, zl}, .038f, M.steel, 20);
    for (float y : {yc - half, yc, yc + half}) { rhs(S, {X - .20f, y, zl - .04f}, {X - .20f, y, bot + .12f}, F, .10f, .10f, M.steel); S.cyl({X - D, y, bot + .12f}, {X + D, y, bot + .12f}, .035f, M.steel, 14); }
    S.cyl({X - .20f, yc + half + 2.4f, zu}, {X - .20f, yc + half + 2.4f, bot + .12f}, .022f, M.galv, 14);
    block(S, {X, yc, gz}, F, Y, Z, {.10f, gw * .5f, gh * .5f}, .01f, M.green);
    for (float s : {-1.f, 1.f}) { Sheet q = facing({X + s * (s < 0 ? .262f : .102f), yc, gz}, F * s); if (s < 0) slab(S, q, gw, gh, .006f, M.green); panel(S, q, -gw * .5f, -gh * .5f, gw * .5f, gh * .5f, 0, M.green); rolex(S, q, 0, 0, .170f, .003f, M.crown); }
    for (int i = -2; i <= 2; i++) { const V c{X, yc + i * .56f, gz - gh * .5f - .05f - .38f}; lightPanel(S, M, c, F, .37f, .76f); for (const P2 e : {P2{-.12f, .31f}, P2{-.10f, .02f}, P2{.10f, .02f}}) { const V b = c + V{.055f, e.x, e.y}; S.cyl(b, b + F * .012f, .015f, M.white, 14); } for (float s : {-.12f, .12f}) S.cyl(c + V{0, s, .37f}, {X, c.y + s, gz - gh * .5f + .01f}, .014f, M.galv, 12); }
    S.tube({{X - .06f, .3f, gz + gh * .5f}, {X - .10f, .34f, bot - .2f}, {X - .3f, .6f, bot + .16f}, {X - .3f, y0 + .1f, bot + .18f}, {X - .3f, -11.35f, 1.2f}, {X - .3f, -11.55f, DECK + .24f}}, .016f, M.rubber, 10);
}

// Five more panels on an arm over the left rail. Their backs, seen in clip frames 306 to 370, carry a plain lower plate, a
// pale rail through all five, a window with two pale strips, and a dark beam under the tube of the arm.
static void secondLights(Scene& S, const Mats& M) {
    const float X = LIGHTS2_X, y = 13.6f, bot = 2.40f, h = 1.05f, w = .34f, x0 = X + .20f, y0 = 10.54f, y1 = 13.11f; const V F{1, 0, 0}, Y{0, 1, 0};
    post(S, M, {X, y, 0}, 3.62f, .075f); S.cyl({X, y0 + .30f, 3.545f}, {X, 15.6f, 3.545f}, .085f, M.steel, 28);
    for (float e = y0 + .9f; e < 15.5f; e += 1.0f) S.cyl({X, e - .03f, 3.545f}, {X, e + .03f, 3.545f}, .094f, M.black, 28);
    block(S, {x0 + .02f, (y0 + y1) * .5f, bot + h - .125f}, F, Y, Z, {.085f, (y1 - y0) * .5f, .125f}, .01f, M.black);
    block(S, {x0 + .078f, (y0 + y1) * .5f, bot + .43f}, F, Y, Z, {.012f, (y1 - y0) * .5f, .016f}, .003f, M.steel);
    for (int i = 0; i < 5; i++) {
        const float yc = y0 + w * .5f + i * .55f; const V c{x0, yc, bot + h * .5f}; lightPanel(S, M, c, F, w, h);
        block(S, {x0 + .062f, yc, bot + .205f}, F, Y, Z, {.012f, w * .5f - .01f, .195f}, .004f, M.black);
        block(S, {x0 + .060f, yc - .085f, bot + .62f}, F, Y, Z, {.006f, .025f, .16f}, .002f, M.back); block(S, {x0 + .060f, yc + .06f, bot + .62f}, F, Y, Z, {.006f, .045f, .16f}, .002f, M.back);
        S.cyl({x0 + .064f, yc + .06f, bot + .70f}, {x0 + .076f, yc + .06f, bot + .70f}, .016f, M.white, 14);
        for (float s : {-.11f, .11f}) S.cyl({X + .02f, yc + s, 3.50f}, {x0, yc + s, bot + h - .06f}, .014f, M.galv, 10);
    }
}
// Red plate with a white F, printed towards Turn 1.
static void fPlate(Scene& S, const Mats& M, V c, float w, float h) {
    const Sheet q = facing(c, {1, 0, 0}); const float a = w / .24f, b = h / .34f; slab(S, q, w, h, .003f, M.pirelli); panel(S, q, -w * .5f, -h * .5f, w * .5f, h * .5f, 0, M.pirelli);
    panel(S, q, -.055f * a, -.11f * b, -.015f * a, .11f * b, .002f, M.white); panel(S, q, -.015f * a, .07f * b, .06f * a, .11f * b, .002f, M.white); panel(S, q, -.015f * a, -.015f * b, .04f * a, .025f * b, .002f, M.white);
}
// Marshal post in the gap of the left rail at the finish line, clip frames 306 to 370 from Turn 1 and 40 to 84 from the pit side: x to 2 m,
// y to 0.3 m. What each box does is an interpretation: light panel, notice board, steps. The arm over the rail at x 158 is in bh_barrier.cpp.
static void marshalPosts(Scene& S, const Mats& M) {
    const V F{1, 0, 0}, Y{0, 1, 0}; auto box = [&](float x, float y0, float y1, float z0, float z1, float t, int m, float bevel = .006f) { block(S, {x, (y0 + y1) * .5f, (z0 + z1) * .5f}, F, Y, Z, {t, (y1 - y0) * .5f, (z1 - z0) * .5f}, bevel, m); };
    const int slate = S.mat({.20f, .24f, .29f}, .55f, 0, PAINT, .05f), ash = S.mat({.30f, .33f, .36f}, .6f, 0, PAINT, .05f);
    {
        const float x = -3.7f, k = 13.8f;   // k is the near edge of the light panel
        lightPanel(S, M, {x, k + .375f, 3.015f}, F, .75f, 1.07f);
        box(x + .062f, k + .03f, k + .26f, 2.50f, 3.53f, .008f, slate); box(x + .062f, k + .52f, k + .72f, 2.50f, 3.53f, .008f, M.back);
        box(x + .11f, k + .70f, k + .80f, 2.30f, 3.23f, .02f, M.white); box(x + .135f, k + .73f, k + .77f, 2.32f, 2.38f, .006f, M.ledWhite, 0);
        box(x + .05f, k - .20f, k + .43f, 1.13f, 2.09f, .03f, ash); box(x, k - .20f, k + .74f, .83f, 1.13f, .20f, M.black);
        for (float y : {k - .14f, k + .13f, k + .39f, k + .63f}) box(x + .10f, y - .012f, y + .012f, 0, .83f, .03f, M.plastic, .003f);
        for (float z = .10f; z < .80f; z += .165f) box(x + .12f, k - .16f, k + .65f, z - .018f, z + .018f, .05f, M.galv, .004f);
        for (float y : {k - .10f, k + .67f}) { rhs(S, {x - .09f, y, 0}, {x - .09f, y, 3.55f}, F, .06f, .06f, M.galv); box(x - .09f, y - .11f, y + .11f, 0, .016f, .11f, M.galv, .002f); }
        fPlate(S, M, {-1, barrierFace(-1, 1).mesh - .02f, 2.305f}, .28f, .55f);
    }
    {   // second post, before the finish line; its distance is the least certain
        // The clip places it about 1 m nearer than this, but there it would pass through the fence.
        const float x = -160, d = std::max(0.f, barrierFace(x, 1).mesh + .10f - 13.37f); box(x, d + 13.98f, d + 14.78f, 1.81f, 2.87f, .12f, M.black); for (int i = 0; i < 3; i++) box(x + .13f, d + 14.02f + i * .25f, d + 14.24f + i * .25f, 1.86f, 2.82f, .015f, M.plastic);
        box(x + .02f, d + 14.28f, d + 15.14f, .68f, 1.70f, .03f, ash); const Sheet q = facing({x + .05f, d + 14.195f, 3.54f}, F); slab(S, q, 1.65f, .58f, .02f, M.back); panel(S, q, -.825f, -.29f, .825f, .29f, 0, S.mat({.55f, .66f, .78f}, .5f, 0, PAINT, .05f)); rim(S, q, 1.65f, .58f, .02f, M.alu);
        for (float y : {d + 13.40f, d + 14.96f}) { rhs(S, {x - .02f, y, 0}, {x - .02f, y, 3.80f}, F, .06f, .06f, M.galv); box(x - .02f, y - .11f, y + .11f, 0, .016f, .11f, M.galv, .002f); }
        for (float z : {2.0f, 2.7f}) rhs(S, {x - .06f, d + 13.40f, z}, {x - .06f, d + 14.96f, z}, Z, .05f, .05f, M.galv);
    }
}

// ---- Rolex clock tower over the pit lane -------------------------------------------------------------------
static void clockFace(Scene& S, const Mats& M, const Sheet& q, float x, float y, float r) {
    const V c = q.p(x, y, 0); S.cyl(c, c + q.n * .035f, r * 1.07f, M.alu, 72); S.cyl(c + q.n * .035f, c + q.n * .037f, r, M.dial, 72);
    auto bar = [&](float a, float r0, float r1, float w, float lift) { const V d = q.r * std::sin(a) + q.u * std::cos(a), s = cross(d, q.n); block(S, c + d * ((r0 + r1) * .5f) + q.n * lift, d, s, q.n, {(r1 - r0) * .5f, w * .5f, .003f}, 0, M.dark); };
    for (int i = 0; i < 60; i++) bar(TAU * i / 60, i % 5 ? r * .92f : r * .80f, r * .97f, i % 5 ? .006f : .026f, .040f);
    // Hands at thirteen minutes past six, local time early in the race.
    bar(TAU * (6 + 13 / 60.f) / 12, -r * .12f, r * .52f, .042f, .046f); bar(TAU * 13 / 60, -r * .14f, r * .78f, .028f, .053f); S.cyl(c + q.n * .037f, c + q.n * .060f, .035f, M.dark, 24);
}
static void clockTower(Scene& S, const Mats& M) {
    // Solved from live frames 446, 470 and 488 together with onboard frames 1152 to 1172. The face sits off the middle, away from the leg.
    const float X = TOWER_X, y0 = -17.5f, y1 = -11.02f, w = y1 - y0, h = 1.99f, bot = 3.455f, mid = (y0 + y1) * .5f, leg = y1 - .36f; const V F{1, 0, 0}, Y{0, 1, 0};
    block(S, {X, leg, (bot + h + DECK) * .5f}, F, Y, Z, {.34f, .36f, (bot + h - DECK) * .5f}, .012f, M.tower); block(S, {X, leg, DECK + .012f}, F, Y, Z, {.46f, .46f, .012f}, .003f, M.galv);
    for (float a : {-.41f, .41f}) for (float b : {-.38f, 0.f, .38f}) bolt(S, {X + a, leg + b, DECK + .024f}, Z, .014f, M.bolt);
    block(S, {X, mid, bot + h * .5f}, F, Y, Z, {.36f, w * .5f, h * .5f}, .02f, M.tower);
    for (float s : {-1.f, 1.f}) {
        Sheet q = facing({X + s * .362f, mid, bot + h * .5f}, F * s); const float cx = -.16f * s;
        for (float x : {-1.73f, 1.73f}) rolex(S, q, cx + x, .31f, .27f, .003f, M.ledRolex);
        clockFace(S, M, q, cx, .32f, .475f);
        // Timing strip.
        const float sy = -.70f; panel(S, q, cx - 2.72f, sy - .15f, cx + 2.72f, sy + .15f, .002f, M.screen);
        // Number plate, team colour, driver code as at 9.0 to 9.9 s. The gap times that follow are dashes.
        struct Cell { float x0, x1; const char* code; int chip; };
        for (const Cell& c : {Cell{-2.62f, -2.40f, "ALO", M.ledOrange}, Cell{-.58f, -.26f, "HAR", M.ledBlue}, Cell{1.94f, 2.26f, nullptr, M.ledYellow}}) {
            const float a0 = cx + c.x0, a1 = cx + c.x1; panel(S, q, a0, sy - .115f, a1, sy + .115f, .004f, M.ledWhite); panel(S, q, a1 + .02f, sy - .115f, a1 + .08f, sy + .115f, .004f, c.chip); if (!c.code) continue;
            const float k = .165f; mark(S, q, "TYPE", c.code, a1 + .13f, sy - k * .5f, k, .004f, M.ledWhite);
            for (int d = 0; d < 4; d++) panel(S, q, a1 + .84f + d * .19f, sy - .020f, a1 + .96f + d * .19f, sy + .020f, .004f, M.ledWhite);
        }
    }
    for (int i = 1; i < 4; i++) for (float s : {-1.f, 1.f}) block(S, {X + s * .3605f, y0 + w * i / 4, bot + h * .5f}, F, Y, Z, {.0008f, .0025f, h * .5f - .02f}, 0, M.dark);   // cladding joints
}
// Signals and the low green board where the pit wall ends, a separate group nearer Turn 1.
static void pitExit(Scene& S, const Mats& M) {
    const float X = EXIT_X; const V F{1, 0, 0}, Y{0, 1, 0};
    const Sheet b = facing({X + 1.1f, -10.86f, .535f}, F); slab(S, b, 1.83f, 1.05f, .03f, M.green); panel(S, b, -.915f, -.525f, .915f, .525f, 0, M.green); rolex(S, b, 0, 0, .275f, .003f, M.signGold);
    for (float y : {-11.55f, -10.17f}) { rhs(S, {X + 1.0f, y, .02f}, {X + 1.0f, y, .98f}, F, .04f, .04f, M.galv); rhs(S, {X + 1.0f, y, .80f}, {X + .64f, y, .03f}, Y, .035f, .035f, M.galv); }
    post(S, M, {X, -11.61f, DECK}, 2.80f, .05f); rhs(S, {X, -12.61f, 2.88f}, {X, -11.01f, 2.88f}, Z, .06f, .06f, M.galv);
    int i = 0; for (float y : {-12.41f, -11.95f, -11.19f}) { const float z = i == 2 ? 2.11f : 2.31f; signalHead(S, M, {X, y, z}, .335f, .90f, i++ == 2 ? 1 : -1); S.cyl({X, y, z + .44f}, {X, y, 2.88f}, .02f, M.galv, 14); }
}

// ---- Boards on their own posts -----------------------------------------------------------------------------
static void smallBoard(Scene& S, const Mats& M, V o, V n, float w, float h, float bottom, const std::function<void(const Sheet&)>& art, const std::function<void(const Sheet&)>& reverse = {}) {
    n = unit(n); const V c = o + Z * (bottom + h * .5f);
    for (float s : {-1.f, 1.f}) { Sheet q = facing(c + n * (s * .014f), n * s); const bool other = s < 0 && reverse; panel(S, q, -w * .5f, -h * .5f, w * .5f, h * .5f, 0, other ? M.black : M.white); (other ? reverse : art)(q); }
    const Sheet q = facing(c, n); block(S, c, q.r, Z, n, {w * .5f, h * .5f, .012f}, .001f, M.back); rim(S, {c + n * .012f, q.r, Z, n, nullptr}, w, h, .022f, M.alu);
    for (float s : {-.36f, .36f}) { const V p = o + q.r * (s * w) - n * .05f; S.cyl(p - Z * .1f, p + Z * (bottom + h * .9f), .022f, M.galv, 16); }
}
constexpr float SCREEN_W = 8.5f, SCREEN_H = 2.85f; const V SCREEN{PIT_LED_X, -23.4f, 4.27f};   // front face, looks along +X
static void pitScreen(Scene& S, const Mats& M) {   // housing; display() draws the picture
    const float w = SCREEN_W, h = SCREEN_H, zc = SCREEN.z, yc = SCREEN.y, X = SCREEN.x; const V F{1, 0, 0}, Y{0, 1, 0};
    block(S, {X - .16f, yc, zc}, F, Y, Z, {.15f, w * .5f + .06f, h * .5f + .06f}, .01f, M.black);
    for (float y : {-21.6f, -25.5f}) { rhs(S, {X - .42f, y, 0}, {X - .42f, y, zc + h * .5f}, F, .18f, .18f, M.galv); block(S, {X - .42f, y, .015f}, F, Y, Z, {.22f, .22f, .015f}, .003f, M.galv); rhs(S, {X - .5f, y, 2.6f}, {X - 1.9f, y, .02f}, Y, .09f, .09f, M.galv); }
    for (float z : {zc - 1.f, zc, zc + 1.f}) rhs(S, {X - .34f, yc - w * .5f + .1f, z}, {X - .34f, yc + w * .5f - .1f, z}, Z, .08f, .06f, M.galv);
}
// White bridge far behind the grid. Its panels look plain in the clip.
static void farBridge(Scene& S, const Mats& M) {
    const float X = FAR_BRIDGE_X, y0 = -15.1f, y1 = 24.5f, bot = 5.35f, top = 8.35f, mid = (y0 + y1) * .5f; const V F{1, 0, 0}, Y{0, 1, 0}; const int n = 16;
    for (float s : {-1.f, 1.f}) { const Sheet q = facing({X + s * 1.3f, mid, (bot + top) * .5f}, F * s); const float w = y1 - y0; slab(S, q, w, top - bot, .02f, M.bridge); panel(S, q, -w * .5f, bot - (bot + top) * .5f, w * .5f, (top - bot) * .5f, 0, M.bridge);
        for (int i = 1; i < n; i++) panel(S, q, -w * .5f + w * i / n - .012f, -(top - bot) * .5f, -w * .5f + w * i / n + .012f, (top - bot) * .5f, .002f, M.back);
        rim(S, q, w, top - bot, .06f, M.steel); }
    block(S, {X, mid, bot + .14f}, F, Y, Z, {1.24f, (y1 - y0) * .5f, .12f}, .01f, M.steel);
    for (float y : {y0 + .5f, y1 - .5f}) for (float s : {-1.f, 1.f}) { rhs(S, {X + s * .95f, y, 0}, {X + s * .95f, y, s > 0 && y > 0 ? top + 1.3f : top - .1f}, F, .34f, .34f, M.steel); block(S, {X + s * .95f, y, .02f}, F, Y, Z, {.32f, .32f, .02f}, .004f, M.galv); }
    for (float y : {y0 + .5f, y1 - .5f}) for (float z : {1.2f, 3.2f}) rhs(S, {X - .95f, y, z}, {X + .95f, y, z}, Z, .14f, .14f, M.steel);
}

// ---- Printed facings on the barriers -----------------------------------------------------------------------
// The rail as bh_barrier.cpp bends it: a curve through the points of the line, straight between posts `unitLen` apart.
static std::vector<V> railPath(const std::vector<V>& k, float unitLen) {
    const int n = int(k.size()); if (n < 3) return k; std::vector<V> d;
    for (int i = 0; i + 1 < n; i++) {
        const V a = i ? k[i - 1] : k[0] * 2 - k[1], b = k[i], c = k[i + 1], e = i + 2 < n ? k[i + 2] : k[n - 1] * 2 - k[n - 2]; const int m = std::max(1, int(len(c - b)));
        for (int j = 0; j < m; j++) { const float t = float(j) / m; d.push_back((b * 2 + (c - a) * t + (a * 2 - b * 5 + c * 4 - e) * (t * t) + (b * 3 - a - c * 3 + e) * (t * t * t)) * .5f); }
    }
    d.push_back(k.back()); std::vector<float> at{0}; for (size_t i = 1; i < d.size(); i++) at.push_back(at.back() + len(d[i] - d[i - 1]));
    const int u = std::max(1, int(std::lround(at.back() / unitLen))); std::vector<V> r; size_t j = 1;
    for (int i = 0; i <= u; i++) { const float x = at.back() * i / u; while (j + 1 < d.size() && at[j] < x) j++; r.push_back(mix(d[j - 1], d[j], (x - at[j - 1]) / std::max(1e-6f, at[j] - at[j - 1]))); }
    return r;
}
// Runs along a barrier line from arc length a to b. Every sheet is `pitch` long, stands 25 mm off the rail and bends with it.
static void facings(Scene& S, const Mats& M, std::vector<V> line, float a, float b, float lo, float h, float pitch, int ground, const std::function<void(const Sheet&)>& art) {
    if (line.size() < 2) return;
    for (V& p : line) p.z = 0;   // sign() lifts the finished sheets
    std::vector<float> at{0}; for (size_t i = 1; i < line.size(); i++) at.push_back(at.back() + len(line[i] - line[i - 1]));
    b = std::min(b, at.back()); const int n = std::max(1, int((b - a) / pitch + .02f)); pitch = (b - a) / n;
    auto where = [&](float s) { size_t i = 1; while (i + 1 < line.size() && at[i] < s) i++; return mix(line[i - 1], line[i], std::clamp((s - at[i - 1]) / std::max(1e-4f, at[i] - at[i - 1]), 0.f, 1.f)); };
    for (int i = 0; i < n; i++) {
        const V p = where(a + pitch * i), q = where(a + pitch * (i + 1)), c = (p + q) * .5f; V d = q - p; const float w = len(d); d = unit({d.x, d.y, 0});
        V k = cross(Z, d); const Road r = road([&] { float best = 1e9f, s0 = 0; for (float s = -400; s < 1300; s += 4) { const float e = len(road(s).p - c); if (e < best) { best = e; s0 = s; } } return s0; }());
        if (dot(k, r.p - c) < 0) k = -k;                              // print faces the road
        Sheet f = facing(c + k * .028f + Z * (lo + h * .5f), k); std::vector<P2> bend; float most = 0;   // distance along the sheet, relief of the rail from its chord
        for (int j = 0; j <= 56; j++) { const V e = where(a + pitch * (i + j / 56.f)) - c; bend.push_back({dot(e, f.r), dot(e, k)}); most = std::max(most, std::fabs(bend.back().y)); }
        if (bend.front().x > bend.back().x) std::reverse(bend.begin(), bend.end());
        if (most > .004f) {
            f.wave = [bend](float x, float) { size_t j = 1; while (j + 1 < bend.size() && bend[j].x < x) j++; return bend[j - 1].y + (bend[j].y - bend[j - 1].y) * (x - bend[j - 1].x) / std::max(1e-5f, bend[j].x - bend[j - 1].x); };
            panel(S, f, -w * .5f + .006f, -h * .5f, w * .5f - .006f, h * .5f, -.004f, M.back);
        } else slab(S, f, w - .012f, h, .004f, M.back);
        panel(S, f, -w * .5f + .006f, -h * .5f, w * .5f - .006f, h * .5f, 0, ground); art(f);
        for (float x : {-.45f, 0.f, .45f}) for (float z : {-.42f, .42f}) bolt(S, f.p(x * w, z * h, .001f), f.n, .006f, M.bolt);
    }
}

// ---- Pirelli gantry between Turns 3 and 4, P ZERO board and the Turn 1 screen ---------------------------------
static void pirelliGantry(Scene& S, const Mats& M) {
    const Road r = road(T3_GANTRY_S); const V F = unit({r.forward.x, r.forward.y, 0}), L = cross(Z, F); const float in = 25.0f, out = 29.0f, bw = 39.2f, bh = 2.235f, bot = 4.95f, mid = 1.64f; const V o{r.p.x, r.p.y, r.p.z};
    // Size, height, slope and the two readable words are fitted to clip frames 960 to 1060; the word at each end is partly or wholly out of frame there.
    const int lemon = S.mat(rgb(0xf9e400), .5f, 0, PAINT, .05f), maroon = S.mat(rgb(0xa8141c), .5f, 0, PAINT, .05f);
    for (float s : {-1.f, 1.f}) {
        Sheet q = facing(o + L * mid + F * (s * .46f) + Z * (bot + bh * .5f), F * s); const float roll = dot(q.r, L) > 0 ? .0033f : -.0033f; { const V a = q.r, b = q.u; q.r = unit(a + b * roll); q.u = unit(b - a * roll); } slab(S, q, bw, bh, .004f, M.back); panel(S, q, -bw * .5f, -bh * .5f, bw * .5f, bh * .5f, 0, lemon); rim(S, q, bw, bh, .035f, M.alu);
        for (int i = 0; i < 4; i++) centred(S, q, "PIRELLI", "WORD", (i - 1.5f) * 9.8f, 0, 5.85f / 4.671f, .003f, maroon);
    }
    truss(S, M, o - L * out + Z * (bot + 1.1f), o + L * in + Z * (bot + 1.1f), F, Z, .70f, 1.5f, .04f, .02f);
    for (float y : {-out, in}) { V p = o + L * y; p.z = ground(p.x, p.y); block(S, p + Z * .15f, F, L, Z, {.75f, .75f, .15f}, .02f, M.concrete); truss(S, M, p + Z * .30f, p + Z * (o.z - p.z + bot + 1.9f), F, L, .70f, .70f, .04f, .02f); }
}
static void pZero(Scene& S, const Mats& M) {
    const int lemon = S.mat(rgb(0xdccd18), .5f, 0, PAINT, .05f);
    const V p{712.45f, -152.75f, ground(712.45f, -152.75f)}, n = unit(V{-.138f, .99f, 0}); const float w = 4.8f, h = .95f; const Sheet q = facing(p + Z * (.12f + h * .5f), n);
    for (float s : {1.f, -1.f}) { const Sheet f = facing(q.o + q.n * (s * .05f), q.n * s); slab(S, f, w, h, .020f, M.black); panel(S, f, -w * .5f, -h * .5f, w * .5f, h * .5f, 0, M.black); centred(S, f, "PZERO", "WORD", 0, 0, .365f, .003f, lemon); }
    for (float x : {-2.f, 0.f, 2.f}) block(S, p + q.r * x + Z * .06f, q.r, q.n, Z, {.05f, .30f, .06f}, .008f, M.steel);
}
// Turn 1 screen, standing on the rail. Its picture repeats every 154 frames, so it lives in display(); this is the housing.
constexpr float ED_W = 22.25f, ED_H = 1.58f, ED_MID = 25.22f, ED_FOOT = .985f;   // ED_MID: centre, from the start of the rail
static Sheet editionFace() {
    const auto& line = barrierLine("T1_SIDE"); const V a = line.empty() ? V{713.7f, 17.9f, 0} : line.front(), b = line.empty() ? V{818.6f, 13.6f, 0} : line.back(), d = unit(V{b.x - a.x, b.y - a.y, 0}); V n = cross(Z, d); if (n.y > 0) n = -n;
    return facing(V{a.x, a.y, 0} + d * ED_MID - n * .02f + Z * (ED_FOOT + ED_H * .5f), n);
}
static void colorEdition(Scene& S, const Mats& M) {
    const Sheet q = editionFace(); const int face = S.mat({.008f, .008f, .009f}, .5f, 1, PLAIN);
    slab(S, q, ED_W, ED_H, .05f, M.black); panel(S, q, -ED_W * .5f, -ED_H * .5f, ED_W * .5f, ED_H * .5f, 0, face);
    for (float x = -ED_W * .5f + .6f; x < ED_W * .5f; x += 2.1f) { const V p = q.o + q.r * x - q.n * .13f; rhs(S, {p.x, p.y, ED_FOOT - .35f}, {p.x, p.y, ED_FOOT + ED_H - .1f}, q.r, .045f, .045f, M.galv); }
}
// Loop position of that screen, timed on clip frames 846 and 1000, where the picture cuts to the title alone. Frames 21 to 44 are still
// and 60 is the finished picture. Before Turn 1 is in view it stays finished.
static int editionStep(double t) {
    if (t < 2.8) return 60;
    double u = std::fmod(t - 16.76, 3.08); if (u < 0) u += 3.08; int f = int(u * 50 + .5) % 154;
    if (t > 10.59 && t < 13.67) { f = int(std::floor((t - 10.70) * 50 + .5)); if (f < 0) return 60; }   // this pass starts 5 frames late (clip frames 744 to 753)
    return f < 4 ? 0 : f <= 21 ? f : f < 45 ? 21 : std::min(f, 60);
}
static void edition(Scene& S, int f) {
    const Sheet q = editionFace(); const float light = LED * .75f, cy = .08f, rx = .675f, ry = .72f;
    auto glow = [&](V c, float e = 1) { return S.mat({.008f, .008f, .009f}, .5f, 1, PLAIN, 0, c * (e * light)); };
    { Sheet t = q; t.r = t.r * .85f; centred(S, t, "TYPE", "COLOREDITION", (30.555f - ED_MID) / .85f, 0, .60f, .003f, glow({.36f, .68f, 1.12f})); }
    if (f < 4) return;
    auto done = [&](float a, float b) { return std::clamp((f + 1 - a) / (b - a), 0.f, 1.f); };
    for (int i = 0; i < 3; i++) {
        const float cx = (i == 0 ? 16.98f : i == 1 ? 20.f : 23.03f) - ED_MID, start = i ? 10.f : 4.f, span = i ? 5.f : 3.f; if (f < start) continue;
        auto at = [&](float deg, float r) { const float g = deg * PI / 180; return P2{cx + rx * r * std::cos(g), cy + ry * r * std::sin(g)}; };
        auto arc = [&](float a0, float a1, float r0, float r1, float lift, int m) {
            const int n = std::max(1, int(std::ceil(std::fabs(a1 - a0) / 4))); for (int j = 0; j < n; j++) { const float a = a0 + (a1 - a0) * j / n, b = a0 + (a1 - a0) * (j + 1) / n;
                const P2 A = at(a, r0), B = at(a, r1), C = at(b, r1), D = at(b, r0); if (r0 > 0) drape(S, q, A, B, C, lift, m); drape(S, q, A, C, D, lift, m); if (r0 <= 0) drape(S, q, A, B, C, lift, m); }
        };
        auto bar = [&](P2 a, P2 b, float w, float lift, int m) { const float l = std::max(1e-4f, std::hypot(b.x - a.x, b.y - a.y)), x = -(b.y - a.y) / l * w * .5f, y = (b.x - a.x) / l * w * .5f; const P2 A{a.x - x, a.y - y}, B{b.x - x, b.y - y}, C{b.x + x, b.y + y}, D{a.x + x, a.y + y}; drape(S, q, A, B, C, lift, m); drape(S, q, A, C, D, lift, m); };
        // Powder burst behind the tyre: opens sideways, cut off by the top and bottom of the screen.
        const int since = f - (i ? 53 : 49); static const float open[7] = {.50f, .68f, .80f, .89f, .95f, .985f, 1};
        if (since >= 0) {
            static const V blue[4] = {{.064f, .100f, .180f}, {.060f, .160f, .385f}, {.110f, .275f, .610f}, {.240f, .500f, .920f}}, red[4] = {{.150f, .010f, .035f}, {.300f, .008f, .040f}, {.420f, .016f, .065f}, {.560f, .100f, .190f}};
            const float k = open[std::min(since, 6)];
            for (int c = 0; c < 4; c++) if (const auto* b = bhmarks::burst(i == 0 ? "BLUE" : i == 1 ? "RED1" : "RED2", c)) {
                const int m = glow(i ? red[c] : blue[c], .7f + .3f * k);
                for (const auto& shape : marks::parse(b->path, .002f).shapes) for (const auto& t : marks::clip(shape)) drape(S, q, {cx + t[0].x * k, cy + t[0].y}, {cx + t[1].x * k, cy + t[1].y}, {cx + t[2].x * k, cy + t[2].y}, .002f + .0008f * c, m);
            }
        }
        arc(0, 360, 0, 1, .0058f, glow({.012f, .018f, .036f}));
        // Two sidewall arcs, drawn clockwise from the top right, then a highlight that runs round them once.
        const float p = done(start, start + span) * 2; const V tone = i ? V{.28f, .22f, .32f} : V{.80f, .88f, 1}; const int base = glow(tone, since >= 0 ? (i ? .60f : .32f) : i || f > 20 ? .95f : .55f), hot = glow(tone, i ? 1.3f : 1.1f);
        for (int side = 0; side < 2; side++) for (int j = 0; j < 22; j++) {
            if (j + 1 > 22 * (p - side) + .01f) break;
            const float a = (side ? 237.f : 53.f) - 5 * j, head = 90 - (f - 7) * 360 / 13.f, gap = std::fabs(std::remainder(a - 2.5f - head, 360.f)); arc(a - 5, a, .945f, i ? .985f : 1.f, .0070f, f >= 7 && f <= 20 && gap < 32 ? hot : base);
        }
        if (p < 2) continue;
        // Tread at the top, maker's name at the bottom, spokes that catch the light, hub.
        arc(46, 134, .89f, .995f, .0064f, glow({.10f, .13f, .25f})); arc(62, 118, .935f, .985f, .0070f, glow({.23f, .29f, .46f}));
        { const int m = glow({.24f, .30f, .42f}); for (const auto& t : bhmarks::triangles("PIRELLI", "WORD", .02f)) { P2 a[3]; for (int k = 0; k < 3; k++) a[k] = at(-90 + (t[k].x / 4.671f - .5f) * 56, .92f - .085f * t[k].y); drape(S, q, a[0], a[1], a[2], .0070f, m); } }
        const float lit = std::clamp((f - (i ? 51.f : 44.f)) / 3, 0.f, 1.f);
        if (lit > 0) { const V c = i ? V{.080f, .008f, .015f} : V{.070f, .090f, .170f}; const int in = glow(c, .65f * lit), out = glow(c, lit); for (int j = 0; j < 14; j++) { const float a = 90 + (j + .5f) * 360 / 14.f; arc(a - 8.5f, a + 8.5f, .30f, .48f, .0070f, in); arc(a - 10, a + 10, .48f, .70f, .0070f, out); } }
        if (i || lit < 1) { const int m = glow({.10f, .13f, .15f}), faint = glow({.05f, .07f, .085f}); for (float a : {81.f, 99.f, 121.f, 143.f, 166.f, 59.f, 36.f, 14.f}) bar(at(a, .47f), at(a, .68f), .026f, .0076f, a < 60 ? faint : m); }
        arc(0, 360, 0, .23f, .0076f, glow({.030f, .045f, .065f})); arc(20, 160, .17f, .22f, .0082f, glow({.08f, .11f, .13f}));
        { const int m = glow({.24f, .31f, .37f}); const P2 o{cx, cy - .14f}; for (float s : {-1.f, 1.f}) bar(o, {o.x + s * .055f, o.y - .14f}, .032f, .0082f, m); }
    }
}

// ---- Paint on the ground -----------------------------------------------------------------------------------
static float smoothNoise(float x, float y, int salt) {   // value noise, 0 to 1
    const int i = int(std::floor(x)), j = int(std::floor(y)); float u = x - i, v = y - j; u = u * u * (3 - 2 * u); v = v * v * (3 - 2 * v);
    auto g = [&](int a, int b) { return hash(a * 157 + b * 1013 + 40000, salt); };
    return (g(i, j) * (1 - u) + g(i + 1, j) * u) * (1 - v) + (g(i, j + 1) * (1 - u) + g(i + 1, j + 1) * u) * v;
}
// Wear on the ground logo: streaks along the direction of travel, broken up by broader patches.
static float wearAt(float x, float y) { return .45f * smoothNoise(x / .16f, y / 1.3f, 71) + .30f * smoothNoise(x / .9f, y / 1.6f, 72) + .25f * smoothNoise(x / .11f, y / .17f, 73); }
static int wearTone(float w, float lo, float hi) { return std::clamp(int((w - lo) / (hi - lo) * TONES), 0, TONES - 1); }
template <class Pick> static void wornTri(Scene& S, const Sheet& q, P2 a, P2 b, P2 c, float lift, const Pick& pick, int depth = 0) {   // pick(x, y) gives the ink
    auto d2 = [](P2 p, P2 r) { return (p.x - r.x) * (p.x - r.x) + (p.y - r.y) * (p.y - r.y); };
    const float A = d2(a, b), B = d2(b, c), C = d2(c, a), m = std::max({A, B, C});
    if (m < .11f * .11f || depth > 16) { drape(S, q, a, b, c, lift, pick((a.x + b.x + c.x) / 3, (a.y + b.y + c.y) / 3)); return; }
    if (m == B) { const P2 t = a; a = b; b = c; c = t; } else if (m == C) { const P2 t = c; c = b; b = a; a = t; }   // longest side first
    const P2 h{(a.x + b.x) * .5f, (a.y + b.y) * .5f}; wornTri(S, q, a, h, c, lift, pick, depth + 1); wornTri(S, q, h, b, c, lift, pick, depth + 1);
}
static void groundPanel(Scene& S, const Mats& M) {
    // Corners back-projected from clip frames 700 to 714: (675.0, -28.4) (675.7, -8.15) (702.4, -8.4) (703.6, -27.9), spread under 0.4 m.
    const V o{689.15f, -18.3f, 0}, r = unit(V{-.25f, 19.87f, 0}), u = -unit(V{27.6f, .125f, 0}); const float W = 19.75f, H = 27.6f;   // reader's right +Y, top of the logo -X
    const Sheet q{o, r, u, Z, nullptr}; const int nx = 80, ny = 110;
    for (int i = 0; i < nx; i++) for (int j = 0; j < ny; j++) {
        const float x0 = W * (float(i) / nx - .5f), x1 = W * (float(i + 1) / nx - .5f), y0 = H * (float(j) / ny - .5f), y1 = H * (float(j + 1) / ny - .5f), x = (x0 + x1) * .5f, y = (y0 + y1) * .5f;
        const int m = M.sheetWear[wearTone(.65f * smoothNoise(x / 3.1f, y / 5.f, 74) + .35f * smoothNoise(x / .6f, y / 2.4f, 75), .2f, .9f)];
        // The far corner runs under the edge line of the road between Turns 1 and 2; cut each cell there.
        const P2 cell[4] = {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}}; std::vector<P2> cut; auto out = [&](P2 a) { const V p = q.p(a.x, a.y, 0); return (p.x - 702.76f) * .728f - (p.y + 27.50f) * .686f + .12f; };
        for (int k = 0; k < 4; k++) { const P2 a = cell[k], b = cell[(k + 1) % 4]; const float da = out(a), db = out(b); if (da <= 0) cut.push_back(a); if (da * db < 0) { const float t = da / (da - db); cut.push_back({a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t}); } }
        for (size_t k = 2; k < cut.size(); k++) drape(S, q, cut[0], cut[k - 1], cut[k], .006f, m);
    }
    using Tris = std::vector<std::array<P2, 3>>;
    auto place = [&](const char* part, const char* frame, float u0, float u1, float v0, float v1) {   // box of `frame`, as fractions of the panel, v down
        Tris out; const auto* b = bhmarks::find("GULFAIR", frame); if (!b) return out;
        const float kx = (u1 - u0) * W / (b->x1 - b->x0), ky = (v1 - v0) * H / (b->y1 - b->y0), x = (u0 - .5f) * W - b->x0 * kx, y = (.5f - v1) * H - b->y0 * ky;
        out = bhmarks::triangles("GULFAIR", part, .0006f / kx); for (auto& t : out) for (P2& p : t) p = {x + p.x * kx, y + p.y * ky};
        return out;
    };
    auto put = [&](const char* part, float u0, float u1, float v0, float v1, const int* ink) {
        for (const auto& t : place(part, part, u0, u1, v0, v1)) wornTri(S, q, t[0], t[1], t[2], .010f, [&](float x, float y) { return ink[wearTone(wearAt(x, y), .30f, .78f)]; });
    };
    put("ARABIC", .215f, .751f, .716f, .804f, M.goldWear); put("WORD", .085f, .883f, .829f, .913f, M.navyWear);
    // Falcon. The artwork shades the upper half of each feather with fine lines. The painted one is solid there, in a paler
    // gold, and leaves narrower gaps between the wing feathers. `pale` is the smoothed share of shading around a point.
    const Tris bird = place("FALCON", "FALCON", .148f, .909f, .071f, .650f), lines = place("FALCON_HATCH", "FALCON", .148f, .909f, .071f, .650f);
    constexpr float CELL = .16f; const int gx = int(W / CELL) + 2, gy = int(H / CELL) + 2; std::vector<float> ink(gx * gy, 0.f), shade(gx * gy, 0.f);
    std::function<void(std::vector<float>&, P2, P2, P2, int)> splat = [&](std::vector<float>& g, P2 a, P2 b, P2 c, int depth) {
        const float la = std::hypot(b.x - c.x, b.y - c.y), lb = std::hypot(c.x - a.x, c.y - a.y), lc = std::hypot(a.x - b.x, a.y - b.y);
        if (std::max({la, lb, lc}) < CELL * .6f || depth > 18) { const int i = std::clamp(int(((a.x + b.x + c.x) / 3 + W * .5f) / CELL), 0, gx - 1), j = std::clamp(int(((a.y + b.y + c.y) / 3 + H * .5f) / CELL), 0, gy - 1); g[j * gx + i] += std::fabs((b.x - a.x) * (c.y - a.y) - (c.x - a.x) * (b.y - a.y)) * .5f; return; }
        if (la >= lb && la >= lc) { const P2 m{(b.x + c.x) * .5f, (b.y + c.y) * .5f}; splat(g, a, b, m, depth + 1); splat(g, a, m, c, depth + 1); }
        else if (lb >= lc) { const P2 m{(a.x + c.x) * .5f, (a.y + c.y) * .5f}; splat(g, a, b, m, depth + 1); splat(g, m, b, c, depth + 1); }
        else { const P2 m{(a.x + b.x) * .5f, (a.y + b.y) * .5f}; splat(g, a, m, c, depth + 1); splat(g, m, b, c, depth + 1); }
    };
    for (const auto& t : bird) splat(ink, t[0], t[1], t[2], 0);
    for (const auto& t : lines) splat(shade, t[0], t[1], t[2], 0);
    auto blur = [&](std::vector<float>& g) { for (int pass = 0; pass < 2; pass++) { std::vector<float> o(g.size(), 0.f); for (int j = 1; j < gy - 1; j++) for (int i = 1; i < gx - 1; i++) { float v = 0; for (int b = -1; b <= 1; b++) for (int a = -1; a <= 1; a++) v += g[(j + b) * gx + i + a]; o[j * gx + i] = v / 9; } g = o; } };
    blur(ink); blur(shade); std::vector<float> share(gx * gy, 0.f); float most = 1e-6f;
    for (size_t i = 0; i < share.size(); i++) if (ink[i] + shade[i] > 1e-5f) share[i] = shade[i] / (ink[i] + shade[i]);
    { std::vector<float> o; for (float v : share) if (v > .02f) o.push_back(v); if (!o.empty()) { std::nth_element(o.begin(), o.begin() + o.size() * 7 / 10, o.end()); most = o[o.size() * 7 / 10]; } }
    auto pale = [&](float x, float y) {
        const float fx = std::clamp((x + W * .5f) / CELL - .5f, 0.f, gx - 1.01f), fy = std::clamp((y + H * .5f) / CELL - .5f, 0.f, gy - 1.01f); const int i = int(fx), j = int(fy); const float a = fx - i, b = fy - j;
        return std::min(1.f, ((share[j * gx + i] * (1 - a) + share[j * gx + i + 1] * a) * (1 - b) + (share[(j + 1) * gx + i] * (1 - a) + share[(j + 1) * gx + i + 1] * a) * b) / most);
    };
    auto gold = [&](float x, float y) { return M.goldWear[std::clamp(int((.04f + .34f * wearAt(x, y) + .56f * pale(x, y)) * TONES), 0, TONES - 1)]; };
    // The lines are grown by 12 mm so they run under the feathers instead of leaving hairline slits, and all layers sit within 0.4 mm so no edge shades the paint beside it.
    for (const auto& t : lines) { const P2 c{(t[0].x + t[1].x + t[2].x) / 3, (t[0].y + t[1].y + t[2].y) / 3}; P2 g[3]; for (int i = 0; i < 3; i++) { const float dx = t[i].x - c.x, dy = t[i].y - c.y, l = std::max(1e-4f, std::hypot(dx, dy)); g[i] = {t[i].x + dx / l * .012f, t[i].y + dy / l * .012f}; } wornTri(S, q, g[0], g[1], g[2], .0098f, gold); }
    for (const auto& t : bird) wornTri(S, q, t[0], t[1], t[2], .010f, gold);
    // Wider feathers: a strip along every outline edge of the wing, laid under the artwork.
    std::map<std::array<int, 4>, int> edge; auto key = [](P2 a, P2 b) { std::array<int, 4> k{int(std::lround(a.x * 5000)), int(std::lround(a.y * 5000)), int(std::lround(b.x * 5000)), int(std::lround(b.y * 5000))}; if (std::tie(k[2], k[3]) < std::tie(k[0], k[1])) { std::swap(k[0], k[2]); std::swap(k[1], k[3]); } return k; };
    for (const auto& t : bird) for (int i = 0; i < 3; i++) edge[key(t[i], t[(i + 1) % 3])]++;
    // The painted feathers run out to a point, so the extra width fades over the last 3 m of the wing.
    const P2 axis{.61f, .79f}; float reach = -1e9f; for (const auto& t : bird) for (const P2& p : t) reach = std::max(reach, p.x * axis.x + p.y * axis.y);
    for (const auto& t : bird) for (int i = 0; i < 3; i++) {
        const P2 a = t[i], b = t[(i + 1) % 3], c = t[(i + 2) % 3]; if (edge[key(a, b)] != 1 || std::max(a.y, b.y) < H * (.5f - .40f)) continue;
        const float l = std::hypot(b.x - a.x, b.y - a.y); const float g = .085f * std::clamp((reach - .6f - (a.x + b.x) * .5f * axis.x - (a.y + b.y) * .5f * axis.y) / 2.4f, 0.f, 1.f); if (l < 1e-4f || g < .004f) continue;
        P2 n{(b.y - a.y) / l, -(b.x - a.x) / l}; if (n.x * (c.x - a.x) + n.y * (c.y - a.y) > 0) n = {-n.x, -n.y};
        const P2 e{(b.x - a.x) / l * g * .3f, (b.y - a.y) / l * g * .3f}, A{a.x - e.x, a.y - e.y}, B{b.x + e.x, b.y + e.y}, C{B.x + n.x * g, B.y + n.y * g}, D{A.x + n.x * g, A.y + n.y * g};
        wornTri(S, q, A, B, C, .0096f, gold); wornTri(S, q, A, C, D, .0096f, gold);
    }
}
// Marks on the black pit lane strip, read with the reader's right towards -X: groups of sponsors, and between them the
// car number in white and the name in red outside each pair of garages. Measured on flattened clip frames up to x 231;
// numbers read in the clip are 77 44 7 5 33 3 18 35. The rest follows the garage order of the season and is authored.
static void pitStrip(Scene& S, const Mats& M) {
    const float y = -17.15f, z = .007f; auto at = [&](float x) { return Sheet{{x, y, 0}, {-1, 0, 0}, {0, -1, 0}, Z, nullptr}; };
    auto f1 = [&](float x) { centred(S, at(x), "F1", "MARK", 0, 0, 1.30f, z, M.floorInk); };
    struct Group { float f0, rolex, pirelli, dhl, f1; };
    for (const Group& g : {Group{41.7f, 47.5f, 52.3f, 58.0f, 64.6f}, Group{86.0f, 91.3f, 95.8f, 100.9f, 107.5f}, Group{144.75f, 150.3f, 155.0f, 160.5f, 167.0f}, Group{209.3f, 215.0f, 219.6f, 225.0f, 231.5f},
                           Group{273.5f, 279.1f, 283.7f, 289.2f, 295.7f}, Group{338.0f, 343.6f, 348.2f, 353.7f, 360.2f}}) {
        f1(g.f0); rolex(S, at(g.rolex), 0, 0, .40f, z, M.floorInk); centred(S, at(g.pirelli), "PIRELLI", "WORD", 0, -.20f, .74f, z, M.floorInk); dhl(S, at(g.dhl), 0, -.35f, .47f, z, M.floorInk); f1(g.f1);
    }
    struct Driver { float x; const char *number, *name; };   // x is the left edge of the number for the reader
    for (const Driver& d : {Driver{74.0f, "N77", "BOTTAS"}, Driver{81.3f, "N44", "HAMILTON"}, Driver{118.25f, "N7", "RAIKKONEN"}, Driver{124.7f, "N5", "VETTEL"}, Driver{133.2f, "N33", "VERSTAPPEN"}, Driver{139.0f, "N3", "RICCIARDO"},
                            Driver{178.0f, "N11", "PEREZ"}, Driver{186.5f, "N31", "OCON"}, Driver{196.7f, "N18", "STROLL"}, Driver{203.85f, "N35", "SIROTKIN"}, Driver{242.2f, "N27", "HULKENBERG"}, Driver{250.7f, "N55", "SAINZ"},
                            Driver{260.9f, "N10", "GASLY"}, Driver{268.05f, "N28", "HARTLEY"}, Driver{306.7f, "N8", "GROSJEAN"}, Driver{315.2f, "N20", "MAGNUSSEN"}, Driver{325.4f, "N14", "ALONSO"}, Driver{332.55f, "N2", "VANDOORNE"},
                            Driver{371.0f, "N9", "ERICSSON"}, Driver{378.6f, "N16", "LECLERC"}}) {
        const float cap = .60f, num = .62f; const auto *n = bhmarks::find("TYPE", d.number), *w = bhmarks::find("TYPE", d.name); if (!n || !w) continue;
        mark(S, at(d.x), "TYPE", d.number, -n->x0 * num, -num * .5f, num, z, M.floorInk);
        Sheet q = at(d.x - (n->x1 - n->x0) * num - .10f); q.r = q.r * .86f; mark(S, q, "TYPE", d.name, -w->x0 * cap, -cap * .5f, cap, z, M.floorRed);
    }
}

// Two small plates seen beside the left rail in clip frame 491, placed against the rail ends of bh_barrier.cpp.
static void railPlates(Scene& S, const Mats& M) {
    const V F{1, 0, 0}, Y{0, 1, 0};
    if (const auto& l = barrierLine("STRAIGHT_L2"); l.size() > 1) {   // red plate with a white F on the last bay of the fence, which stops short of the rail
        float s = l.back().x; while (s > l.front().x && !barrierFace(s, 1).fence) s -= .25f;
        fPlate(S, M, {s - 1.4f, barrierFace(s - 1.4f, 1).mesh - .02f, 1.90f}, .24f, .34f);
    }
    if (const auto& l = barrierLine("STRAIGHT_L3"); l.size() > 1) {   // white panel under a dark box on an arm; its marks cannot be read, so it is left plain
        const V e = l.back(); const float x = e.x - 5.f, y = e.y - .15f, z = 2.75f; const Sheet q = facing({x, y, z}, F);
        slab(S, q, .78f, .52f, .02f, M.white); panel(S, q, -.39f, -.26f, .39f, .26f, 0, M.white); rim(S, q, .78f, .52f, .018f, M.alu);
        block(S, {x - .04f, y, z + .36f}, F, Y, Z, {.07f, .39f, .09f}, .008f, M.black);
        rhs(S, {x - .06f, y - .30f, z + .49f}, {x - .06f, y + 1.46f, z + .49f}, Z, .05f, .05f, M.galv); rhs(S, {x - .06f, y + 1.46f, 0}, {x - .06f, y + 1.46f, z + .55f}, Y, .08f, .08f, M.galv);
    }
}
}

void sign(Scene& S) {
    using namespace sg; const Mats M = materials(S); const size_t first = S.tris.size(), firstLight = S.lights.size();
    // Everything down to lift() is built with its foot at z = 0 and then set on the ground.
    groundPanel(S, M); pitStrip(S, M);
    startGantry(S, M); secondLights(S, M); clockTower(S, M); pitExit(S, M); pitScreen(S, M); farBridge(S, M); railPlates(S, M); marshalPosts(S, M); pitBoards(S, M, [&](V c, float w, float h) { fPlate(S, M, c, w, h); });
    colorEdition(S, M);
    // Three boards near Turn 1: the first two print the airline towards the cameras, the long one shows a plain side.
    auto airline = [&](const Sheet& q) { gulfAir(S, M, q, 0, 0, .106f, .003f); };
    for (const V o : {V{579.9f, 10.84f, 0}, V{623.5f, 10.88f, 0}}) smallBoard(S, M, o, {1, 0, 0}, 1.24f, .60f, .17f, airline);
    // The third one turns a black face with a pale middle to the drivers (onboard frames 1336 to 1374); what the pale part says cannot be read.
    smallBoard(S, M, {670.4f, 10.72f, 0}, {1, 0, 0}, 1.24f, .60f, .10f, airline, [&](const Sheet& q) { panel(S, q, -.30f, -.20f, .30f, .20f, .003f, M.sheetWear[TONES / 2]); });
    // Long block beyond the pit exit: grey sides, paler top, standing straight on the grass (frame 700).
    const int side = S.mat({.29f, .345f, .35f}, .72f, 0, PAINT, .04f), cap = S.mat({.62f, .65f, .60f}, .72f, 0, PAINT, .04f);
    const V run = unit(V{9.55f, .40f, 0}), over = unit(V{-.40f, 9.55f, 0});
    block(S, {670.65f, -38.8f, .53f}, run, over, Z, {4.79f, .14f, .56f}, .02f, side); block(S, {670.65f, -38.8f, 1.10f}, run, over, Z, {4.79f, .142f, .014f}, .006f, cap);
    smallBoard(S, M, {-125, 10.45f, 0}, {1, 0, 0}, 1.5f, .70f, .30f, [&](const Sheet& q) { centred(S, q, "TYPE", "DRS", 0, 0, .34f, .003f, M.navy); });
    // White sheets on the grandstand rail from x 179 to the marker block; the faint logos are read as Gulf Air.
    if (const auto& l = barrierLine("STRAIGHT_L1"); l.size() > 1) { float t = 0, a = 0; for (size_t i = 1; i < l.size(); i++) { const float d = len(l[i] - l[i - 1]); if (l[i - 1].x < 179.4f) a = t + d * std::min(1.f, (179.4f - l[i - 1].x) / std::max(.01f, l[i].x - l[i - 1].x)); t += d; } facings(S, M, l, a, t - .25f, .05f, .92f, 5.0f, M.white, [&](const Sheet& q) { gulfAir(S, M, q, 0, 0, .150f, .003f); }); }
    auto tyre = [&](const Sheet& q) { centred(S, q, "PIRELLI", "WORD", 0, 0, .63f, .003f, M.pirelli); };
    {   // one unbroken band up to the Turn 1 screen, x 659.8 to 726.2; ends, height and word spacing are from onboard frames 1336 to 1400
        std::vector<V> l = barrierLine("STRAIGHT_L4"); for (const V& p : barrierLine("T1_SIDE")) l.push_back(p);
        auto along = [&](float x) { float t = 0; for (size_t i = 1; i < l.size(); i++) { const float d = len(l[i] - l[i - 1]); if (l[i].x >= x) return t + d * (x - l[i - 1].x) / std::max(.01f, l[i].x - l[i - 1].x); t += d; } return t; };
        if (l.size() > 2) facings(S, M, l, along(659.8f), along(726.2f), .05f, 1.05f, 5.1f, M.yellow, tyre);
    }
    // Yellow boards outside Turn 2, on both sides of the orange block. The words are not evenly spaced; the centres below are measured
    // along each rail on clip frames 885 to 959, and the sheets meet halfway between them.
    auto band = [&](const char* name, std::vector<float> at, float end) {
        const auto l = railPath(barrierLine(name), 4.f); if (l.size() < 2) return; const V along = unit(l.back() - l.front()); float all = 0; for (size_t i = 1; i < l.size(); i++) all += len(l[i] - l[i - 1]);
        while (at.back() + 5.3f + 1.7f < end + all) at.push_back(at.back() + 5.3f);
        for (size_t i = 0; i < at.size(); i++) {
            const float a = i ? (at[i - 1] + at[i]) * .5f : .03f, b = i + 1 < at.size() ? (at[i] + at[i + 1]) * .5f : all - .03f, off = at[i] - (a + b) * .5f; if (b - a < 3.2f) break;
            facings(S, M, l, a, b, .05f, 1.08f, 1e6f, M.yellow, [&](const Sheet& q) { centred(S, q, "PIRELLI", "WORD", dot(q.r, along) > 0 ? off : -off, 0, .63f, .003f, M.pirelli); });
        }
    };
    band("T2_OUTER_2", {3.24f, 9.24f, 15.12f, 20.99f, 26.76f, 32.39f, 37.99f, 43.54f, 48.92f, 54.12f}, -1e6f);
    band("T2_OUTER_1", {5.56f, 10.93f, 16.53f, 21.87f, 26.93f, 32.22f, 37.53f, 42.81f}, 0);
    // White boards on the rail inside Turn 1, clip frames 700 to 719: five logos 7.6 m apart, stretched along the rail.
    if (const auto l = railPath(barrierLine("T1_INNER_0"), 4.f); l.size() > 1) facings(S, M, l, 21.5f, 21.5f + 7.6f * 6, .05f, .95f, 7.6f, M.white, [&](const Sheet& q) {
        Sheet t = q; const float k = 1.38f; t.r = q.r * k; if (q.wave) t.wave = [&q, k](float x, float y) { return q.wave(x * k, y); }; gulfAir(S, M, t, 0, 0, .205f, .003f); });
    lift(S, first, firstLight);
    pirelliGantry(S, M); pZero(S, M);   // these read ground() themselves
}

// The pit screen changes between clip frames 74 and 75 and at 205; the finish line is crossed at frame 167.5, 50 frames a second.
static int pitAdvert(double t) { return t < (74.5 - 167.5) / 50 ? 0 : t < (204.5 - 167.5) / 50 ? 1 : 2; }
int displayKey(double t) { return pitAdvert(t) + 3 * sg::editionStep(t); }
void display(Scene& S, double t) {
    using namespace sg; const Mats M = materials(S); const size_t first = S.tris.size(), firstLight = S.lights.size(); const Sheet q = facing(SCREEN + V{.004f, 0, 0}, {1, 0, 0}); const int key = pitAdvert(t);
    panel(S, q, -SCREEN_W * .5f, -SCREEN_H * .5f, SCREEN_W * .5f, SCREEN_H * .5f, 0, key == 1 ? M.ledWhite : M.ledYellow);
    if (key == 0) centred(S, q, "PIRELLI", "WORD", 0, 0, 1.42f, .003f, M.ledPirelli); else if (key == 2) dhl(S, q, 0, 0, 1.10f, .003f, M.ledRed);
    edition(S, editionStep(t)); lift(S, first, firstLight);
}
}
