// Bahrain 2018 pit side: pit lane, pit building, end block, garages, terrace, pit-wall team stands and equipment.
// World: finish line at the origin, +X travel, +Y driver's left. s = x. lat = metres to the driver's right of the centreline.
// Plan from OpenStreetMap way 187123416 (c) OpenStreetMap contributors, ODbL, checked by eye against frames of the clip.
// Authored: bay spacing inside a module, interiors, rear elevation, team order beyond the third stand, equipment detail.
// Floodlight poles and roof-arm lamps, the pit wall, printed lane logos and people are other modules.
#include <array>
#include "bh_pit_kit.h"
#include "bh_people.h"
#if __has_include("bh_track.h")
#include "bh_track.h"
#define BH_HAS_ROAD 1
#endif

namespace BHPIT {

constexpr float S0 = -62, SA = -42, S1 = 428, WE = 395, RUN = 42.7f, BAY = RUN / 6, FRONT = 30.f;   // garages, terrace: written in their own frame, moved by IN_G and IN_T
constexpr float IN_G = 2.2f, IN_T = 3.2f;                               // metres nearer the track, from the solved cameras of frames 20 and 167
constexpr float PIER0 = 57.4f, PITCH = 51.3f;                            // seven piers, spacing from a 2017 satellite picture, position from the clip
constexpr float MODULE[6] = {61.7f, 113.f, 164.3f, 215.6f, 266.9f, 318.2f};   // first s of each run of six garages
constexpr float STEP_TOP = .50f;   // crew step behind the pit wall, which is 1.45 m high
constexpr float STEP_SHIFT = 0;   // moves all the steps along s together with the crew, the boards and the fence openings
constexpr int STANDS = 7;
constexpr float STAND[STANDS] = {67.95f, 119.6f, 137.9f, 168.7f, 200.6f, 243.5f, 281.5f};   // centres, all from the clip (roof 2.45 m high); the last from frames 305 and 446 together, +-5 m, and none is seen after it
constexpr float STRIPES[5] = {127.3f, 147.85f, 158.5f, 197.6f, 209.3f};      // worn red bars across the walkway, from the clip
constexpr float BOX[10] = {62.2f, 97.1f, 134.3f, 169, 187, 204.1f, 234.2f, 256, 288, 308};   // pit box centres: the first two from the clip, the rest authored near each team's garages
constexpr int TEAM_OF[36] = {0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 3, 3, 3, 4, 4, 4, 5, 5, 5, 6, 6, 6, 7, 7, 7, 8, 8, 8, 9, 9, 9, -1, -1, -1, -1};
inline float bayS(int k) { return MODULE[k / 6] + BAY * (k % 6 + .5f); }
inline float sideShift() {
#ifdef BH_HAS_ROAD
    return bh::road(0).wr - 7.5f;
#else
    return 0;
#endif
}

// Inner edge of the walkway: it ends inside the pit wall, wherever the track module puts that wall.
inline float wallIn(float dy) {
#ifdef BH_HAS_ROAD
    return -bh::PIT_WALL_Y + .15f - dy;
#else
    return 10.45f + 0 * dy;
#endif
}

struct Pit : Fit {
    float dy; int walkTone, stoneOut, stoneB, roofSilver, roofPale, roofNavy, ledRed, sand, sandB, sandC, joint, seam2, silver, white, band, inkRed, membrane, frame, lounge, warm, arc, asphalt, strip, redFloor, wornLine, stoneNear, clad, pillar; int pave[3][14][2], cloth[5];
    Pit(Scene& s, const Mats& m, float d) : Fit(s, m, Fr{V(0, -(26.2f + d), 0), V(-1, 0, 0), V(0, -1, 0)}), dy(d) {
        auto Q = [&](V c, float r, float metal = 0, int f = PLAIN, float coat = 0, V e = {}) { return s.mat(c, r, metal, f, coat, e); };
        sand = Q({.484f, .443f, .349f}, .84f, 0, CONCRETE); sandB = Q({.465f, .423f, .330f}, .86f, 0, CONCRETE); sandC = Q({.502f, .462f, .367f}, .82f, 0, CONCRETE);
        joint = Q({.075f, .060f, .042f}, .92f); seam2 = Q({.215f, .165f, .108f}, .92f); white = Q({.70f, .69f, .65f}, .48f, 0, PAINT, .08f); band = Q({.80f, .52f, .012f}, .38f, 0, PLAIN, .2f); inkRed = Q({.50f, .012f, .012f}, .4f);
        membrane = Q({.84f, .815f, .755f}, .58f, 0, FABRIC); for (int k = 0; k < 5; k++) { const float a = .67f - .085f * k; cloth[k] = Q({a, a * .972f, a * .93f}, .66f, 0, FABRIC); } frame = Q({.055f, .058f, .062f}, .38f, .4f, PAINT, .1f); lounge = Q({.32f, .20f, .11f}, .5f, 0, PLAIN, .15f);
        warm = Q({.8f, .7f, .5f}, .4f, 0, PLAIN, 0, {9.f, 4.1f, 1.1f}); arc = Q({.8f, .8f, .9f}, .4f, 0, PLAIN, 0, {5.f, 6.4f, 11.f});
        asphalt = Q({.080f, .077f, .076f}, .84f, 0, ASPHALT); strip = Q({.046f, .046f, .054f}, .84f, 0, ASPHALT); silver = Q({.56f, .57f, .60f}, .40f, .45f, FABRIC); redFloor = Q({.31f, .085f, .070f}, .7f, 0, ROADPAINT);
        // Paving tones set against the clip: apron 1.5 times the track near the lane, 1.0 near the garages; walkway warmer and paler.
        // Fourteen rows of tone from the lane to the garages, for three stretches: before s 57, a joining slab or two, after s 78.
        { const float nr[9] = {.136f, .137f, .141f, .145f, .146f, .150f, .158f, .167f, .170f}, fr[9] = {.192f, .191f, .188f, .179f, .156f, .131f, .120f, .113f, .108f};
          for (int z = 0; z < 3; z++) for (int r = 0; r < 14; r++) for (int v = 0; v < 2; v++) { const float x = std::clamp((18.18f + .523f * (r + .5f) - 18.6f) / .8f, 0.f, 7.999f), f = x - int(x), w = z * .5f; const int i = int(x); const float a = ((nr[i] + (nr[i + 1] - nr[i]) * f) * (1 - w) + (fr[i] + (fr[i + 1] - fr[i]) * f) * w) * (v ? 1.018f : .982f), q = r / 13.f; pave[z][r][v] = Q({a, a * (.968f - .022f * q), a * (.930f - .080f * q)}, .88f, 0, CONCRETE); } }
        stoneNear = Q({.155f, .147f, .133f}, .86f, 0, CONCRETE); stoneB = Q({.150f, .143f, .132f}, .88f, 0, CONCRETE); stoneOut = Q({.113f, .107f, .097f}, .86f, 0, CONCRETE); wornLine = Q({.165f, .159f, .148f}, .8f, 0, ROADPAINT); clad = Q({.022f, .022f, .024f}, .55f, 0, FABRIC); pillar = Q({.60f, .53f, .455f}, .7f, 0, CONCRETE); walkTone = Q({.285f, .252f, .208f}, .88f, 0, CONCRETE);
        roofSilver = Q({.40f, .41f, .43f}, .42f, .2f, PAINT, .1f); roofPale = Q({.72f, .72f, .72f}, .42f, 0, PAINT, .12f); roofNavy = Q({.020f, .026f, .058f}, .40f, 0, PAINT, .15f); ledRed = Q({.5f, .02f, .02f}, .4f, 0, PLAIN, 0, {5.f, .12f, .10f});
    }
    V A(float s, float l, float z) const { return {s, -(l + dy), z}; }
    void bx(float s0, float s1, float l0, float l1, float z0, float z1, int m, float r = 0) const { cube(A((s0 + s1) * .5f, (l0 + l1) * .5f, (z0 + z1) * .5f), V(1, 0, 0), V(0, 1, 0), Z, {std::fabs(s1 - s0) * .5f, std::fabs(l1 - l0) * .5f, std::fabs(z1 - z0) * .5f}, r, m); }
    void flat(float s0, float s1, float l0, float l1, float z, int m, float step = 6) const {
        int n = std::max(1, int(std::ceil((s1 - s0) / step))), k = std::max(1, int(std::ceil((l1 - l0) / step)));
        for (int i = 0; i < n; i++) for (int j = 0; j < k; j++) { float a = s0 + (s1 - s0) * i / n, b = s0 + (s1 - s0) * (i + 1) / n, c = l0 + (l1 - l0) * j / k, d = l0 + (l1 - l0) * (j + 1) / k; auto v = [&](float x, float y) { return Vert{A(x, y, z), Z, {x, y}}; }; S.smooth(v(a, c), v(b, c), v(b, d), m); S.smooth(v(a, c), v(b, d), v(a, d), m); }
    }

    // ---- Walls -------------------------------------------------------------------------------------
    // Room behind an opening a b c d (bottom left, bottom right, top right, top left): five faces, furniture, lamp.
    void room(V a, V b, V c, V d, V n, float depth, bool lit, int id) const {
        const bool dim = !lit && depth < 1.5f; const int wl = dim ? M.lining : M.wall;   // shallow unlit rooms read near black in frame 20
        V in = unit(V(-n.x, -n.y, 0)) * depth, r = unit(b - a); V a2 = a + in, b2 = b + in, c2 = c + in, d2 = d + in; a2.z = b2.z = a.z; c2.z = d2.z = d.z;
        quad(a, b, b2, a2, Z, id % 2 ? M.carpet : lounge); quad(d, c, c2, d2, -Z, dim ? wl : M.tile); quad(a2, b2, c2, d2, unit(-in), wl); quad(a, a2, d2, d, r, wl); quad(b, b2, c2, c, -r, wl);
        V q = mix(a, b, .5f) + in * .55f; float w = len(b - a), h = d.z - a.z; V back = unit(in);
        cube(q + Z * .37f, r, back, Z, {std::min(.8f, w * .35f), .35f, .02f}, .008f, lounge); for (int i : {-1, 1}) cube(q + r * (i * std::min(.7f, w * .3f)) + Z * .18f, r, back, Z, {.02f, .3f, .17f}, 0, M.steel);
        cube(q + Z * .60f + back * .1f, r, back, Z, {.27f, .012f, .16f}, .006f, M.black); cube(q + Z * .60f + back * .087f, r, back, Z, {.25f, .001f, .14f}, 0, lit && id % 4 == 0 ? M.screen : M.black);
        V s = a2 + r * (w * .26f) - back * .2f; for (int k = 0; k < 3; k++) cube(s + Z * (.35f + .42f * k), r, back, Z, {w * .2f, .16f, .012f}, 0, lounge); for (int k = 0; k < 9; k++) cube(s + r * (w * (-.16f + .04f * k)) + Z * (.35f + .42f * (k % 3) + .15f), r, back, Z, {.018f, .1f, .13f}, 0, dim ? M.black : k % 2 ? M.redInk : M.blueInk);
        V l = mix(d, c, .5f) + in * .5f - Z * .03f; if (lit) lamp(l, -Z, r, std::min(.7f, w * .3f), .09f, V(1, .80f, .55f) * 15.f); else cube(l, r, back, Z, {std::min(.7f, w * .3f), .09f, .02f}, 0, M.trim); (void)h;
    }
    // Recessed window: reveal, frame, mullion, glass and a real room.
    void window(V a, V b, V c, V d, V n, float reveal, int mull, bool lit, int id, float depth = 4.2f) const {
        V in = n * -reveal, a1 = a + in, b1 = b + in, c1 = c + in, d1 = d + in, r = unit(b - a), up = unit(d - a);
        quad(a, b, b1, a1, up, sandC); quad(d, c, c1, d1, -up, sandB); quad(a, a1, d1, d, r, sandB); quad(b, b1, c1, c, -r, sandB);
        for (auto e : {std::pair<V, V>{a1, b1}, {b1, c1}, {c1, d1}, {d1, a1}}) bar(e.first, e.second, n, .09f, .11f, frame, .012f);
        for (int k = 1; k < mull; k++) bar(mix(a1, b1, float(k) / mull), mix(d1, c1, float(k) / mull), n, .055f, .09f, frame);
        quad(a1 - n * .02f, b1 - n * .02f, c1 - n * .02f, d1 - n * .02f, n, M.glass); quad(a1 - n * .032f, b1 - n * .032f, c1 - n * .032f, d1 - n * .032f, -n, M.glass);
        room(a1 - n * .08f, b1 - n * .08f, c1 - n * .08f, d1 - n * .08f, n, depth, lit, id);
    }
    struct Hole { int i, j, w, h; bool lit; float x0 = 0, x1 = 0; };   // x0, x1: stone jambs left standing inside the opening, in panel widths
    // Leaning wall of separate stone panels with open joints. Corners: bottom left, bottom right, top right, top left.
    void wall(V a, V b, V c, V d, V n, int nx, int nz, int salt, std::vector<Hole> holes = {}, float depth = 4.2f) const {
        auto at = [&](float x, float y) { return mix(mix(a, b, x), mix(d, c, x), y); };
        const float w = len(b - a), h = len(d - a), gx = .010f / w, gz = .010f / h; std::vector<char> used(size_t(nx * nz), 0);
        for (auto& o : holes) { for (int i = o.i; i < o.i + o.w; i++) for (int j = o.j; j < o.j + o.h; j++) used[size_t(j * nx + i)] = 1;
            const float X0 = (o.i + o.x0) / nx, X1 = (o.i + o.w - o.x1) / nx, Y0 = float(o.j) / nz, Y1 = float(o.j + o.h) / nz; window(at(X0, Y0), at(X1, Y0), at(X1, Y1), at(X0, Y1), n, .38f, o.x0 + o.x1 > .3f ? 1 : std::max(2, o.w), o.lit, salt + o.i * 7 + o.j, depth);
            if (o.x0 > 0) quad(at(float(o.i) / nx, Y0), at(X0, Y0), at(X0, Y1), at(float(o.i) / nx, Y1), n, sandB); if (o.x1 > 0) quad(at(X1, Y0), at(float(o.i + o.w) / nx, Y0), at(float(o.i + o.w) / nx, Y1), at(X1, Y1), n, sandC); }
        for (int j = 0; j < nz; j++) for (int i = 0; i < nx; i++) { if (used[size_t(j * nx + i)]) continue;
            float x0 = float(i) / nx, x1 = float(i + 1) / nx, y0 = float(j) / nz, y1 = float(j + 1) / nz; V p[4] = {at(x0 + gx, y0 + gz), at(x1 - gx, y0 + gz), at(x1 - gx, y1 - gz), at(x0 + gx, y1 - gz)}, e = n * -.035f; float t = hash(salt * 97 + i * 13 + j, 5); int m = t < .34f ? sand : t < .68f ? sandB : sandC;
            quad(p[0], p[1], p[2], p[3], n, m); for (int k = 0; k < 4; k++) { V u = p[k], v = p[(k + 1) % 4], o = unit((u + v) * .5f - (p[0] + p[2]) * .5f); quad(u, v, v + e, u + e, o, m); }
            quad(at(x0, y0) + e, at(x1, y0) + e, at(x1, y1) + e, at(x0, y1) + e, n, seam2); }
    }
    // Block that leans back as it rises. b = plan at the foot, t = plan at the top (s0, s1, lat0, lat1).
    struct Plan { float s0, s1, l0, l1; };
    void block(Plan b, Plan t, float z0, float z1, int salt, std::vector<Hole> front = {}, float panel = 1.9f, int sides = 3) const {
        V p[4] = {A(b.s0, b.l0, z0), A(b.s1, b.l0, z0), A(b.s1, b.l1, z0), A(b.s0, b.l1, z0)}, q[4] = {A(t.s0, t.l0, z1), A(t.s1, t.l0, z1), A(t.s1, t.l1, z1), A(t.s0, t.l1, z1)}; V mid = (p[0] + p[2] + q[0] + q[2]) * .25f;
        for (int k = 0; k < 4; k++) { int j = (k + 1) % 4; V n = unit(cross(p[j] - p[k], q[k] - p[k])); if (dot(n, (p[k] + q[j]) * .5f - mid) < 0) n = -n; float w = len(p[j] - p[k]), h = z1 - z0; if (k == 1 && (sides & 4)) continue;
            if (k == 2 || (k == 1 && !(sides & 1)) || (k == 3 && !(sides & 2))) quad(p[k], p[j], q[j], q[k], n, sandB); else wall(p[k], p[j], q[j], q[k], n, std::max(1, int(std::lround(w / panel))), std::max(1, int(std::lround(h / 1.25f))), salt + k * 31, k == 0 ? front : std::vector<Hole>{}); }
        V u[4], v[4]; for (int k = 0; k < 4; k++) { V o = unit(q[k] - (q[0] + q[2]) * .5f); u[k] = q[k] + V(o.x, o.y, 0) * .09f; v[k] = u[k] + Z * .16f; } for (int k = 0; k < 4; k++) { int j = (k + 1) % 4; V n = unit(cross(u[j] - u[k], Z)); if (dot(n, u[k] - mid) < 0) n = -n; quad(u[k], u[j], v[j], v[k], n, sandC); } quad(v[0], v[1], v[2], v[3], Z, sandC); quad(u[0], u[1], u[2], u[3], -Z, sandB);
    }
    // Floodlight in the ground, or fixed to a wall, that washes the stone.
    void washer(V c, V n, V along, float k) const { V b = cross(n, along); cube(c, along, b, n, {.24f, .09f, .06f}, .015f, frame); lamp(c + n * .064f, n, along, .20f, .06f, V(1, .83f, .56f) * k); }

    // ---- Main building -----------------------------------------------------------------------------
    void garageFront(int k) const {
        const float s = bayS(k), l = FRONT; const int t = TEAM_OF[k]; const float h = BAY * .5f, o = 2.95f; const bool dim = t >= 0 && !(k == 0 || k == 3 || k == 4 || (k > 6 && k % 5 == 2));   // openings 1, 2 and 6 read dark in frame 167; beyond 7 authored
        // Tapered white pillars between the openings: slim at the foot, broad under the terrace.
        for (int d : {-1, 1}) { V n(0, 1, 0); float a = s + d * h; auto p = [&](float x, float lat, float z) { return A(a - d * x, lat, z); }; quad(p(0, l - .55f, 0), p(.30f, l - .55f, 0), p(h - o, l - .55f, 3.42f), p(0, l - .55f, 3.42f), n, pillar); quad(p(.30f, l - .55f, 0), p(.30f, l + .06f, 0), p(h - o, l + .06f, 3.42f), p(h - o, l - .55f, 3.42f), V(float(-d), 0, -.13f), pillar); bx(std::min(a, a - d * .34f), std::max(a, a - d * .34f), l - .59f, l - .50f, 0, .22f, M.alu, .008f); quad(p(0, l + .06f, 0), p(h - o, l + .06f, 0), p(h - o, l + .06f, 3.42f), p(0, l + .06f, 3.42f), n, M.wall); }
        bx(s - h, s + h, l - .55f, l + .12f, HEAD, 3.55f, pillar, .02f);
        // Party walls and ceiling.
        for (int d : {-1, 1}) bx(std::min(s + d * 3.0f, s + d * h), std::max(s + d * 3.0f, s + d * h), l + .06f, l + 12, 0, 3.5f, dim ? M.lining : M.wall); bx(s - h, s + h, l + .1f, l + 12, 3.44f, 3.54f, M.ceiling); bx(s - h, s + h, l + 10.4f, l + 10.6f, 0, 3.44f, M.wall);
        flat(s - h, s + h, l, l + 10.4f, .006f, M.epoxy);
        bx(s - o - .07f, s - o, l - .02f, l + .14f, 0, HEAD, M.galv, .012f); bx(s + o, s + o + .07f, l - .02f, l + .14f, 0, HEAD, M.galv, .012f);
        if (t >= 0) { int slot = 0; for (int j = k; j > 0 && TEAM_OF[j - 1] == t; j--) slot++; garage(-s, t, slot, true, true, dim); bx(s - o, s + o, l, l + .05f, HEAD - .42f, HEAD, M.door, .012f); for (int q = 0; q < 5; q++) bx(s - o, s + o, l + .3f + q * .62f, l + .9f + q * .62f, HEAD + .04f, HEAD + .08f, M.door, .012f); bx(s - o + .02f, s + o - .02f, l - .60f, l - .56f, HEAD - .02f, HEAD + .24f, M.team[t], .012f); bx(s - o + .02f, s + o - .02f, l - .605f, l - .60f, HEAD + .02f, HEAD + .06f, M.team2[t]); }
        else { for (int q = 0; q < 6; q++) bx(s - o, s + o, l, l + .05f, q * .55f + .006f, q * .55f + .544f, M.door, .012f); for (int q = 0; q < 4; q++) { float c = s - 2.1f + q * 1.4f; bx(c - .34f, c + .34f, l - .012f, l, 1.76f, 2.06f, M.seal, .011f); bx(c - .30f, c + .30f, l - .016f, l - .013f, 1.80f, 2.02f, M.glass); } rod(A(s + .4f, l - .05f, .82f), A(s - .4f, l - .05f, .82f), .013f, M.steel, 8, true); }
        char num[12]; std::snprintf(num, sizeof num, "%d", k + 1); V c = A(s + h, l - .575f, 2.55f); cube(c, V(1, 0, 0), V(0, 1, 0), Z, {.24f, .02f, .24f}, .012f, M.trim); text(num, c + V(0, .022f, 0), V(-1, 0, 0), Z, .28f, .001f, M.numberInk, .36f);
    }
    void terrace(int m) const {
        const float a = MODULE[m], b = a + RUN, f = 29.35f, back = 34.6f, z = 4.95f; const V X(1, 0, 0), O(0, 1, 0);
        bx(a, b, f + .1f, 50, 3.56f, z, sandC, .02f); flat(a, b, f + .12f, back, z + .004f, M.slab);
        // Yellow band under the terrace edge: a leaning board in bays, with raised letters.
        V up = unit(V(0, .12f, 1)), n = cross(up, X); if (n.y < 0) n = -n;
        for (int k = 0; k < 6; k++) { float s = a + BAY * (k + .5f); V c = A(s, f - .02f, 3.77f); cube(c, X, up, n, {BAY * .5f - .012f, .41f, .045f}, .015f, band); for (float e : {-.42f, .42f}) cube(c + up * e, X, up, n, {BAY * .5f, .018f, .06f}, .011f, M.alu); text("PIRELLI", c + n * .046f - X * .35f, -X, up, .52f, .006f, inkRed, 3.6f, .006f); V t = c + n * .05f + X * 2.4f; lathe(t, n, {{0, .34f}, {.05f, .33f}, {.06f, .28f}, {.05f, .20f}}, 24, {M.tyre}); lathe(t + n * .058f, n, {{0, .285f}, {.002f, .262f}}, 24, {m % 2 ? M.soft : M.ultra}); lathe(t + n * .02f, n, {{.03f, .2f}, {.0f, .1f}, {.03f, 0}}, 16, {M.rim}); }
        // Balustrade: posts, handrail, glass.
        for (int k = 0; k <= 24; k++) { float s = a + .05f + ((RUN - .1f) * k) / 24; bar(A(s, f + .22f, z), A(s, f + .22f, z + 1.08f), X, .05f, .05f, M.greyB, .011f); if (k < 24) { bx(s + .06f, s + 1.71f, f + .213f, f + .227f, z + .10f, z + .98f, M.glass); for (float e : {.35f, 1.5f}) bx(s + e - .03f, s + e + .03f, f + .20f, f + .24f, z + .06f, z + .14f, M.alu); } } rod(A(a, f + .22f, z + 1.1f), A(b, f + .22f, z + 1.1f), .03f, M.greyB, 12, true);
        // Lounge behind: glazing, floor, furniture, lamps.
        const float zc = z + 3.05f; flat(a, b, back, 41, z + .02f, lounge); bx(a, b, back - .2f, 50, zc, zc + .35f, sandB, .02f); bx(a, b, 41, 41.2f, z, zc, M.wall); quad(A(a, back, zc - .004f), A(b, back, zc - .004f), A(b, 41, zc - .004f), A(a, 41, zc - .004f), -Z, M.tile);
        for (int k = 0; k <= 24; k++) { float s = a + RUN * k / 24; bx(s - .035f, s + .035f, back - .06f, back + .08f, z, zc, frame, .012f); if (k < 24 && k % 8 != 5) { bx(s + .035f, s + 1.744f, back - .008f, back + .008f, z + .09f, zc - .08f, M.glass); bx(s + .035f, s + 1.744f, back - .04f, back + .04f, z + 2.25f, z + 2.31f, frame); } } bx(a, b, back - .05f, back + .05f, z, z + .09f, frame); bx(a, b, back - .05f, back + .05f, zc - .08f, zc, frame);
        for (int k = 0; k < 6; k++) { float s = a + BAY * (k + .5f); int id = m * 9 + k; table(A(s - 1.8f, 37 + hash(id, 2), z + .02f), id); table(A(s + 1.7f, 38.3f, z + .02f), id + 50); lamp(A(s, 37.4f, zc - .03f), -Z, X, 1.1f, .10f, V(1, .80f, .55f) * (id % 4 == 1 ? 3.f : 8.f)); bx(s - 1.15f, s + 1.15f, 37.28f, 37.52f, zc - .026f, zc, M.alu);
            if (k % 3 == 1) { bx(s - 2.4f, s + 2.4f, 40.0f, 40.5f, z + .02f, z + 1.1f, lounge, .015f); bx(s - 2.5f, s + 2.5f, 39.92f, 40.56f, z + 1.1f, z + 1.15f, M.linen, .012f); for (int q = 0; q < 14; q++) lathe(A(s - 2.1f + q * .32f, 40.7f, z + 1.5f + .4f * (q % 2)), Z, {{0, .036f}, {.17f, .036f}, {.22f, .013f}, {.29f, .013f}}, 6, {q % 3 ? M.brass : M.plant}); for (int q = 0; q < 2; q++) bx(s - 2.3f, s + 2.3f, 40.6f, 40.98f, z + 1.47f + .4f * q, z + 1.5f + .4f * q, lounge); } else { bx(s - 1.0f, s + 1.0f, 40.93f, 41, z + 1.3f, z + 2.45f, M.black, .015f); bx(s - .96f, s + .96f, 40.925f, 40.93f, z + 1.34f, z + 2.41f, id % 2 ? M.screen : M.screenB); }
            // High tables on the terrace, a post, and struts to the canopy.
            for (float d : {-2.1f, 1.6f}) { V q = A(s + d, 31.7f, z); lathe(q, Z, {{0, .24f}, {.02f, .24f}, {.03f, .035f}, {1.04f, .03f}, {1.05f, .33f}, {1.09f, .33f}, {1.09f, 0}}, 16, {M.steel, M.steel, M.steel, M.steel, M.linen, M.linen}); for (int g = 0; g < 3; g++) { V e = q + V(.18f * std::cos(g * 2.1f + id), .18f * std::sin(g * 2.1f + id), 1.09f); lathe(e, Z, {{0, .03f}, {.12f, .036f}, {.12f, 0}}, 8, {M.glass}); } }
            lamp(A(s, 33.9f, zc - .02f), -Z, X, .5f, .06f, V(1, .86f, .66f) * 7.f); }
        // Flat roof with plant.
        for (int k = 0; k < 2; k++) { float s = a + 10 + 21 * k; chiller(-s, 47.4f - 26.2f, zc + .35f, 2.2f, 5.f, 3); bx(s + 4, s + 9, 46.2f, 47.0f, zc + .5f, zc + 1.2f, M.tray, .02f); } railing(A(a, 45.4f, zc + .35f), A(b, 45.4f, zc + .35f), 1.0f, M.galv, 2.4f, 2);
    }
    void rear() const {   // paddock side, not seen in the clip: authored
        for (int m = 0; m < 6; m++) { float a = MODULE[m], b = a + RUN; std::vector<Hole> h; for (int k = 0; k < 8; k++) h.push_back({1 + k * 3, 4, 2, 1, (k * 5 + m) % 4 == 0}); wall(A(b, 50, 0), A(a, 50, 0), A(a, 50, 8.1f), A(b, 50, 8.1f), V(0, -1, 0), 24, 7, 400 + m, h); for (int k = 0; k < 6; k++) { float s = a + BAY * (k + .5f); bx(s - .95f, s + .95f, 49.98f, 50.06f, 0, 2.25f, M.steel, .015f); bx(s - .03f, s + .03f, 50.05f, 50.075f, .1f, 2.2f, M.alu); } bx(a, b, 50.0f, 51.4f, 2.7f, 2.85f, white, .02f); }
        for (int m = 0; m < 6; m++) bx(MODULE[m], MODULE[m] + RUN, 42, 42.15f, 0, 3.6f, M.wall);
    }
    void piers() const {
        for (int k = 0; k < 7; k++) { const float a = PIER0 + PITCH * k - 4.3f, b = a + 8.6f; block({a - .35f, b + .35f, 27.0f, 46.8f}, {a, b, 28.4f, 46.8f}, 0, 9.24f, 20 + k); for (float s : {a + 1.3f, b - 1.3f}) washer(A(s, 26.6f, .07f), unit(V(0, -.18f, 1)), V(1, 0, 0), 19.f);
            // Vent grille, wall box and conduit low on the face, a sprung line of lamps under the canopy.
            const float m = (a + b) * .5f; auto fl = [&](float z) { return 27.0f + 1.4f * z / 9.24f; }; bx(m - 1.5f, m + 1.5f, fl(1.f) - .05f, fl(1.f) + .1f, .75f, 1.25f, frame, .015f); for (int q = 0; q < 9; q++) bx(m - 1.42f, m + 1.42f, fl(1.f) - .075f, fl(1.f) - .045f, .79f + q * .05f, .81f + q * .05f, M.galv);
            for (float o : {-2.6f, 2.6f}) { bx(m + o - .2f, m + o + .2f, fl(1.5f) - .12f, fl(1.5f) + .1f, 1.2f, 1.8f, M.galv, .015f); rod(A(m + o, fl(1.8f) - .05f, 1.8f), A(m + o, fl(6.4f) - .05f, 6.4f), .02f, M.galv, 8); }
            for (float s : {m - .9f, m + .9f}) washer(A(s, 27.75f, 6.6f), unit(V(0, .3f, -1)), V(1, 0, 0), 17.f); }
    }
    // Slim stair tower past the last pier: position (s 369 +/- 10), width and height read from the onboard shot by signage_artist, details authored.
    void stairTower() const {
        const float s0 = 369.62f, s1 = 373.1f, H = 16.2f; auto fl = [&](float z) { return 25.0f + .5f * z / H; }; const V O(0, 1, 0), X(1, 0, 0);
        const V p[4] = {A(s0, 25.0f, 0), A(s1, 25.0f, 0), A(s1, 28.6f, 0), A(s0, 28.6f, 0)}, q[4] = {A(s0, 25.5f, H), A(s1, 25.5f, H), A(s1, 28.6f, H), A(s0, 28.6f, H)};
        wall(p[0], p[1], q[1], q[0], unit(V(0, H, .5f)), 2, 13, 160, {{1, 1, 1, 1, true, .22f, .22f}, {1, 3, 1, 1, false, .22f, .22f}, {1, 5, 1, 1, true, .22f, .22f}, {1, 7, 1, 2, false, .12f, .12f}, {1, 10, 1, 1, true, .22f, .22f}}, 2.4f); wall(p[0], p[3], q[3], q[0], -X, 2, 13, 161); wall(p[1], p[2], q[2], q[1], X, 2, 13, 162); quad(p[2], p[3], q[3], q[2], -O, sandB);
        for (int k = 0; k < 15; k++) { const float z = 8.84f + .158f * k; cube(A(s0 + 2.61f, fl(z) + .10f, z), X, unit(V(0, -1, -.55f)), unit(V(0, -.55f, 1)), {.73f, .075f, .012f}, .008f, sandB); }
        bx(s0 - .1f, s1 + .1f, 25.4f, 28.7f, H, H + .16f, sandC, .012f);
        bx(s0 - .05f, s0, 25.9f, 26.9f, 0, 2.15f, M.steel, .012f); bx(s0 - .062f, s0 - .05f, 26.72f, 26.76f, .95f, 1.15f, M.alu); bx(s0 - .5f, s0, 25.7f, 27.1f, 2.4f, 2.5f, sandC, .012f); lamp(A(s0 - .25f, 26.4f, 2.39f), V(0, 0, -1), O, .35f, .05f, V(1, .86f, .62f) * 14.f);
        for (float l : {25.75f, 28.3f}) rod(A(s0 - .05f, l, .1f), A(s0 - .05f, l, H - .1f), .04f, M.galv, 10); rod(A(s0 + 1.7f, 27.0f, H + .15f), A(s0 + 1.7f, 27.0f, H + 2.4f), .03f, M.galv, 8, true); washer(A(s0 + 1.7f, 24.6f, .07f), unit(V(0, -.16f, 1)), X, 26.f);
    }
    // One white fabric roof runs the length of the building: arches at the front edge, rising to a ridge behind. Piers stand through it.
    void canopy() const {
        const int N = 20, U = 18, W = 16; const float C0 = 47.6f, L = 16.1f, z0 = 4.95f;
        auto P0 = [&](int c, float t, float w) { if (c == 0) t = .6f + .4f * t; float g = std::pow(std::max(0.f, std::sin(PI * std::clamp(t, 0.f, 1.f))), .8f), k = (1 - w) * (1 - w), l0 = 27.15f - 1.15f * g; return A(C0 + L * (c + t), l0 + (40.2f - l0) * w, 7.05f + 1.35f * g * k + 4.1f * std::pow(w, 1.25f) - .7f * w * w * w * w); };
        auto nr = [&](int c, float t, float w) { float e = .01f; V x = P0(c, std::min(t + e, .999f), w) - P0(c, std::max(t - e, .001f), w), y = P0(c, t, std::min(w + e, 1.f)) - P0(c, t, std::max(w - e, 0.f)); V n = unit(cross(x, y)); return n.z < 0 ? -n : n; };
        for (int c = 0; c < N; c++) {
            for (int i = 0; i < U; i++) for (int j = 0; j < W; j++) { float t0 = float(i) / U, t1 = float(i + 1) / U, w0 = float(j) / W, w1 = float(j + 1) / W; V p[4] = {P0(c, t0, w0), P0(c, t1, w0), P0(c, t1, w1), P0(c, t0, w1)}, q[4] = {nr(c, t0, w0), nr(c, t1, w0), nr(c, t1, w1), nr(c, t0, w1)}; quadn(p[0], q[0], p[1], q[1], p[2], q[2], p[3], q[3], j < 4 ? membrane : cloth[std::min(4, (j - 4) / 2)]); V d[4]; for (int k = 0; k < 4; k++) d[k] = p[k] - q[k] * .02f; quadn(d[0], -q[0], d[1], -q[1], d[2], -q[2], d[3], -q[3], membrane); }
            // Edge tube with a hem below it, ribs, valley cable, seams in the cloth.
            std::vector<V> e, h; for (int i = 0; i <= 30; i++) { e.push_back(P0(c, i / 30.f, 0)); h.push_back(P0(c, i / 30.f, .025f) + Z * .015f); } S.tube(e, .07f, white, 10); S.tube(h, .018f, M.trim, 6);
            for (float t : {.25f, .5f, .75f}) { std::vector<V> v; for (int i = 0; i <= 14; i++) v.push_back(P0(c, t, i / 14.f) - Z * .07f); S.tube(v, .04f, white, 8); } for (float t : {.125f, .375f, .625f, .875f}) { std::vector<V> v; for (int i = 0; i <= 14; i++) v.push_back(P0(c, t, i / 14.f) + Z * .004f); S.tube(v, .010f, M.trim, 5); }
            std::vector<V> v; for (int i = 0; i <= 12; i++) v.push_back(P0(c, 0, i / 12.f) - Z * .05f); S.tube(v, c ? .06f : .10f, white, 10);
            // White masts on the terrace with two struts each, where the terrace is and not in front of a pier.
            for (float t : {.02f, .5f}) { V top = P0(c, t, .16f); float s = top.x; bool on = false; for (float m : MODULE) on |= s > m + .4f && s < m + RUN - .4f; if (!on) continue; V foot(s, top.y, z0); lathe(foot, Z, {{0, .17f}, {.03f, .17f}, {.05f, .09f}, {top.z - z0 - .04f, .08f}}, 16, {white}); for (float o : {-.10f, .10f}) if (t > .1f) rod(V(s, top.y, 7.1f), P0(c, t + o * 1.6f, .05f) - Z * .07f, .035f, white, 10); } }
        // Ridge tube and tie rods down to the flat roof.
        std::vector<V> r; for (int c = 0; c < N; c++) for (int i = 0; i < 6; i++) r.push_back(P0(c, i / 6.f, 1)); r.push_back(P0(N - 1, 1, 1)); S.tube(r, .09f, white, 10); for (int c = 0; c <= N; c++) { V q = P0(std::min(c, N - 1), c == N ? 1.f : 0.f, 1); rod(V(q.x, q.y, 8.2f), q, .11f, white, 14); rod(V(q.x, q.y - 3.2f, 8.2f), q, .03f, M.steel, 8); }
    }
    void bigScreen() const {
        const V c = A(107.3f, 30.15f, 12.25f), n = unit(V(.985f, .17f, -.04f)), r = unit(cross(Z, n)), u = cross(n, r); cube(c - n * .32f, r, u, n, {2.95f, 2.55f, .30f}, .04f, M.black);
        // Cabinets of a video wall. The picture is a plain view of a straight at night, built from emissive cells.
        std::vector<int> pal; const V col[7] = {{.03f, .04f, .07f}, {.40f, .47f, .60f}, {.70f, .76f, .86f}, {.10f, .22f, .09f}, {1.5f, 1.5f, 1.45f}, {.75f, .08f, .06f}, {.30f, .37f, .50f}}; for (V e : col) pal.push_back(S.mat({.02f, .02f, .02f}, .35f, 0, PLAIN, 0, e * 1.35f));
        const int nx = 104, ny = 90; for (int i = 0; i < nx; i++) for (int j = 0; j < ny; j++) { float x = (i + .5f) / nx * 2 - 1, y = (j + .5f) / ny; int k = 0; if (y < .66f) { float w = .10f + (0.66f - y) * 1.5f, q = (x - .15f) / w; k = std::fabs(q) < .92f ? (std::fabs(q - .2f) < .16f ? 1 : 6) : std::fabs(q) < 1 ? 4 : q < 0 && q > -1.25f ? 5 : 3; } else if (hash((i / 2) * 71 + j / 2, 3) > .975f) k = 4; else if (y > .93f) k = 0; if (k == 6 && hash(i / 3 * 31 + j / 2, 9) > .7f) k = 1;
            V q = c + r * (x * 2.8f) + u * ((y - .5f) * 4.8f) - n * .012f; float hx = 2.8f / nx * .96f, hy = 2.4f / ny * .96f; quad(q - r * hx - u * hy, q + r * hx - u * hy, q + r * hx + u * hy, q - r * hx + u * hy, n, pal[size_t(k)]); }
        for (float d : {-2.0f, 2.0f}) { V b = c + r * d - n * .5f; rod(V(b.x, b.y, 9.3f), V(b.x, b.y, 14.4f), .10f, M.steel, 14); rod(V(b.x, b.y, 13.4f), V(b.x, b.y, 9.3f) - V(n.x, n.y, 0) * 2.2f, .06f, M.steel, 10); }
    }

    // ---- End block at the pit entry (s -27 to 38) -----------------------------------------------------
    // Pointed fabric roof over a rectangle: s half length L, lat half width W, eave z0, height h, with a finial and mast.
    void tent(float sc, float lc, float L, float W, float z0, float h, float spire) const {
        const int R = 40, Q = 12; auto q = [&](int i, int j) { float t = TAU * i / R, e = float(j) / Q, cx = std::cos(t), cy = std::sin(t), k = 1 / std::max(std::fabs(cx), std::fabs(cy)), g = .05f + .95f * e, sag = .35f * std::pow(std::fabs(std::sin(2 * t)), 2.f); return A(sc + cx * k * L * g, lc + cy * k * W * g, z0 + h * std::pow(1 - e, 2.1f) + sag * e); };
        auto nr = [&](int I, int J) { V n = unit(cross(q(I + 1, J) - q(I + R - 1, J), q(I, std::min(J + 1, Q)) - q(I, std::max(J - 1, 0)))); return n.z < 0 ? -n : n; };
        for (int i = 0; i < R; i++) for (int j = 0; j < Q; j++) { V p[4] = {q(i, j), q(i + 1, j), q(i + 1, j + 1), q(i, j + 1)}, n[4] = {nr(i, j), nr(i + 1, j), nr(i + 1, j + 1), nr(i, j + 1)}; quadn(p[0], n[0], p[1], n[1], p[2], n[2], p[3], n[3], membrane); quadn(p[0] - n[0] * .02f, -n[0], p[1] - n[1] * .02f, -n[1], p[2] - n[2] * .02f, -n[2], p[3] - n[3] * .02f, -n[3], membrane); }
        std::vector<V> e; for (int i = 0; i <= R; i++) e.push_back(q(i % R, Q)); S.tube(e, .05f, white, 8); for (int i = 0; i < R; i += 5) { std::vector<V> c; for (int j = 0; j <= Q; j++) c.push_back(q(i, j) + Z * .006f); S.tube(c, .018f, M.trim, 6); }
        V top = A(sc, lc, z0 + h); lathe(top - Z * .35f, Z, {{0, .75f}, {.2f, .55f}, {.3f, .22f}, {.9f, .13f}, {.9f + spire, .03f}, {.95f + spire, 0}}, 18, {white}); rod(A(sc, lc, z0 - .1f), top, .18f, white, 14);
    }
    void endBlock() const {
        const V X(1, 0, 0), O(0, 1, 0), DN(0, 0, -1); const float H = 13.36f, e = 22.5f;   // H: roof deck; the parapet stands to 13.70
        auto front = [&](float z) { return 25.4f + 1.15f * z / H; };                       // leaning front of the stone block
        // Tower next to the garages, its broad face towards the garages, two spotlights high on it.
        // Raked or flared stone member, outline (z, outer l, inner l) measured in frame 20, extruded along s.
        auto bracket = [&](float s0, float s1, std::vector<V> k, int m) { for (size_t i = 0; i + 1 < k.size(); i++) { V a = k[i], b = k[i + 1]; auto P = [&](float s, V q, bool in) { return A(s, in ? q.z : q.y, q.x); }; for (float s : {s0, s1}) quad(P(s, a, false), P(s, a, true), P(s, b, true), P(s, b, false), V(s == s0 ? -1.f : 1.f, 0, 0), m); quad(P(s0, a, false), P(s1, a, false), P(s1, b, false), P(s0, b, false), unit(V(0, b.x - a.x, b.y - a.y)), m); quad(P(s0, a, true), P(s1, a, true), P(s1, b, true), P(s0, b, true), unit(V(0, a.x - b.x, a.z - b.z)), m); } };
        block({39.7f, 44.4f, 26.35f, 34}, {39.7f, 44.4f, 27.35f, 34}, 3.3f, 10.09f, 70, {}, 2.35f); wall(A(44.4f, 26.4f, 0), A(44.4f, 34, 0), A(44.4f, 34, 3.3f), A(44.4f, 26.35f, 3.3f), X, 3, 3, 71); wall(A(39.7f, 26.4f, 0), A(44.4f, 26.4f, 0), A(44.4f, 26.35f, 3.3f), A(39.7f, 26.35f, 3.3f), O, 2, 3, 72); quad(A(39.7f, 26.4f, 0), A(39.7f, 34, 0), A(39.7f, 34, 3.3f), A(39.7f, 26.35f, 3.3f), -X, sandB);
        bracket(43.95f, 44.5f, {{0, 25.46f, 25.94f}, {3.36f, 26.00f, 26.52f}}, sandC); quad(A(43.95f, 26.0f, 3.36f), A(44.5f, 26.0f, 3.36f), A(44.5f, 26.52f, 3.36f), A(43.95f, 26.52f, 3.36f), Z, sandC); rod(A(44.3f, 28.12f, 9.44f), A(44.72f, 28.12f, 9.44f), .025f, frame, 8); washer(A(44.72f, 28.12f, 9.38f), unit(V(-.35f, 0, -1)), O, 30.f); rod(A(42.2f, 27.5f, 9.44f), A(42.2f, 27.02f, 9.44f), .025f, frame, 8); washer(A(42.2f, 27.02f, 9.38f), unit(V(0, -.35f, -1)), X, 30.f);
        // Recessed wall between the tower and the first pier.
        { std::vector<Hole> h{{1, 4, 2, 1, true}, {4, 4, 1, 1, false}}; wall(A(44.4f, 31, 0), A(53.4f, 31, 0), A(53.4f, 31, 9.2f), A(44.4f, 31, 9.2f), O, 6, 7, 74, h); bx(46.2f, 48.2f, 30.94f, 31.02f, 0, 2.4f, M.steel, .015f); bx(47.18f, 47.22f, 30.92f, 30.95f, .1f, 2.35f, M.alu); washer(A(50.4f, 30.5f, .07f), unit(V(0, -.2f, 1)), X, 20.f); }
        bx(e, 53.4f, 31.0f, 47, 9.2f, 9.4f, sandC, .02f); quad(A(e, 47, 0), A(53.4f, 47, 0), A(53.4f, 47, 9.2f), A(e, 47, 9.2f), V(0, -1, 0), sandB);
        // Court behind the balcony: glazed rooms below and above, a blue door, tapered white pillars.
        bx(e, 39.28f, 26.05f, 31.5f, 3.30f, 3.70f, sandC, .02f); bx(25.25f, 39.28f, 25.5f, 26.05f, 3.40f, 3.70f, sandC); for (auto& r : std::initializer_list<std::array<float, 4>>{{25.2f, 39.3f, 25.4f, 25.6f}, {39.1f, 39.3f, 25.6f, 26.6f}, {25.2f, 25.4f, 25.6f, 26.1f}, {e, 25.2f, 25.9f, 26.1f}}) { bx(r[0], r[1], r[2], r[3], 3.36f, 4.72f, sandC, .015f); bx(r[0] - .02f, r[1] + .02f, r[2] - .02f, r[3] + .02f, 4.72f, 4.78f, sandC, .012f); }
        bx(28.9f, 36.4f, 25.34f, 25.40f, 3.96f, 4.60f, frame, .02f); for (float z : {4.01f, 4.55f}) bx(29.0f, 36.3f, 25.332f, 25.34f, z - .012f, z + .012f, M.alu);
        for (float s : {38.0f, 31.7f}) { std::vector<V> k; const float z[9] = {0, 1.0f, 1.7f, 2.05f, 2.35f, 2.6f, 2.8f, 2.95f, 3.38f}, o[9] = {26.59f, 26.57f, 26.53f, 26.50f, 26.44f, 26.34f, 26.22f, 26.10f, 25.70f}, in[9] = {26.87f, 26.86f, 26.88f, 26.92f, 26.99f, 27.08f, 27.20f, 27.34f, 27.75f}; for (int i = 0; i < 9; i++) k.push_back(V(z[i], o[i], in[i])); bracket(s, s + .82f, k, sandC); }
        bracket(23.95f, 24.45f, {{0, 24.98f, 25.24f}, {3.38f, 25.62f, 25.92f}}, sandC);
        bx(25.2f, 25.5f, 27.12f, 27.76f, .06f, 1.94f, M.blueInk, .015f); bx(25.16f, 25.54f, 27.08f, 27.80f, 0, .06f, M.steel, .012f); bx(25.5f, 25.512f, 27.43f, 27.45f, .1f, 1.9f, M.alu); rod(A(25.53f, 27.50f, .95f), A(25.53f, 27.50f, 1.2f), .012f, M.alu, 8, true);
        for (int q = 0; q < 5; q++) { float s = 23.1f + q * 3.30f; if (q == 3) { bx(s + .7f, s + 2.7f, 31.42f, 31.5f, 0, 2.5f, M.blueInk, .015f); bx(s + 1.68f, s + 1.72f, 31.40f, 31.43f, .05f, 2.45f, M.alu); for (float d : {1.5f, 1.9f}) rod(A(s + d, 31.38f, .9f), A(s + d, 31.38f, 1.4f), .014f, M.alu, 8, true); wall(A(s, 31.5f, 0), A(s + 2.86f, 31.5f, 0), A(s + 2.86f, 31.5f, 3.3f), A(s, 31.5f, 3.3f), O, 3, 3, 90); } else { window(A(s, 31.5f, .1f), A(s + 2.86f, 31.5f, .1f), A(s + 2.86f, 31.5f, 3.0f), A(s, 31.5f, 3.0f), O, .12f, 3, q != 1, 90 + q, 5); bx(s, s + 2.86f, 31.5f, 31.6f, 3.0f, 3.3f, sandB); bx(s, s + 2.86f, 31.5f, 31.6f, 0, .1f, sandB); } bx(s + 2.86f, s + 3.30f, 31.45f, 31.7f, 0, 3.3f, sandC, .015f); lamp(A(s + 1.5f, 28.8f, 3.28f), DN, X, .5f, .07f, V(1, .86f, .62f) * 12.f); bx(s + .95f, s + 2.05f, 28.68f, 28.92f, 3.284f, 3.30f, M.alu); } bx(e, 23.1f, 31.45f, 31.7f, 0, 3.3f, sandC, .015f); bx(39.55f, 39.72f, 31.45f, 31.7f, 0, 3.3f, sandC);
        { std::vector<Hole> h{{1, 0, 2, 2, true}, {4, 0, 2, 2, false}, {7, 0, 2, 2, true}}; wall(A(e, 31.5f, 3.7f), A(39.72f, 31.5f, 3.7f), A(39.72f, 31.5f, 9.2f), A(e, 31.5f, 9.2f), O, 10, 4, 84, h); }
        // Stone box carried over the near end of the balcony, spotlight on its front.
        block({e, 30.f, 26.1f, 31.5f}, {e, 30.f, 26.3f, 31.5f}, 7.5f, 10.04f, 86); quad(A(e, 26.1f, 7.5f), A(30, 26.1f, 7.5f), A(30, 31.5f, 7.5f), A(e, 31.5f, 7.5f), DN, sandB); rod(A(30.3f, 26.5f, 9.66f), A(30.3f, 25.6f, 9.66f), .03f, frame, 8, true); rod(A(29.9f, 26.5f, 9.66f), A(30.3f, 26.5f, 9.66f), .03f, frame, 8, true); washer(A(30.3f, 25.6f, 9.6f), unit(V(-.1f, -.35f, -1)), X, 26.f); for (int q = 0; q < 2; q++) lamp(A(24.4f + 3.7f * q, 28.6f, 7.48f), DN, X, .4f, .07f, V(1, .84f, .60f) * 9.f);
        // Blue-white light on a bent mast by the tower, silver cloth gathered above it.
        { auto q = [&](float t) { return A(39.0f, 26.37f + .24f * std::sin(PI * t), 5.18f + 2.55f * t); }; std::vector<V> v, m; for (int i = 0; i <= 26; i++) { v.push_back(q(i / 26.f)); m.push_back(q(i / 26.f) - V(.11f, 0, 0)); } S.tube(v, .06f, arc, 12); m.insert(m.begin(), A(38.89f, 26.40f, 3.7f)); m.push_back(A(38.89f, 26.5f, 9.2f)); S.tube(m, .055f, white, 12); for (int i = 0; i < 9; i++) { float t = (i + .5f) / 9; lamp(q(t) + V(.064f, 0, 0), V(1, 0, 0), unit(q(t + .02f) - q(t - .02f)), .13f, .03f, V(5.f, 6.4f, 11.f) * 2.9f); }
          const int K = 30, R = 12; auto f = [&](float x, float y) { float hang = 1 - y; return A(39.52f + .16f * std::sin(17.f * x + 2.2f * y) * (.35f + .65f * hang) + .10f * std::sin(31.f * x - 4.f * y) * hang, 25.75f + 1.95f * x + .20f * hang * (.5f - x), 9.32f - .10f * std::sin(PI * x) - hang * (1.05f + .55f * x * x + .12f * std::sin(23.f * x))); }; auto fn = [&](float x, float y) { V a = f(x + .008f, y) - f(x - .008f, y), b = f(x, y + .01f) - f(x, y - .01f), n = unit(cross(a, b)); return n.x < 0 ? -n : n; };
          for (int i = 0; i < K; i++) for (int j = 0; j < R; j++) { float x0 = float(i) / K, x1 = float(i + 1) / K, y0 = float(j) / R, y1 = float(j + 1) / R; V a = f(x0, y0), b = f(x1, y0), c = f(x1, y1), d = f(x0, y1), na = fn(x0, y0), nb = fn(x1, y0), nc = fn(x1, y1), nd = fn(x0, y1), o(.012f, 0, 0); quadn(a, na, b, nb, c, nc, d, nd, silver); quadn(a - o, -na, b - o, -nb, c - o, -nc, d - o, -nd, silver); } rod(A(39.52f, 25.7f, 9.33f), A(39.52f, 27.75f, 9.33f), .035f, white, 10, true); }
        // Stone block. Broad face towards the garages: three square windows high, two lower ones. Leaning front with slots.
        { const float l0 = front(0), l1 = front(H); std::vector<Hole> h{{1, 10, 1, 1, false}, {3, 10, 1, 1, false}, {5, 10, 1, 1, false}, {1, 5, 1, 2, true, .28f, .06f}, {0, 6, 1, 1, false, .12f, .05f}}; wall(A(e, l0, 0), A(e, 48, 0), A(e, 48, H), A(e, l1, H), X, 17, 13, 100, h, 1.35f);
          std::vector<Hole> s; for (int i : {3, 5, 7}) for (int j : {3, 8}) s.push_back({i, j, 1, 2, (i + j) % 4 == 0, .28f, .28f}); wall(A(14, front(3.3f), 3.3f), A(e, front(3.3f), 3.3f), A(e, l1, H), A(14, l1, H), unit(V(0, H, -1.15f) * -1.f + V(0, 2 * H, 2.3f)), 10, 12, 120, s, .95f);
          const float cb[8] = {12.0f, 9.13f, 6.73f, 4.39f, 1.92f, -.52f, -3.04f, -5.85f}, ct[8] = {13.58f, 10.96f, 8.44f, 5.82f, 3.28f, .65f, -1.94f, -4.74f}, zb = .12f, zt = 2.9f, zc = 3.42f, hw = .66f, back = 26.5f, endS = -9.3f; const V nf = unit(V(0, H, 1.15f));
          auto face = [&](float s0, float s1, float t0, float t1, float z0, float z1, int m) { quad(A(s0, front(z0), z0), A(s1, front(z0), z0), A(t1, front(z1), z1), A(t0, front(z1), z1), nf, m); };
          face(endS, e, endS, e, 0, zb, sandC); face(endS, e, endS, e, zt, zc, sandC); quad(A(endS, front(zc), zc), A(e, front(zc), zc), A(e, 26.4f, zc), A(endS, 26.4f, zc), Z, sandC); quad(A(endS, front(0), 0), A(endS, 27.1f, 0), A(endS, 27.1f, zc), A(endS, front(zc), zc), -X, sandB);
          for (int k = 0; k <= 8; k++) { float hiB = k ? cb[k - 1] - hw : e, hiT = k ? ct[k - 1] - hw : e, loB = k < 8 ? cb[k] + hw : endS, loT = k < 8 ? ct[k] + hw : endS; const int parts = k ? 1 : 2; for (int q = 0; q < parts; q++) { float a = float(q) / parts, b = float(q + 1) / parts, g = parts > 1 ? .006f : 0; face(loB + (hiB - loB) * a + g, loB + (hiB - loB) * b - g, loT + (hiT - loT) * a + g, loT + (hiT - loT) * b - g, zb, zt, sandC); if (parts > 1 && q) quad(A(loB + (hiB - loB) * a - g, front(zb) + .01f, zb), A(loB + (hiB - loB) * a + g, front(zb) + .01f, zb), A(loT + (hiT - loT) * a + g, front(zt) + .01f, zt), A(loT + (hiT - loT) * a - g, front(zt) + .01f, zt), nf, joint); }
            if (k == 8) break; const float b0 = cb[k] - hw, b1 = cb[k] + hw, t0 = ct[k] - hw, t1 = ct[k] + hw; quad(A(b0, back, zb), A(b1, back, zb), A(t1, back, zt), A(t0, back, zt), O, sandB); const V sn = unit(V(zt - zb, 0, b0 - t0)); quad(A(b0, front(zb), zb), A(b0, back, zb), A(t0, back, zt), A(t0, front(zt), zt), sn, sandB); quad(A(b1, front(zb), zb), A(b1, back, zb), A(t1, back, zt), A(t1, front(zt), zt), -sn, sandB); quad(A(b0, front(zb), zb), A(b1, front(zb), zb), A(b1, back, zb), A(b0, back, zb), Z, sandB); quad(A(t0, front(zt), zt), A(t1, front(zt), zt), A(t1, back, zt), A(t0, back, zt), DN, sandB); }
          quad(A(14, front(3.3f), 3.3f), A(14, 27.6f, 3.3f), A(14, 27.6f, H), A(14, l1, H), -X, sandB); quad(A(14, front(3.3f), 3.3f), A(e, front(3.3f), 3.3f), A(e, 26.4f, 3.3f), A(14, 26.4f, 3.3f), DN, sandB); }
        // Roof deck and parapet, exactly 13.70 high at the front; lamp arms of another module stand on it.
        bx(-9, e, 27.3f, 48, H - .16f, H, sandB); bx(-1.5f, e, 26.5f, 27.4f, H - .1f, 13.70f, sandC, .02f); bx(21.9f, e + .05f, 27.4f, 48, H, 13.70f, sandC, .02f); bx(-9, -1.5f, 26.4f, 27.4f, 13.0f, 13.42f, sandB, .02f);
        // Glass hall over three floors with a real interior; floors show as pale bands.
        const float a = -9, b = 14; bx(a, b, 33.0f, 33.3f, 0, H - .1f, M.wall); bx(a, b, 26.42f, 33, 3.10f, 3.42f, sandB, .02f); for (float z : {6.8f, 9.4f}) { bx(a, b, 26.56f, 33, z, z + .6f, frame, .02f); bx(a, b, 26.50f, 26.516f, z + .04f, z + .56f, M.tint); for (float o : {.0f, .6f}) bx(a, b, 26.38f, 26.56f, z + o - .035f, z + o + .035f, M.alu, .012f); } bx(a, b, 26.45f, 33, 13.0f, 13.2f, white, .02f);
        const float fl[4] = {3.42f, 7.4f, 10.0f, 13.0f}, tp[3] = {6.8f, 9.4f, 13.0f}; const int nb = 14; for (int f = 0; f < 3; f++) { flat(a, b, 26.8f, 33, fl[f] + .004f, f ? M.carpet : lounge); quad(A(a, 26.8f, tp[f] - .004f), A(b, 26.8f, tp[f] - .004f), A(b, 33, tp[f] - .004f), A(a, 33, tp[f] - .004f), DN, M.tile);
            for (int q = 0; q <= nb; q++) { float s = a + (b - a) * q / nb; bool pale = q == 8; bx(s - (pale ? .05f : .035f), s + (pale ? .05f : .035f), pale ? 26.34f : 26.42f, 26.62f, fl[f] - (pale ? .6f : 0.f), tp[f], pale ? white : frame, .012f); if (q < nb) { bx(s + .035f, s + (b - a) / nb - .035f, 26.50f, 26.516f, fl[f] + .05f, tp[f] - .05f, M.glass); bx(s, s + (b - a) / nb, 26.46f, 26.56f, fl[f] + 1.02f, fl[f] + 1.07f, frame); } }
            for (int q = 0; q < 6; q++) { float s = a + 2 + 3.8f * q; int id = f * 7 + q; bool lit = hash(id, 41) > .25f; if (lit) { lamp(A(s, 29.6f, tp[f] - .03f), DN, X, 1.0f, .08f, (f == 1 ? V(.80f, .90f, 1) : V(1, .84f, .62f)) * (6.f + 7.f * hash(id, 42))); } bx(s - 1.05f, s + 1.05f, 29.5f, 29.7f, tp[f] - .026f, tp[f], M.alu);
                if (id % 3 == 0) table(A(s, 29.2f, fl[f] + .01f), id); else { bx(s - .8f, s + .8f, 28.2f, 28.95f, fl[f] + .70f, fl[f] + .74f, lounge, .011f); for (float d : {-.7f, .7f}) bx(s + d - .025f, s + d + .025f, 28.25f, 28.9f, fl[f], fl[f] + .7f, M.steel); for (float d : {-.35f, .35f}) { bx(s + d - .26f, s + d + .26f, 28.7f, 28.73f, fl[f] + .86f, fl[f] + 1.2f, M.black, .011f); bx(s + d - .24f, s + d + .24f, 28.733f, 28.737f, fl[f] + .88f, fl[f] + 1.18f, q % 2 ? M.screen : M.screenB); chair(A(s + d, 29.45f, fl[f] + .01f), 0, M.leather); } }
                bx(s - .9f, s + .6f, 32.6f, 32.98f, fl[f], fl[f] + (q % 2 ? 1.0f : 2.0f), q % 2 ? M.cabinet : lounge, .015f); bx(s + 1.0f, s + 2.3f, 32.95f, 33.0f, fl[f] + 1.1f, fl[f] + 1.9f, id % 2 ? M.blueInk : M.linen, .011f); } }
        // Its end towards turn 15: glass return in front, stone behind.
        for (int f = 0; f < 3; f++) { for (int q = 0; q < 4; q++) { float l = 26.62f + 1.6f * q; bx(a - .01f, a + .01f, l + .035f, l + 1.565f, fl[f] + .05f, tp[f] - .05f, M.glass); bx(a - .05f, a + .06f, l + 1.565f, l + 1.635f, fl[f], tp[f], frame, .012f); } } wall(A(a, 33, 0), A(a, 48, 0), A(a, 48, H), A(a, 33, H), -X, 9, 11, 140, {{2, 5, 1, 1, true}, {5, 8, 1, 1, false}}, 3.f); quad(A(a, 48, 0), A(e, 48, 0), A(e, 48, H), A(a, 48, H), -O, sandB); quad(A(a, 26.6f, 0), A(a, 33, 0), A(a, 33, 3.4f), A(a, 26.6f, 3.4f), -X, sandB);
        // Lower lit box beyond the hall: stone base, bright glazed room, white panels along the top.
        { const float c = -18, d = -9.05f; block({c, d, 26.0f, 38}, {c, d, 26.2f, 38}, 0, 3.54f, 150, {}, 1.9f); bx(c, d, 36, 38, 3.7f, 8.8f, sandB); bx(c, d, 26.2f, 38, 8.8f, 9.0f, sandC, .02f); bx(c + .1f, d, 29.2f, 29.35f, 3.7f, 8.8f, M.wall); for (int q = 0; q < 6; q++) { float s = c + 8.95f * q / 6, w = 8.95f / 6; bx(s - .04f, s + .04f, 26.2f, 26.4f, 3.7f, 8.8f, frame, .012f); bx(s + .04f, s + w - .04f, 26.28f, 26.296f, 3.78f, 7.72f, M.glass); bx(s + .02f, s + w - .02f, 26.2f, 26.26f, 7.76f, 8.76f, white, .015f); } bx(c, d, 26.2f, 26.4f, 5.7f, 5.78f, frame); for (int q = 0; q < 3; q++) { lamp(A(c + 1.6f + 2.9f * q, 27.6f, 7.70f), DN, X, 1.1f, .10f, V(.86f, .94f, 1) * 17.f); bx(c + .45f + 2.9f * q, c + 2.75f + 2.9f * q, 27.48f, 27.72f, 7.704f, 7.76f, M.alu); bx(c + .7f + 2.9f * q, c + 2.4f + 2.9f * q, 28.75f, 29.18f, 3.7f, 5.2f, q % 2 ? M.cabinet : lounge, .015f); } bx(c, d, 26.4f, 29.3f, 7.76f, 7.84f, M.tile); for (int f = 0; f < 2; f++) for (int q = 0; q < 2; q++) bx(c - .01f, c + .01f, 26.45f + 1.4f * q, 27.8f + 1.4f * q, 3.8f + 2.f * f, 5.7f + 2.f * f, M.glass); }
        // Wall and ledge behind the ribbed foot.
        bx(-9, 22.05f, 26.9f, 27.1f, 0, 3.3f, sandB); bx(-9, 22.05f, 25.99f, 27.0f, 3.12f, 3.42f, sandC, .02f); 
        // Attic set back under a broad eave: columns, dark glazing, hanging orange lamps.
        const float ez = 16.1f; bx(-6, 20.3f, 29.6f, 47, H, ez, M.dark); bx(-8.5f, 24.0f, 27.2f, 48.6f, ez, ez + .26f, sandB, .03f); 
        // Face towards the apron: one set of dark bays under each pointed roof, near set from frame 20, far set from frame 167, plain wall between.
        // Each has a wide pier at its far end, a deep beam above and a low sill.
        for (auto w : {std::pair<float, float>{34.85f, 36.55f}, {36.55f, 38.3f}, {45.7f, 47.f}}) for (int k = 0; k < 2; k++) bx(20.3f, 21.3f, w.first + .005f, w.second - .005f, H + (ez - H) * .5f * k + .005f, H + (ez - H) * .5f * (k + 1) - .005f, k ? sand : sandB, .012f);
        auto set = [&](float l0, float l1, float pier, std::initializer_list<std::pair<float, float>> posts, std::initializer_list<std::pair<float, float>> bays) {
            bx(20.3f, 21.65f, l1, l1 + pier, H, ez, sandC, .03f); bx(20.3f, 21.12f, l0, l1, ez - 1.3f, ez, sandC, .02f); bx(20.3f, 21.25f, l0, l1, H, H + .22f, sandC, .02f);
            for (auto p : posts) bx(20.8f, p.second > .5f ? 21.4f : 21.2f, p.first - p.second * .5f, p.first + p.second * .5f, H + .2f, ez - 1.28f, p.second > .5f ? sandC : p.second < .21f ? frame : pillar, .02f);
            for (auto w : bays) { bx(20.86f, 20.89f, w.first, w.second, H + .22f, ez - 1.3f, M.tint); for (float z : {H + .25f, ez - 1.33f}) bx(20.83f, 20.95f, w.first, w.second, z - .03f, z + .03f, frame); const int n = std::max(1, int((w.second - w.first) / .9f + .5f)); for (int i = 1; i < n; i++) { const float l = w.first + (w.second - w.first) * i / n; bx(20.83f, 20.95f, l - .02f, l + .02f, H + .22f, ez - 1.3f, frame); } }
        };
        set(27.9f, 33.45f, 1.4f, {{32.13f, .25f}, {30.475f, .25f}, {28.05f, .2f}, {29.56f, .12f}}, {{29.62f, 30.35f}, {30.6f, 32.0f}, {32.26f, 33.45f}});
        set(38.3f, 44.25f, 1.45f, {{40.95f, .8f}, {39.2f, .25f}, {38.4f, .2f}}, {{38.5f, 39.07f}, {39.33f, 40.55f}, {41.35f, 44.25f}});
        for (int q = 0; q < 7; q++) { float s = -5.6f + 3.95f * q; bx(s - .32f, s + .32f, 28.0f, 28.64f, H, ez, sandC, .03f); if (q < 6) { bx(s + .1f, s + 3.85f, 29.52f, 29.55f, H + .1f, ez - .05f, M.tint); for (float d : {1.3f, 2.6f}) bx(s + d - .03f, s + d + .03f, 29.46f, 29.58f, H, ez, frame); } }
        for (auto w : {std::pair<float, float>{30.3f, 15.88f}, {38.6f, 15.6f}}) { const V l = A(23.0f, w.first, w.second); S.sphere(l, {.14f, .14f, .16f}, warm, 16, 8); rod(l, V(l.x, l.y, ez), .02f, frame, 6); lamp(l - Z * .19f, DN, X, .16f, .16f, V(1, .50f, .17f) * 14.f); lamp(l - X * .17f, -X, V(0, 1, 0), .12f, .12f, V(1, .50f, .17f) * 22.f); }
        // Rear wing carrying the third roof, then the three pointed roofs side by side.
        bx(0, e - .5f, 48.05f, 64, 0, 11.6f, sandB); bx(-.8f, e + .3f, 49.0f, 64.8f, 11.6f, 11.9f, sandC, .03f); tent(11, 33, 13.f, 5.1f, ez + .22f, 4.7f, 1.2f); tent(11, 43, 13.f, 4.9f, ez + .22f, 3.7f, 1.2f); tent(11, 57, 11.5f, 7.4f, 11.9f, 5.1f, 4.6f);
    }

    // ---- Apron -----------------------------------------------------------------------------------------
    // Nose with a complete front wing: c is the middle of the bulkhead, f the direction it points.
    void noseWing(V c, V f, int A1, int B) const {
        const V r = cross(f, Z); const int R = 18, K = 9; auto sec = [&](int i, int j, bool nrm) { float t = float(i) / K, th = TAU * j / R, w = .235f - .15f * std::pow(t, .8f), h = .20f - .135f * std::pow(t, .7f), cx = std::cos(th), cy = std::sin(th); auto se = [](float x) { return (x < 0 ? -1.f : 1.f) * std::pow(std::fabs(x), .75f); }; if (nrm) return unit(r * (cx / w) + Z * (cy / h) + f * .8f); return c + f * (1.30f * t) + r * (w * se(cx)) + Z * (h * se(cy) - .13f * t * t); };
        for (int i = 0; i < K; i++) for (int j = 0; j < R; j++) quadn(sec(i, j, false), sec(i, j, true), sec(i, j + 1, false), sec(i, j + 1, true), sec(i + 1, j + 1, false), sec(i + 1, j + 1, true), sec(i + 1, j, false), sec(i + 1, j, true), j > R / 2 ? M.black : A1);
        V tip = c + f * 1.33f - Z * .13f; for (int j = 0; j < R; j++) { tri(sec(K, j, false), sec(K, j + 1, false), tip, f, A1); tri(sec(0, j, false), sec(0, j + 1, false), c, -f, M.black); }
        for (float d : {-.09f, .09f}) cube(c + f * 1.02f + r * d - Z * .235f, f, r, Z, {.17f, .008f, .10f}, 0, M.black);
        const V w = c + f * 1.12f - Z * .34f; cube(w, r, f, Z, {.90f, .15f, .011f}, .004f, M.black); cube(w + f * .13f + Z * .004f, r, f, Z, {.90f, .02f, .012f}, .004f, B);
        for (int s : {-1, 1}) { for (int q = 0; q < 4; q++) { float t = .16f + .17f * q; V n = unit(Z + f * -t * -1.f), g = unit(cross(n, r)); cube(w + r * (s * (.60f - .02f * q)) - f * (.12f + .085f * q) + Z * (.035f + .043f * q), r, g, n, {.29f - .015f * q, .055f, .005f}, 0, q == 3 ? A1 : q == 2 ? B : M.black); } cube(w + r * (s * .905f) - f * .10f + Z * .075f, f, r, Z, {.27f, .007f, .105f}, .004f, A1); cube(w + r * (s * .72f) - f * .02f + Z * .10f, f, r, Z, {.12f, .005f, .07f}, 0, M.black); }
    }
    // Two noses on a wheeled rack.
    void noseRack(float s, float l, float yaw, int A1, int B, int n) const {
        V f = rot(V(1, 0, 0), Z, yaw), r = cross(f, Z), c = A(s, l, 0); for (int i : {-1, 1}) for (int j : {-1, 1}) { V q = c + f * (.42f * i) + r * (.30f * j); lathe(q + Z * .05f - r * .02f, r, {{0, 0}, {0, .05f}, {.04f, .05f}, {.04f, 0}}, 12, {M.rubber}); rod(q + Z * .09f, q + Z * (.55f + .72f * n), .018f, M.alu, 8, true); }
        for (int k = 0; k < n; k++) { float z = .62f + .72f * k; for (int i : {-1, 1}) { cube(c + f * (.42f * i) + Z * (z - .24f), r, f, Z, {.30f, .025f, .018f}, .006f, M.alu); cube(c + f * (.42f * i) + Z * (z - .215f), r, f, Z, {.20f, .035f, .012f}, .005f, M.rubber); } for (int j : {-1, 1}) rod(c - f * .42f + r * (.30f * j) + Z * (z - .24f), c + f * .42f + r * (.30f * j) + Z * (z - .24f), .014f, M.alu, 8); noseWing(c - f * .50f + Z * z, f, A1, B); } for (int j : {-1, 1}) rod(c - f * .42f + r * (.30f * j) + Z * .12f, c + f * .42f + r * (.30f * j) + Z * .12f, .016f, M.alu, 8);
    }
    // Tall curved screen beside a garage opening: a bent sheet standing on a foot, white edge all round.
    void screenFin(float s, int m, int m2) const {
        const int K = 16; auto lf = [&](float z) { return 24.8f + .62f * std::pow(z / 2.1f, 2.2f); }; auto lb = [&](float z) { return 26.0f - .10f * std::pow(z / 2.1f, 3.f); };
        for (int k = 0; k < K; k++) { float z0 = .05f + 2.05f * k / K, z1 = .05f + 2.05f * (k + 1) / K; int c = k < 4 || k == 11 ? m2 : m; for (float d : {-1.f, 1.f}) quad(A(s + d * .02f, lf(z0), z0), A(s + d * .02f, lb(z0), z0), A(s + d * .02f, lb(z1), z1), A(s + d * .02f, lf(z1), z1), V(d, 0, 0), c); }
        std::vector<V> v; for (int k = 0; k <= K; k++) { float z = .05f + 2.05f * k / K; v.push_back(A(s, lf(z), z)); } for (int k = K; k >= 0; k--) { float z = .05f + 2.05f * k / K; v.push_back(A(s, lb(z), z)); } S.tube(v, .028f, white, 8); bx(s - .22f, s + .22f, 24.85f, 25.95f, .0f, .04f, M.black, .012f); for (float l : {25.0f, 25.8f}) for (float d : {-1.f, 1.f}) rod(A(s + d * .19f, l, .03f), A(s + d * .02f, l, .5f), .010f, M.steel, 6);
    }
    void hose(float s0, float l0, float s1, float l1, int m, int id) const { std::vector<V> v; for (int i = 0; i <= 36; i++) { float t = i / 36.f, w = std::sin(PI * t); v.push_back(A(s0 + (s1 - s0) * t + .35f * w * std::sin(5.f * t + id), l0 + (l1 - l0) * t + .22f * w * std::sin(7.f * t + 2 * id), .014f)); } S.tube(v, .012f, m, 6); }
    void hoseReel(float s, float l, int A1, int id) const { V c = A(s, l, .42f), y(0, 1, 0); for (float d : {-.17f, .17f}) lathe(c + y * d, y, {{-.008f, 0}, {-.008f, .30f}, {.008f, .30f}, {.008f, 0}}, 24, {A1}); for (int k = 0; k < 6; k++) { std::vector<V> v; for (int i = 0; i <= 24; i++) { float a = TAU * i / 24; v.push_back(c + y * (-.135f + .054f * k) + V(std::cos(a), 0, std::sin(a)) * .22f); } S.tube(v, .026f, id % 2 ? M.hose : M.pipeRed, 6); } for (float d : {-.22f, .22f}) { rod(c + y * d, c + y * d + V(-.24f, 0, -.40f), .016f, M.steel, 8); rod(c + y * d, c + y * d + V(.24f, 0, -.40f), .016f, M.steel, 8); } rod(c - y * .24f, c + y * .24f, .02f, M.steel, 8, true); }
    void cart(float s, float l, float yaw, int A1, int id) const {
        V x = rot(V(1, 0, 0), Z, yaw), y = cross(Z, x), c = A(s, l, 0); cube(c + Z * .20f, x, y, Z, {.62f, .34f, .02f}, .01f, M.tool); for (int i : {-1, 1}) for (int j : {-1, 1}) lathe(c + x * (.46f * i) + y * (.29f * j - .02f) + Z * .08f, y, {{0, 0}, {0, .08f}, {.045f, .08f}, {.045f, 0}}, 14, {M.rubber}); for (int j : {-1, 1}) rod(c - x * .60f + y * (.28f * j) + Z * .2f, c - x * .72f + y * (.28f * j) + Z * .98f, .016f, M.alu, 8); rod(c - x * .72f - y * .28f + Z * .98f, c - x * .72f + y * .28f + Z * .98f, .018f, M.rubber, 8, true);
        if (id % 3 == 0) { cube(c + x * .15f + Z * .43f, x, y, Z, {.38f, .28f, .20f}, .02f, A1); cube(c + x * .15f + Z * .65f, x, y, Z, {.39f, .29f, .015f}, .008f, M.alu); for (float d : {-.2f, .5f}) cube(c + x * d + y * -.285f + Z * .62f, x, y, Z, {.03f, .01f, .04f}, 0, M.tool); } else if (id % 3 == 1) for (int k = 0; k < 3; k++) lathe(c + x * (-.32f + .32f * k) + Z * .22f, Z, {{0, .10f}, {.03f, .115f}, {.72f, .115f}, {.86f, .05f}, {.90f, .03f}, {.98f, .03f}, {.98f, 0}}, 16, {k == 1 ? M.greyB : M.black}); else { for (int k = 0; k < 2; k++) cube(c + x * (-.22f + .5f * k) + Z * .36f, x, y, Z, {.21f, .27f, .14f}, .015f, k ? M.black : M.hazard); cube(c + x * .05f + Z * .56f, x, y, Z, {.30f, .20f, .055f}, .02f, M.blanket); }
    }
    // Straight fabric screen standing in front of a closed garage: frame, cloth in three panels, dark skirt, feet and stays.
    void screenWall(float s, int cloth, int skirt) const {
        const float l = 25.8f, w = 2.55f; for (int i = 0; i <= 3; i++) { float x = s - w + i * w * 2 / 3; rod(A(x, l, .03f), A(x, l, 2.42f), .022f, M.alu, 10, true); bx(x - .05f, x + .05f, l - .40f, l + .40f, 0, .045f, M.black, .012f); rod(A(x, l + .36f, .04f), A(x, l + .01f, 1.1f), .013f, M.alu, 8); } for (float z : {.10f, .62f, 2.40f}) rod(A(s - w, l, z), A(s + w, l, z), .018f, M.alu, 8, true);
        const int n = 18, m = 8; for (int p = 0; p < 3; p++) for (int i = 0; i < n; i++) for (int j = 0; j < m; j++) { auto f = [&](int a, int b) { float u = float(a) / n, v = float(b) / m; return A(s - w + (p + u) * w * 2 / 3, l - .012f + .030f * std::sin(PI * u) * std::sin(PI * v) + .008f * std::sin(22 * u + 5 * v + p), .10f + 2.30f * v); }; auto nn = [&](int a, int b) { V x = f(std::min(a + 1, n), b) - f(std::max(a - 1, 0), b), y = f(a, std::min(b + 1, m)) - f(a, std::max(b - 1, 0)); V q = unit(cross(x, y)); return q.y < 0 ? -q : q; }; V a = f(i, j), b = f(i + 1, j), c = f(i + 1, j + 1), d = f(i, j + 1); V na = nn(i, j), nb = nn(i + 1, j), nc = nn(i + 1, j + 1), nd = nn(i, j + 1), o(0, -.004f, 0); int mt = j < 2 ? skirt : cloth; quadn(a, na, b, nb, c, nc, d, nd, mt); quadn(a + o, -na, b + o, -nb, c + o, -nc, d + o, -nd, mt); }
        cart(s - 1.3f, 24.9f, .1f, skirt, int(s)); bx(s + .5f, s + 1.5f, 24.75f, 25.3f, .02f, .62f, M.black, .02f); bx(s + .48f, s + 1.52f, 24.73f, 25.32f, .50f, .53f, M.alu);
    }
    void apron() const {
        // In front of the open garages: curved screens, chests, reels, trolleys and lines on the floor.
        const Pit G = moved(IN_G); for (int k = 0; k < 32; k++) { const int t = TEAM_OF[k], A1 = M.team[t], B = M.team2[t]; const float s = bayS(k); if (t == 1 && k < 6) screenFin(s + .6f, k % 2 ? A1 : M.black, k % 2 ? M.black : A1); if (k > 6 && k != 18 && k != 19 && hash(k, 55) > .74f) screenFin(s + 2.9f, A1, B); if (k == 18 || k == 19) { screenWall(s, k == 18 ? roofPale : M.team2[5], k == 18 ? M.team2[4] : M.black); continue; }
            G.toolChest(A(s + 2.35f, 27.0f, 0), V(1, 0, 0) * -1.f, A1, k); if (k % 2) hoseReel(s - 1.75f, 26.6f, A1, k); else cart(s - 1.6f, 26.4f, .5f * (hash(k, 51) - .5f), A1, k); if (k % 4 == 2) G.tyreStack(A(s - 2.6f, 27.0f, .02f), 3, k % 8 == 2 ? M.soft : M.ultra, k % 8 != 2, float(k));
            for (int q = 0; q < 3; q++) hose(s - 1.2f + q * 1.0f, 28.4f, s - 2.0f + 1.9f * q, 24.9f - .5f * hash(k * 3 + q, 52), q == 1 ? B : M.hose, k * 3 + q); if (k % 5 == 3) lathe(A(s + 1.7f, 26.7f, 0), Z, {{0, .07f}, {.42f, .07f}, {.50f, .045f}, {.58f, .02f}, {.58f, 0}}, 14, {M.pipeRed}); }
        for (float s : {61.8f, 63.0f}) screenFin(s, M.team[4], M.trim);
        // In front of the piers: spare noses on racks, flight cases, carts, wheels under covers.
        for (int p = 0; p < 7; p++) { const float c = PIER0 + PITCH * p; const int t = std::clamp(p == 0 ? 0 : TEAM_OF[std::min(35, 6 * p - 1)], 0, 9), A1 = M.team[t], B = M.team2[t]; const V o(0, 0, 0); (void)o; noseRack(c - 2.3f, 25.9f, p % 2 ? .12f : -.18f, A1, B, 2); if (p % 2 == 0) noseRack(c + .4f, 26.0f, .25f, A1, B, 1);
            for (int q = 0; q < 3; q++) { float s = c + 2.1f + .92f * q, h = .36f + .16f * hash(p * 5 + q, 53); bx(s - .42f, s + .42f, 26.05f, 26.65f, .10f, .10f + 2 * h, q == 1 ? A1 : M.black, .02f); for (float d : {-.40f, .40f}) bx(s + d - .02f, s + d + .02f, 26.04f, 26.66f, .10f, .10f + 2 * h, M.alu, .004f); bx(s - .43f, s + .43f, 26.04f, 26.66f, .08f + h * 1.3f, .10f + h * 1.3f, M.alu); for (int i : {-1, 1}) rod(A(s + i * .32f, 26.15f, .05f), A(s + i * .32f, 26.19f, .05f), .05f, M.rubber, 10, true); } cart(c - .6f, 25.2f, .2f, A1, p); }
    }

    // ---- Lane --------------------------------------------------------------------------------------
    void ground() const {
        // Lateral lines measured in the solved cameras: 12.10 walkway edge, 12.60 and 16.20 lane lines, 18.10 far line of the dark strip, 24.70 garage line.
        flat(S0, WE, wallIn(dy), 12.10f, .10f, walkTone, 5); bx(S0, WE, 12.08f, 12.16f, 0, .102f, walkTone); quad(A(WE, wallIn(dy), -.02f), A(WE, 12.16f, -.02f), A(WE, 12.16f, .10f), A(WE, wallIn(dy), .10f), V(1, 0, 0), walkTone); flat(WE, S1, wallIn(dy), 12.16f, 0, asphalt, 5); for (float s = S0 + 1.3f; s < WE; s += 2.6f) flat(s, s + .014f, wallIn(dy) + .02f, 12.07f, .1012f, seam2); flat(S0, WE, 12.16f, 12.52f, .003f, strip, 5);
        flat(S0, S1, 12.16f, 18.18f, 0, asphalt, 5); flat(S0, 406, 12.52f, 12.68f, .004f, M.white); flat(S0, S1, 16.12f, 16.28f, .004f, M.white); flat(S0, S1, 16.28f, 18.02f, .004f, strip, 5); flat(S0, S1, 18.02f, 18.18f, .004f, M.white);
        // Concrete apron cast in bays with sealed joints; a strip of asphalt crosses it by the end block.
        const float dk0 = 29.6f, dk1 = 39.2f; std::vector<float> cutS; for (float s = SA; s < S1; s += 6.96f) cutS.push_back(s); for (float d : {dk0, dk1}) cutS.push_back(d); cutS.push_back(S1); std::sort(cutS.begin(), cutS.end());
        for (size_t i = 0; i + 1 < cutS.size(); i++) { float s0 = cutS[i], s1 = cutS[i + 1]; if (s1 - s0 < .05f) continue; bool dark = s0 > dk0 - .01f && s1 < dk1 + .01f; for (int j = 0; j < 2; j++) { const float l0 = 18.18f + 3.66f * j, g = dark ? 0 : .008f; if (dark) { flat(s0, s1, l0, l0 + 3.66f, 0, asphalt); continue; }
            const int z = s1 < 57 ? 0 : s0 > 78 ? 2 : 1, v = hash(int(i) * 2 + j, 39) > .5f; for (int r = 0; r < 7; r++) flat(s0 + g, s1 - g, l0 + .5229f * r + (r ? 0 : g), l0 + .5229f * (r + 1) - (r == 6 ? g : 0), 0, pave[z][7 * j + r][v]); } }
        flat(SA, S1, 18.18f, 25.5f, -.007f, joint, 20); flat(SA, 66, 25.5f, 60, 0, stoneNear, 12); flat(66, S1, 25.5f, 60, 0, stoneOut, 12);   // grass of the track module lies before s -42
        flat(44.5f, 370, 24.60f, 24.76f, .004f, wornLine); flat(dk0, dk1, 25.5f, 27.f, .002f, asphalt);
        // Slot drain along the garages, cable covers, repair patches and hairline cracks.
        flat(44.5f, 370, 26.2f, 26.32f, .003f, M.drain); for (int k = 0; k < 40; k++) { float s = -38 + 11.4f * k + 5 * hash(k, 31), l = 19 + 5 * hash(k, 32); if (s > 28 && s < 40) continue; if (k % 4 == 0) flat(s, s + 1.1f + hash(k, 33), l, l + .5f + .5f * hash(k, 34), .002f, stoneB); else { std::vector<V> c; float x = s, y = l; for (int i = 0; i < 9; i++) { c.push_back(A(x, y, .0f)); x += .25f + .3f * hash(k * 20 + i, 35); y += .35f * (hash(k * 20 + i, 36) - .5f); } S.tube(c, .0045f, joint, 5); } }
        for (float s : STRIPES) for (int k = 0; k < 4; k++) for (int q = 0; q < 9; q++) { if (hash(int(s) * 40 + k * 9 + q, 37) > .86f) continue; float a = s - .62f + k * .40f, l0 = 10.12f + .205f * q, l1 = l0 + .205f, w = .13f + .03f * hash(int(s) + k * 9 + q, 38); auto x = [&](float l) { return a - .55f * (l - 11.f); }; quad(A(x(l0), l0, .1016f), A(x(l0) + w, l0, .1016f), A(x(l1) + w, l1, .1016f), A(x(l1), l1, .1016f), Z, redFloor); }
        for (float s = S0 + 10; s < S1; s += 22) { bx(s - .45f, s + .45f, 12.95f, 13.15f, .002f, .006f, M.drain); for (int k = 0; k < 9; k++) bx(s - .42f + k * .1f, s - .39f + k * .1f, 12.97f, 13.13f, .006f, .0075f, M.dark); }
    }
    // Streaky rubber on the apron from (s0, l0) to (s1, l1), fading at both ends.
    void skid(float s0, float l0, float s1, float l1, float w, float dark, int id) const {
        const int N = int((s1 - s0) / .3f), K = 9; for (int i = 0; i < N; i++) for (int k = 0; k < K; k++) { const float a = float(i) / N, b = float(i + 1) / N, e = std::fabs(2 * (k + .5f) / K - 1), f = dark * ease(0, .22f, a) * (1 - ease(.72f, 1, a)) * (1.12f - .55f * e * e); if (f < .16f + .42f * hash(id * 977 + k * 131, 7) + .16f * hash(id * 977 + k * 131 + i / 2, 8)) continue;
            auto q = [&](float u, int j) { return A(s0 + (s1 - s0) * u, l0 + (l1 - l0) * u * (.65f + .35f * u) + w * (float(j) / K - .5f), .0045f); }; quad(q(a, k), q(b, k), q(b, k + 1), q(a, k + 1), Z, M.mark[0][f > .98f ? 2 : f > .5f ? 1 : 0]); }
    }
    void boxMarks(int t) const {
        const float c = BOX[t], l = 23.2f; for (float d : {-1.07f, 0.f, 1.07f}) flat(c - 2.9f, c + 4.2f, l + d - .05f, l + d + .05f, .003f, M.yellow); flat(c + 2.62f, c + 2.74f, l - .95f, l - .06f, .0032f, M.yellow); flat(c + 2.62f, c + 2.74f, l + .06f, l + .95f, .0032f, M.yellow); for (float e : {-1.86f, 1.86f}) for (float d : {-.8f, .8f}) { flat(c + e - .36f, c + e + .36f, l + d - .24f, l + d - .20f, .0034f, M.white); flat(c + e - .36f, c + e + .36f, l + d + .20f, l + d + .24f, .0034f, M.white); }
        // Rubber from cars driving away and pulling in: long marks almost parallel to the lane. Measured for the second and sixth box.
        if (t == 1) { skid(102.f, 20.0f, 115.7f, 19.55f, .42f, 1, 1); skid(102.5f, 18.72f, 114.6f, 18.42f, .34f, .95f, 2); skid(117, 18.6f, 133, 18.75f, .22f, .45f, 3); skid(119, 20.05f, 133, 20.0f, .24f, .5f, 4); skid(75, 20.25f, 83, 19.2f, .20f, .4f, 5); skid(75.5f, 21.6f, 82, 20.9f, .18f, .35f, 6); }
        else if (t == 5) { skid(219, 19.55f, 232, 19.0f, .36f, .8f, 7); skid(219, 18.62f, 227, 18.42f, .30f, .8f, 8); skid(196, 18.5f, 203, 18.8f, .20f, .5f, 9); }
        else { const float j = 1.5f * hash(t, 71), q = .5f + .35f * hash(t, 72); skid(c + 5 + j, 20.0f, c + 16.5f + 2 * j, 19.5f, .36f, q, 20 + t); skid(c + 5.4f + j, 18.70f, c + 15.5f + 2 * j, 18.42f, .30f, q, 40 + t); skid(c - 15 + j, 18.6f, c - 6, 19.5f, .22f, .45f, 60 + t); }
        moved(4.4f).equipment(-c, t);
    }

    // ---- Pit wall stands -----------------------------------------------------------------------------
    // Box on the pit wall side, seats facing the track. End frame, roof height and lower panel measured in frame 20, end wall with a screen in frame 305.
    void stand(int t) const {
        const float s = STAND[t], L = 2.55f, D = 9.90f; const V x(1, 0, 0), y(0, -1, 0); const int A1 = M.team[t], B = M.team2[t]; auto at = [&](float a, float d, float z) { return A(s + a, D + d, z); }; auto b = [&](float a0, float a1, float d0, float d1, float z0, float z1, int m, float r = 0) { bx(s + a0, s + a1, D + d0, D + d1, z0, z1, m, r); };
        const int roof[10] = {roofSilver, A1, roofNavy, roofPale, roofPale, B, M.greyB, M.greyB, A1, roofPale}, edge[10] = {roofPale, roofPale, roofPale, A1, roofPale, M.black, roofPale, B, B, B}, stripe[10] = {M.greyB, A1, roofSilver, A1, roofPale, M.black, M.greyB, B, B, B}, body[10] = {roofSilver, A1, roofNavy, roofPale, roofPale, M.black, M.black, A1, A1, roofPale};
        // Floor plinth, desk, racks under it, a low back wall, two rows of screens.
        b(-L, L, .34f, 1.72f, .14f, .46f, body[t], .02f); b(-L, L, .32f, 1.76f, .46f, .52f, M.tray, .012f); b(-L - .01f, L + .01f, 1.715f, 1.73f, .34f, .42f, B); for (int i = 0; i < 2; i++) b(-L - .30f * (i + 1), -L - .01f, .9f, 1.6f, .1f, .38f - .14f * i, M.tray, .012f);
        b(-L, L, .62f, 1.08f, 1.22f, 1.265f, M.wall, .012f); b(-L, L, .36f, .42f, .52f, 1.62f, body[t], .015f); for (int i = 0; i < 5; i++) { float a = -L + .14f + i * .965f; b(a, a + .9f, .60f, 1.00f, .55f, 1.2f, M.cabinet, .012f); for (int q = 0; q < 7; q++) b(a + .06f, a + .84f, 1.00f, 1.006f, .62f + q * .075f, .665f + q * .075f, M.black); b(a + .74f, a + .78f, 1.006f, 1.01f, 1.12f, 1.14f, M.ledGreen); b(a + .1f, a + .8f, .44f, .60f, .60f, 1.0f, M.black, .012f); }
        for (int i = 0; i < 6; i++) for (int r = 0; r < 2; r++) { float a = -L + .51f + i * .815f; V n = unit(y + Z * (r ? -.20f : .12f)), up = unit(Z - n * n.z), c = at(a, .74f - .10f * r, 1.50f + r * .43f); cube(c, x, up, n, {.375f, .195f, .02f}, .012f, M.black); cube(c + n * .021f, x, up, n, {.355f, .177f, .0012f}, 0, hash(t * 40 + i * 2 + r, 7) > .42f ? M.screen : M.screenB); if (r) rod(c - n * .02f, at(a, .48f, 2.28f), .018f, M.black, 8); }
        for (int i = 0; i < 5; i++) { float a = -L + .52f + i * .955f; V q = at(a, 1.33f, .52f); lathe(q, Z, {{0, .20f}, {.015f, .20f}, {.03f, .035f}, {.62f, .028f}}, 14, {M.tool}); lathe(q + Z * .225f, Z, {{0, .21f}, {.012f, .222f}, {.024f, .21f}, {.012f, .198f}, {0, .21f}}, 18, {M.tool}); for (int k = 0; k < 3; k++) { V d = rot(x, Z, TAU * k / 3); rod(q + Z * .237f + d * .03f, q + Z * .237f + d * .2f, .008f, M.tool, 6); } cube(q + Z * .645f, x, y, Z, {.19f, .17f, .035f}, .03f, M.leather); cube(q + Z * .90f + y * .20f, x, y, Z, {.18f, .022f, .13f}, .02f, M.leather); for (float o : {-.12f, .12f}) rod(q + Z * .66f + y * .16f + x * o, q + Z * .85f + y * .2f + x * o, .011f, M.tool, 6);
            b(a - .22f, a + .22f, .88f, 1.03f, 1.266f, 1.282f, M.black, .004f); std::vector<V> h; V c = at(a + .33f, .96f, 1.32f); for (int j = 0; j <= 11; j++) { float th = PI * j / 11; h.push_back(c + x * (.085f * std::cos(th)) + Z * (.10f * std::sin(th))); } S.tube(h, .010f, M.black, 6); for (float d : {-.095f, .075f}) lathe(c + x * d - Z * .01f, x, {{0, 0}, {0, .04f}, {.03f, .04f}, {.03f, 0}}, 12, {M.black}); if (i % 2) cube(at(a - .32f, .90f, 1.275f), x, y, Z, {.10f, .14f, .006f}, 0, M.linen); }
        // Gently curved roof: panels along its length, pale edges, a rounded lip.
        const float E = L + .06f; const int K = 16; auto rf = [&](float a, float u) { return at(a, .50f + 1.16f * u, 2.50f - .13f * (1.9f * u - .55f) * (1.9f * u - .55f)); }; auto rn = [&](float u) { V d = rf(0, u + .01f) - rf(0, u - .01f), n = unit(cross(x, d)); return n.z < 0 ? -n : n; };
        for (int i = 0; i < K; i++) { float u0 = float(i) / K, u1 = float(i + 1) / K; V n0 = rn(u0), n1 = rn(u1); const int lip = t == 1 ? A1 : edge[t]; int m = i == 0 || i == K - 1 ? lip : i == 10 ? stripe[t] : roof[t]; quadn(rf(-E, u0), n0, rf(E, u0), n0, rf(E, u1), n1, rf(-E, u1), n1, m); V k0 = n0 * -.05f, k1 = n1 * -.05f; quadn(rf(-E, u0) + k0, -n0, rf(E, u0) + k0, -n0, rf(E, u1) + k1, -n1, rf(-E, u1) + k1, -n1, M.trim); for (float d : {-E, E}) quad(rf(d, u0), rf(d, u1), rf(d, u1) + k1, rf(d, u0) + k0, d < 0 ? -x : x, edge[t]); }
        for (float u : {0.f, 1.f}) { std::vector<V> v; for (int i = 0; i <= 12; i++) v.push_back(rf(-E + 2 * E * i / 12, u) - Z * .025f); S.tube(v, .032f, t == 1 ? A1 : edge[t], 10); } for (float a : {-L * .5f, 0.f, L * .5f}) { std::vector<V> v; for (int i = 0; i <= 10; i++) v.push_back(rf(a, .03f + .094f * i) + Z * .001f); S.tube(v, .006f, M.trim, 5); }
        // Plain painted shapes on the roofs, abstract: no badges.
        auto patch = [&](float a, float u, float ra, float ru, int id, int m, float up) { const int n = 22, G = 5; auto r = [&](int k, int j) { float th = TAU * (k % n) / n, g = (1 + .34f * std::sin(3 * th + id) + .20f * std::sin(5 * th + 2.1f * id)) * j / G; const float uu = std::clamp(u + ru * g * std::sin(th), .08f, .92f); return rf(std::max(a + ra * g * std::cos(th), -E + .06f), uu) + rn(uu) * up; }; for (int k = 0; k < n; k++) for (int j = 0; j < G; j++) { if (!j) tri(r(0, 0), r(k, 1), r(k + 1, 1), Z, m); else { tri(r(k, j), r(k, j + 1), r(k + 1, j + 1), Z, m); tri(r(k, j), r(k + 1, j + 1), r(k + 1, j), Z, m); } } };
        auto dash = [&](float a, float u, float ha, float hu, int m) { V n = rn(u); cube(rf(a, u) + n * .002f, x, unit(cross(n, x)), n, {ha, hu, .002f}, 0, m); };
        if (t == 2) { patch(-1.32f, .52f, .80f, .32f, 1, M.team2[5], .003f); patch(-1.62f, .40f, .50f, .19f, 4, M.pipeRed, .006f); patch(-.80f, .66f, .46f, .16f, 6, M.pipeRed, .006f); patch(-1.95f, .70f, .22f, .10f, 2, M.pipeRed, .006f); for (float a : {.55f, 1.30f}) { dash(a, .86f, .30f, .03f, roofPale); for (int k = 0; k < 4; k++) dash(a, .20f + .035f * k, .26f, .010f, roofSilver); } dash(.95f, .40f, .46f, .035f, M.pipeRed); }
        if (t == 1) for (float a : {-1.4f, -.35f, .70f}) dash(a, .5f, .07f, .20f, M.team2[2]);
        if (t == 0 || t > 5) for (float a : {-1.3f, 1.0f}) dash(a, .55f, .30f, .06f, B);
        // Ends: a six-sided frame over a lower panel; Force India and Williams have a solid end wall with a screen in it.
        const P2 hx[6] = {{1.56f, 2.38f}, {.53f, 2.46f}, {.28f, 1.86f}, {.45f, 1.25f}, {1.05f, 1.28f}, {1.48f, 1.72f}};
        for (float d : {-1.f, 1.f}) { const float a = d * L; auto q = [&](float l, float z) { return at(a + d * .022f, l, z); };
            if (t == 3 || t == 4) { b(std::min(a, a + d * .05f), std::max(a, a + d * .05f), .25f, 1.04f, .14f, 2.36f, roofPale, .015f); V c = at(a + d * .062f, .96f, 1.83f), r = unit(V(0, -1, 0) * d + x * -.0f); cube(c, r, unit(Z + V(0, .18f, 0)), x * d, {.25f, .23f, .02f}, .012f, M.black); cube(c + x * (d * .021f), r, unit(Z + V(0, .18f, 0)), x * d, {.225f, .205f, .001f}, 0, M.screenB); b(std::min(a, a + d * .05f), std::max(a, a + d * .05f), 1.04f, 1.30f, .14f, 1.24f, t == 3 ? A1 : roofPale, .015f); }
            else { for (int i = 0; i < 6; i++) { V p = at(a, hx[i].x, hx[i].y), r = at(a, hx[(i + 1) % 6].x, hx[(i + 1) % 6].y); const float fw = t ? .062f : .10f; bar(p, r, x, fw, .06f, edge[t], .014f); S.sphere(p, V(1, 1, 1) * (fw * .5f), edge[t], 12, 6); } quad(q(.45f, 1.24f), q(1.05f, 1.27f), q(1.13f, .46f), q(.29f, .55f), x * d, body[t]); quad(q(.45f, 1.24f) - x * (d * .04f), q(1.05f, 1.27f) - x * (d * .04f), q(1.13f, .46f) - x * (d * .04f), q(.29f, .55f) - x * (d * .04f), x * -d, M.black); quad(q(.34f, .82f) + x * (d * .003f), q(.36f, 1.0f) + x * (d * .003f), q(1.11f, .62f) + x * (d * .003f), q(1.125f, .50f) + x * (d * .003f), x * d, B); for (float z : {.60f, 1.18f}) for (float l : {.52f, 1.02f}) lathe(q(l, z), x * d, {{0, .013f}, {.006f, .013f}, {.008f, 0}}, 8, {M.steel}); } }
        // Dark closed ends. Third stand: the end away from the timing line, frames 404 to 446. Last stand: both, from frame 305.
        for (float d : {-1.f, 1.f}) { if (t != 6 && !(t == 2 && d > 0)) continue; const float z0 = t == 6 ? .34f : 1.28f, z1 = 2.38f, l0 = .60f, l1 = 1.62f, a = d * (L + .07f), c = d * (L + .096f); auto e = [&](float q, float w, float d0, float d1, float y0, float y1, int m, float rr) { b(std::min(q - w, q + w), std::max(q - w, q + w), d0, d1, y0, y1, m, rr); };
            e(a, .022f, l0 + .03f, l1 - .03f, z0 + .03f, z1 - .03f, clad, .004f); for (float l : {l0, l1 - .04f}) e(a, .03f, l, l + .04f, z0, z1, M.black, .008f); for (float z : {z0, z1 - .04f}) e(a, .03f, l0, l1, z, z + .04f, M.black, .008f);
            const int n = t == 6 ? 4 : 2; for (int i = 1; i < n; i++) e(c, .004f, l0 + .05f, l1 - .05f, z0 + (z1 - z0) * i / n - .004f, z0 + (z1 - z0) * i / n + .004f, M.black, 0); for (float l : {l0 + .02f, l1 - .02f}) for (int i = 0; i < 4; i++) lathe(at(d * (L + .10f), l, z0 + .08f + (z1 - z0 - .16f) * i / 3), x * d, {{0, .011f}, {.005f, .011f}, {.007f, 0}}, 8, {M.steel});
            for (float l : {l0 + .12f, l1 - .12f}) rod(at(d * (L - .02f), l, z1 - .2f), at(d * (L + .06f), l, z1 - .2f), .016f, M.steel, 8); }
        for (float a : {-L * .5f, 0.f, L * .5f}) { bar(at(a, .42f, .5f), at(a, .52f, 2.42f), y, .05f, .06f, body[t], .012f); bar(at(a, .52f, 2.36f), at(a, 1.58f, 2.33f), x, .04f, .05f, M.trim, .011f); } for (int i = 0; i < 4; i++) { float a = -L + .06f + i * L * .5f; quad(at(a, .40f, 1.64f), at(a + L * .5f - .08f, .40f, 1.64f), at(a + L * .5f - .08f, .50f, 2.38f), at(a, .50f, 2.38f), y * -1.f, M.glass); }
        text(TEAMS[t], A(s, D + 1.737f, .30f), x, Z, .22f, .002f, B, 4.2f);
        for (float a : {-1.28f, 1.28f}) { b(a - 1.1f, a + 1.1f, 1.02f, 1.12f, 2.375f, 2.40f, M.alu, .011f); lamp(at(a, 1.07f, 2.37f), -Z, x, 1.05f, .04f, V(1, .98f, .93f) * 13.f); }
        // Loose things on the desk, cables down the lane side, an umbrella bin, a fan and spare seats at the ends.
        for (int i = 0; i < 4; i++) { float a = -2.0f + 1.2f * i + .2f * hash(t * 7 + i, 8); if (i % 2) lathe(at(a, .84f, 1.266f), Z, {{0, .032f}, {.17f, .032f}, {.20f, .014f}, {.23f, .014f}, {.23f, 0}}, 12, {i > 2 ? M.redInk : M.blueInk}); else cube(at(a, .86f, 1.31f), x, y, Z, {.07f, .035f, .045f}, .01f, M.black); } hose(s - 2.3f, D + 1.80f, s + 2.6f, D + 2.05f, M.hose, t);
        rod(at(-L + .25f, .46f, 2.50f), at(-L + .25f, .46f, 3.25f), .008f, M.black, 6);
    }
    // Monitor housing on a bent arm from the walkway, over the pit wall. Faces up the lane.
    void wallMonitor(float s, float l, float z, float h, int cells) const {
        const V x(1, 0, 0), y(0, 1, 0); S.tube({A(s - .12f, 10.2f, .1f), A(s - .12f, 10.16f, z - .55f), A(s - .12f, 9.95f, z - .25f), A(s - .12f, l, z)}, .028f, M.black, 10); lathe(A(s - .12f, 10.2f, .1f), Z, {{0, .12f}, {.015f, .12f}, {.03f, .04f}}, 14, {M.black}); const V c = A(s, l, z); cube(c, y, Z, x, {h, h, .09f}, .02f, M.black); for (float d : {-1.f, 1.f}) { cube(c + y * (d * (h + .012f)) + x * .12f, x, Z, y, {.13f, h, .008f}, .004f, M.black); } cube(c + Z * (h + .012f) + x * .12f, x, y, Z, {.13f, h + .02f, .008f}, .004f, M.black);
        const float w = h / cells; for (int i = 0; i < cells; i++) for (int j = 0; j < cells; j++) cube(c + x * .091f + y * (w * (2 * i + 1 - cells)) + Z * (w * (2 * j + 1 - cells)), y, Z, x, {w - .018f, w - .018f, .0015f}, 0, cells == 1 || (i + j) % 3 == 0 ? M.linen : (i + j) % 3 == 1 ? M.screen : M.screenB); for (int k = 0; k < 5; k++) cube(c - x * .092f + Z * (-.5f * h + .25f * h * k), y, Z, x, {h * .7f, .012f, .002f}, 0, M.greyB);
    }
    void flightCase(float s, float l, float hs, float hl, float h, int m, int lid) const { bx(s - hs, s + hs, l - hl, l + hl, .19f, .10f + h, m, .018f); bx(s - hs - .006f, s + hs + .006f, l - hl - .006f, l + hl + .006f, .10f + h, .13f + h, lid, .012f); for (float d : {-1.f, 1.f}) { for (float e : {-1.f, 1.f}) { bx(s + d * hs - .014f, s + d * hs + .014f, l + e * hl - .014f, l + e * hl + .014f, .19f, .10f + h, M.alu, .003f); rod(A(s + d * (hs - .08f), l + e * (hl - .06f) - .02f, .145f), A(s + d * (hs - .08f), l + e * (hl - .06f) + .02f, .145f), .045f, M.rubber, 12, true); } bx(s + d * hs * .5f - .05f, s + d * hs * .5f + .05f, l + hl, l + hl + .012f, .10f + .6f * h, .16f + .6f * h, M.alu, .004f); } bx(s - hs, s + hs, l - hl - .004f, l + hl + .004f, .10f + .72f * h, .115f + .72f * h, M.alu); }
    void bag(float s, float l, float r, int m, int id) const { const int U = 16, W = 8; auto p = [&](int i, int j) { float a = TAU * i / U, b = PI * j / W, g = 1 + .10f * std::sin(3 * a + id) * std::sin(b) + .06f * std::sin(7 * a + 2 * b + id); return A(s + r * 1.35f * g * std::sin(b) * std::cos(a), l + r * .72f * g * std::sin(b) * std::sin(a), .10f + r * .55f * (1 - std::cos(b) * g)); }; auto n = [&](int i, int j) { V q = unit(cross(p(i + 1, j) - p(i + U - 1, j), p(i, std::min(j + 1, W)) - p(i, std::max(j - 1, 0)))); V o = p(i, j) - A(s, l, .10f + r * .55f); return dot(q, o) < 0 ? -q : q; }; for (int i = 0; i < U; i++) for (int j = 0; j < W; j++) { if (j == 0) S.smooth({p(i, 0), Z * -1.f}, {p(i, 1), n(i, 1)}, {p(i + 1, 1), n(i + 1, 1)}, m); else if (j == W - 1) S.smooth({p(i, j), n(i, j)}, {p(i + 1, j), n(i + 1, j)}, {p(i, W), Z}, m); else quadn(p(i, j), n(i, j), p(i + 1, j), n(i + 1, j), p(i + 1, j + 1), n(i + 1, j + 1), p(i, j + 1), n(i, j + 1), m); } std::vector<V> h; for (int k = 0; k <= 10; k++) { float a = PI * k / 10; h.push_back(A(s + r * .55f * std::cos(a), l, .10f + r * 1.02f + r * .34f * std::sin(a))); } S.tube(h, .013f, M.black, 6); }
    // Equipment on the walkway where the clip shows it (positions measured in frames 20, 167, 254, 293 and 305).
    void clutter() const {
        const V x(1, 0, 0); auto ext = [&](float s, float l) { lathe(A(s, l, .10f), Z, {{0, .075f}, {.46f, .077f}, {.55f, .045f}, {.58f, .02f}, {.64f, .022f}, {.64f, 0}}, 16, {M.pipeRed}); rod(A(s, l, .66f), A(s + .06f, l, .36f), .011f, M.hose, 6); }; auto stool = [&](float s, float l) { for (int k = 0; k < 4; k++) rod(A(s + (k & 1 ? .19f : -.19f), l + (k & 2 ? .17f : -.17f), .10f), A(s + (k & 1 ? .15f : -.15f), l + (k & 2 ? .13f : -.13f), .56f), .012f, M.black, 8); bx(s - .20f, s + .20f, l - .18f, l + .18f, .56f, .61f, M.leather, .02f); bx(s - .19f, s + .19f, l - .19f, l - .16f, .72f, 1.0f, M.leather, .013f); for (float d : {-.15f, .15f}) rod(A(s + d, l - .17f, .58f), A(s + d, l - .175f, .8f), .011f, M.black, 6); };
        wallMonitor(80.8f, 9.35f, 2.65f, .37f, 2); wallMonitor(65.9f, 9.42f, 1.95f, .20f, 1);
        flightCase(62.0f, 11.66f, .30f, .20f, .42f, M.pipeRed, roofPale); stool(72.6f, 10.5f); stool(74.0f, 10.6f); cart(82.2f, 10.95f, .1f, M.greyB, 2); bag(83.8f, 10.35f, .26f, M.black, 1); ext(85.9f, 10.3f); hose(65.2f, 10.35f, 65.7f, 11.95f, M.hose, 5); flightCase(91.5f, 10.42f, .55f, .28f, .62f, M.black, M.alu); bag(93.2f, 10.4f, .24f, M.blueInk, 7); flightCase(100.8f, 10.45f, .42f, .26f, .50f, M.greyB, roofPale); stool(108.0f, 10.5f); bag(110.2f, 10.36f, .25f, M.black, 3); flightCase(112.3f, 10.45f, .60f, .28f, .72f, M.team[1], roofPale);
        flightCase(125.4f, 10.74f, .34f, .24f, .36f, M.pipeRed, roofPale);   // silver trolley beside the second and third stands
        { const float s = 128.2f, l = 10.45f; bx(s - .72f, s + .72f, l - .30f, l + .30f, .96f, 1.0f, M.alu, .015f); bx(s - .70f, s + .70f, l - .28f, l + .28f, .30f, .33f, M.alu, .012f); for (float d : {-.68f, .68f}) for (float e : {-.26f, .26f}) { rod(A(s + d, l + e, .16f), A(s + d, l + e, .97f), .018f, M.alu, 8); rod(A(s + d, l + e - .02f, .155f), A(s + d, l + e + .02f, .155f), .055f, M.rubber, 12, true); } for (int k = 0; k < 3; k++) bx(s - .62f + .44f * k, s - .26f + .44f * k, l - .22f, l + .20f, .335f, .62f + .09f * (k % 2), k == 1 ? M.black : M.cabinet, .02f); bx(s - .5f, s - .05f, l - .2f, l + .15f, 1.0f, 1.05f, M.black, .012f); quad(A(s - .5f, l - .2f, 1.05f), A(s - .05f, l - .2f, 1.05f), A(s - .05f, l - .28f, 1.34f), A(s - .5f, l - .28f, 1.34f), unit(V(0, -1, .28f)), M.screen); quad(A(s - .5f, l - .204f, 1.05f), A(s - .05f, l - .204f, 1.05f), A(s - .05f, l - .284f, 1.34f), A(s - .5f, l - .284f, 1.34f), unit(V(0, 1, -.28f)), M.black); }
        for (float l : {10.9f, 11.35f}) { rod(A(130.4f, l, .1f), A(130.4f, l, 1.25f), .02f, M.greyB, 8, true); lathe(A(130.4f, l, .1f), Z, {{0, .15f}, {.02f, .15f}, {.035f, .03f}}, 14, {M.black}); } flightCase(143.0f, 10.42f, .55f, .26f, .85f, M.greyB, roofPale);
        bag(149.2f, 10.32f, .28f, M.black, 2); bag(150.3f, 10.34f, .25f, M.blueInk, 4); flightCase(151.6f, 10.42f, .45f, .26f, .52f, M.black, M.alu); flightCase(161.4f, 10.34f, .30f, .20f, .32f, M.blueInk, M.black); flightCase(163.2f, 10.72f, .42f, .28f, .42f, M.black, M.black);
        bx(157.9f, 158.16f, 11.84f, 12.02f, .10f, .34f, M.black, .015f); bx(157.93f, 158.13f, 11.86f, 12.00f, .34f, .46f, ledRed, .02f); for (float s : {19.5f, 56.2f}) { bx(s - .16f, s + .16f, 12.20f, 12.42f, .004f, .52f, M.hazard, .02f); bx(s - .10f, s + .10f, 12.42f, 12.426f, .24f, .44f, M.black); rod(A(s, 12.31f, .52f), A(s, 12.31f, .66f), .014f, M.black, 8, true); }
        flightCase(190.9f, 10.42f, .48f, .28f, .56f, M.black, roofPale); flightCase(192.0f, 10.40f, .34f, .24f, .34f, M.black, M.black); cart(188.6f, 11.35f, .12f, M.pipeRed, 0); bag(196.32f, 10.42f, .22f, M.black, 5); flightCase(197.15f, 10.42f, .32f, .25f, .42f, roofPale, roofPale); bx(194.6f, 194.86f, 11.86f, 12.02f, .10f, .19f, M.alu, .02f);
        // Red rails along both sides of an open section, cases between them.
        for (float l : {10.22f, 12.0f}) { for (float z : {.62f, 1.10f}) rod(A(208.7f, l, z), A(213.5f, l, z), .030f, M.pipeRed, 10, true); for (int k = 0; k < 5; k++) { rod(A(208.7f + 1.2f * k, l, .1f), A(208.7f + 1.2f * k, l, 1.10f), .026f, M.pipeRed, 10); bx(208.62f + 1.2f * k, 208.78f + 1.2f * k, l - .08f, l + .08f, .10f, .112f, M.steel); } bx(208.7f, 213.5f, l - .012f, l + .012f, .14f, .56f, M.pipeRed, .01f); } flightCase(210.3f, 10.66f, .52f, .28f, .66f, M.greyB, M.alu); flightCase(211.8f, 10.66f, .52f, .28f, .50f, roofPale, M.greyB); stool(213.0f, 10.8f);
        for (int k = 0; k < 9; k++) { float s = 217.2f + 2.35f * k + .5f * hash(k, 61); int q = int(hash(k, 62) * 4); bool taken = false; for (float o : {195.5f, 216.7f, 219.2f, 220.8f, 223.0f, 225.3f, 228.1f}) taken |= std::fabs(s - o) < .85f; if (taken) continue; if (q == 0) bag(s, 10.38f, .25f, k % 2 ? M.black : M.team[6], k); else if (q == 1) stool(s, 10.55f); else flightCase(s, 10.45f, .36f + .15f * hash(k, 63), .26f, .34f + .4f * hash(k, 64), k % 3 ? M.black : roofPale, k % 2 ? M.alu : M.greyB); }
        // Camera under a white weather cover on a post, with a slanting white arm beside it: above the wall in frames 420 to 446, which place it only to 15 m or so. Frame 293 shows a small white object here, frame 305 none from s 232 to 278.
        { const float s = 221.9f, l = 10.84f; const V y(0, 1, 0); lathe(A(s, l, .10f), Z, {{0, .24f}, {.02f, .24f}, {.05f, .05f}, {2.10f, .045f}, {2.12f, .09f}, {2.15f, .09f}, {2.15f, 0}}, 18, {M.greyB}); bx(s - .24f, s + .20f, l - .25f, l + .25f, 2.25f, 2.63f, roofPale, .06f); bx(s - .28f, s + .34f, l - .27f, l + .27f, 2.62f, 2.66f, roofPale, .015f); bx(s + .18f, s + .215f, l - .19f, l + .19f, 2.29f, 2.57f, M.black, .012f); lathe(A(s + .2f, l, 2.43f), x, {{0, .10f}, {.16f, .11f}, {.17f, .095f}, {.13f, .085f}, {.13f, 0}}, 24, {M.black}); bx(s - .3f, s - .24f, l - .12f, l + .12f, 2.32f, 2.52f, M.cabinet, .012f); for (float d : {-.17f, .17f}) rod(A(s - .05f, l + d, 2.12f), A(s - .05f, l + d, 2.26f), .02f, M.steel, 8);
          const V p = A(s, 11.73f, 2.31f), q = A(s, 11.23f, 2.84f), u = unit(cross(q - p, x)) * .055f; for (float d : {-1.f, 1.f}) for (float e : {-.055f, .055f}) rod(p + u * d + x * e, q + u * d + x * e, .012f, roofPale, 8, true); for (int i = 0; i < 6; i++) for (float e : {-.055f, .055f}) rod(mix(p, q, i / 6.f) + u * (i % 2 ? 1.f : -1.f) + x * e, mix(p, q, (i + 1) / 6.f) + u * (i % 2 ? -1.f : 1.f) + x * e, .007f, roofPale, 6); rod(A(s, 11.60f, .10f), A(s, 11.60f, 2.45f), .03f, M.greyB, 12, true); lathe(A(s, 11.60f, .10f), Z, {{0, .2f}, {.02f, .2f}, {.04f, .035f}}, 18, {M.black}); hose(s - .1f, 10.95f, s + .3f, 11.55f, M.hose, 9); }
        for (float s : {53.f, 77.2f, 106.f, 134.f, 155.f, 185.f, 206.2f, 238.f, 266.f, 298.f}) ext(s, 10.22f);
    }
    // Low metal platforms along the wall, for the crew who lean over it with the boards. Top is 0.95 m under the wall top.
    void crewStep() const {
        if (STEP_TOP < .2f) return;
        const V x(1, 0, 0); const float l0 = 10.12f, l1 = 10.75f, T = STEP_TOP;
        for (auto r : {std::pair<float, float>{182.f, 184.7f}, {203.7f, 205.7f}, {234.5f, 235.8f}, {260.5f, 263.5f}, {269.f, 271.f}, {286.f, 292.f}, {307.f, 325.f}}) {
            const int n = std::max(1, int(std::lround((r.second - r.first) / 1.9f))); const float w = (r.second - r.first) / n;
            for (int i = 0; i < n; i++) { const float a = STEP_SHIFT + r.first + w * i + .012f, c = STEP_SHIFT + r.first + w * (i + 1) - .012f;
                bx(a, c, l0, l1, T - .035f, T, M.greyB, .008f); for (int k = 0; k < 5; k++) bx(a + .03f, c - .03f, l0 + .07f + .11f * k, l0 + .10f + .11f * k, T, T + .003f, M.steel);
                bx(a, c, l1 - .012f, l1 + .006f, T - .075f, T - .002f, M.alu, .004f); for (float s : {a + .05f, c - .05f}) { for (float l : {l0 + .05f, l1 - .05f}) { rod(A(s, l, .11f), A(s, l, T - .03f), .018f, M.alu, 10); lathe(A(s, l, .10f), Z, {{0, .04f}, {.012f, .04f}, {.016f, .02f}}, 12, {M.black}); } rod(A(s, l0 + .05f, .17f), A(s, l1 - .05f, .17f), .012f, M.alu, 8); }
                rod(A(a + .05f, l1 - .05f, .17f), A(c - .05f, l1 - .05f, T - .06f), .009f, M.alu, 8); }
        }
    }
    void walkway() const {
        const V x(1, 0, 0), y(0, -1, 0);
        clutter(); crewStep();
        // Low steel fence along the lane edge, open at the stands; none from s 146 to 275, where the clip shows a bare edge.
        { std::vector<std::pair<float, float>> gap{{146.f, 278.f}, {278.f, 280.f}, {357.4f, 358.6f}}; for (float q : STAND) gap.push_back({q - 3.f, q + 3.f}); std::sort(gap.begin(), gap.end()); float a = -40; for (size_t i = 0; i <= gap.size(); i++) { float b = i < gap.size() ? gap[i].first : WE - 1.5f; if (b - a > 1.2f) railing(A(a, 12.02f, .10f), A(b, 12.02f, .10f), 1.05f, M.galv, 2.f, 2); if (i < gap.size()) a = std::max(a, gap[i].second); } }
        // Camera scaffold with the mast of the cable camera, s 28 to 34.3. Posts, platform reach and dark cladding measured in frame 20; what stands inside is authored.
        const float PS[3] = {28.f, 31.f, 34.3f}, PL[3] = {10.5f, 11.2f, 11.95f}, DECK = 4.70f;
        for (float s : PS) for (float l : PL) { rod(A(s, l, .13f), A(s, l, 6.55f), .025f, M.galv, 10, true); bx(s - .09f, s + .09f, l - .09f, l + .09f, .10f, .13f, M.steel); for (float z : {1.3f, 2.2f, 3.4f, 4.6f, 5.7f}) lathe(A(s, l, z - .04f), Z, {{0, .036f}, {.08f, .036f}}, 8, {M.steel}); }
        for (float z : {.42f, 1.3f, 2.2f, 3.4f, 4.6f, 5.7f, 6.5f}) { for (float l : PL) rod(A(28, l, z), A(34.3f, l, z), .024f, M.galv, 8, true); for (float s : PS) rod(A(s, 10.45f, z + .05f), A(s, 12.0f, z + .05f), .024f, M.galv, 8, true); }
        for (float l : {10.5f, 11.95f}) for (int i = 0; i < 4; i++) for (int k = 0; k < 2; k++) { const float za = .42f + 1.05f * i, zb = za + 1.05f; rod(A(PS[k + (i + k) % 2], l, za), A(PS[k + 1 - (i + k) % 2], l, zb), .02f, M.galv, 8); }
        for (float s : {28.f, 34.3f}) for (int i = 0; i < 3; i++) rod(A(s + .03f, i % 2 ? 10.5f : 11.95f, .42f + 1.4f * i), A(s + .03f, i % 2 ? 11.95f : 10.5f, 1.82f + 1.4f * i), .02f, M.galv, 8);
        // Platform on lattice beams: it reaches over the wall. Dark sheeting on the track half, rails, a pale beam lower down.
        for (int k = 0; k < 9; k++) bx(27.8f, 34.5f, 9.88f + .244f * k, 10.115f + .244f * k, DECK, DECK + .045f, M.timber, .011f); for (float s : PS) { for (float z : {DECK - .05f, DECK - .42f}) rod(A(s, 9.88f, z), A(s, 12.08f, z), .024f, M.alu, 8, true); for (int k = 0; k < 6; k++) rod(A(s, 9.9f + .36f * k, k % 2 ? DECK - .05f : DECK - .42f), A(s, 10.26f + .36f * k, k % 2 ? DECK - .42f : DECK - .05f), .014f, M.alu, 6); rod(A(s, 9.93f, DECK), A(s, 9.93f, 6.55f), .025f, M.galv, 10, true); rod(A(s, 9.93f, 6.5f), A(s, 10.5f, 6.5f), .024f, M.galv, 8, true); } rod(A(28, 9.93f, 6.5f), A(34.3f, 9.93f, 6.5f), .024f, M.galv, 8, true);
        for (float s : {28.02f, 34.36f}) for (int k = 0; k < 3; k++) bx(s - .012f, s + .012f, 9.93f + .425f * k, 10.34f + .425f * k, DECK + .10f, 5.80f, clad, .011f); for (int k = 0; k < 6; k++) bx(28.05f + 1.05f * k, 29.07f + 1.05f * k, 9.905f, 9.93f, DECK + .10f, 5.80f, clad, .011f); for (int k = 0; k < 4; k++) for (float z : {4.95f, 5.65f}) rod(A(34.38f, 9.95f + .41f * k, z), A(34.30f, 9.95f + .41f * k, z + .06f), .008f, M.steel, 6);
        bx(34.33f, 34.45f, 10.3f, 11.25f, 2.10f, 2.28f, roofPale, .015f); bx(34.40f, 34.44f, 11.22f, 12.0f, DECK + .06f, DECK + .24f, M.timber, .011f);
        // Two flights of steps inside, and what the crew keeps at the foot: cable drums, ballast blocks, amplifier racks.
        for (int f = 0; f < 2; f++) { const float z0 = f ? 2.3f : .12f, z1 = f ? DECK : 2.3f, a0 = f ? 29.0f : 33.6f, a1 = f ? 33.2f : 29.6f; for (float l : {11.30f, 11.86f}) rod(A(a0, l, z0), A(a1, l, z1), .028f, M.alu, 8); for (int k = 1; k < 10; k++) { const float u = k / 10.f; bx(a0 + (a1 - a0) * u - .11f, a0 + (a1 - a0) * u + .11f, 11.31f, 11.85f, z0 + (z1 - z0) * u - .012f, z0 + (z1 - z0) * u + .012f, M.alu, .008f); } } bx(28.05f, 29.6f, 10.55f, 11.9f, 2.25f, 2.29f, M.timber, .011f);
        for (int k = 0; k < 4; k++) { const float s = 33.7f - .82f * k; bx(s - .34f, s + .34f, 10.58f, 11.12f, .10f, .52f + .30f * ((k * 3) % 4) / 2, k % 2 ? M.black : M.greyB, .02f); for (int q = 0; q < 5; q++) bx(s + .34f, s + .35f, 10.63f, 11.07f, .15f + .075f * q, .19f + .075f * q, k % 2 ? M.greyB : M.black); } for (int k = 0; k < 3; k++) { const V c = A(33.95f - .9f * k, 11.58f, .42f); lathe(c - y * .17f, y, {{0, 0}, {0, .31f}, {.02f, .31f}, {.02f, .17f}, {.32f, .17f}, {.32f, .31f}, {.34f, .31f}, {.34f, 0}}, 20, {k % 2 ? M.pipeRed : M.black, k % 2 ? M.pipeRed : M.black, k % 2 ? M.pipeRed : M.black, M.hose, k % 2 ? M.pipeRed : M.black, k % 2 ? M.pipeRed : M.black, k % 2 ? M.pipeRed : M.black}); }
        // Hooded cameras on brackets out over the lane edge and on the deck.
        for (V c : {A(34.0f, 12.42f, 5.38f), A(31.4f, 12.40f, 5.36f), A(33.4f, 11.6f, 5.95f)}) { const bool out = c.z < 5.6f; if (out) { rod(V(c.x, c.y, c.z - .22f), V(c.x, c.y, DECK + .02f), .03f, M.black, 8, true); rod(V(c.x, c.y, DECK + .02f), V(c.x, c.y + .47f, DECK + .02f), .03f, M.black, 8, true); } else for (int k = 0; k < 3; k++) rod(V(c.x, c.y, c.z - .2f), V(c.x, c.y, DECK + .04f) + rot(x, Z, TAU * k / 3) * .42f, .018f, M.black, 8); cube(c, x, y, Z, {.36f, .15f, .20f}, .03f, M.black); cube(c + Z * .23f + x * .05f, x, y, Z, {.44f, .18f, .012f}, .008f, M.black); lathe(c + x * .36f, x, {{0, .09f}, {.30f, .115f}, {.30f, .098f}, {.25f, .09f}, {.25f, 0}}, 20, {M.black, M.black, M.black, M.glass}); cube(c - x * .42f + Z * .05f, x, y, Z, {.05f, .10f, .08f}, .012f, M.black); }
        { const V o = A(30.2f, 11.4f, 5.06f); const float w = .22f, H = 13.8f; for (int i : {-1, 1}) for (int j : {-1, 1}) rod(o + x * (w * i) + y * (w * j), o + x * (w * i) + y * (w * j) + Z * H, .025f, M.alu, 10, true); const int n = 30; for (int k = 0; k < n; k++) for (int f = 0; f < 4; f++) { V p[4] = {x * -w + y * -w, x * w + y * -w, x * w + y * w, x * -w + y * w}; V a = o + p[f] + Z * (H * k / n), b = o + p[(f + 1) % 4] + Z * (H * (k + 1) / n); rod(a, b, .011f, M.alu, 6); } for (float d : {-.25f, 0.f, .25f}) { std::vector<V> c; for (int i = 0; i <= 60; i++) { float t = i / 60.f; c.push_back(V(30.2f + 150 * t, o.y + d * (1 + 5 * t), 18.7f - 9.f * t * (1 - t) + 1.5f * t)); } S.tube(c, .009f, M.black, 5); } }
    }
    Pit moved(float d) const { Pit q = *this; q.dy -= d; q.F.o.y += d; return q; }
    void build() const { ground(); const Pit G = moved(IN_G), T = moved(IN_T); for (int k = 0; k < 36; k++) G.garageFront(k); for (int m = 0; m < 6; m++) T.terrace(m); piers(); stairTower(); canopy(); T.rear(); bigScreen(); endBlock(); for (int t = 0; t < 10; t++) boxMarks(t); for (int t = 0; t < STANDS; t++) stand(t); apron(); walkway(); }
};

} // namespace BHPIT

namespace bh {
// Everything above is drawn on level ground at z = 0. The straight climbs from x = 310, so the finished module is raised onto the
// track module's ground(), point by point. Long pieces are cut first, every STEP_X metres at most, or they would bridge the curve.
static void onGround(Scene& S, size_t firstTri, size_t firstLight) {
#ifdef BH_HAS_ROAD
    constexpr float LEVEL = 310, STEP_X = 6.05f; std::vector<Tri> todo, done; size_t keep = firstTri;
    auto mid = [](const Vert& a, const Vert& b) { const V n = a.n + b.n; const float l = len(n); return Vert{(a.p + b.p) * .5f, l > 1e-6f ? n / l : a.n, {(a.uv.u + b.uv.u) * .5f, (a.uv.v + b.uv.v) * .5f}}; };
    for (size_t i = firstTri; i < S.tris.size(); i++) {
        const Tri t = S.tris[i]; const float hi = std::max({t.a.p.x, t.b.p.x, t.c.p.x}), lo = std::min({t.a.p.x, t.b.p.x, t.c.p.x});
        if (hi <= LEVEL || hi - lo <= STEP_X) { S.tris[keep++] = t; continue; }
        todo.assign(1, t);
        while (!todo.empty()) {
            const Tri q = todo.back(); todo.pop_back(); const float ab = std::fabs(q.a.p.x - q.b.p.x), bc = std::fabs(q.b.p.x - q.c.p.x), ca = std::fabs(q.c.p.x - q.a.p.x), m = std::max({ab, bc, ca});
            if (m <= STEP_X || std::max({q.a.p.x, q.b.p.x, q.c.p.x}) <= LEVEL) { done.push_back(q); continue; }
            Tri u = q, v = q; if (m == ab) u.b = v.a = mid(q.a, q.b); else if (m == bc) u.c = v.b = mid(q.b, q.c); else u.a = v.c = mid(q.c, q.a);
            todo.push_back(u); todo.push_back(v);
        }
    }
    S.tris.resize(keep); S.tris.insert(S.tris.end(), done.begin(), done.end()); bh::lift(S, firstTri, firstLight);
    for (size_t i = firstLight; i < S.lights.size(); i++) { auto& q = S.lights[i]; const V n = bh::groundNormal(q.p.x, q.p.y); for (V* e : {&q.u, &q.v}) e->z -= (n.x * e->x + n.y * e->y) / n.z; }   // lamps tilt with their fittings
#else
    (void)S; (void)firstTri; (void)firstLight;
#endif
}
void pit(Scene& S) { const size_t t = S.tris.size(), l = S.lights.size(); const auto M = BHPIT::materials(S); BHPIT::Pit(S, M, BHPIT::sideShift()).build(); onGround(S, t, l); }
void pitSpots(std::vector<PitSpot>& out) {
    using namespace BHPIT; const float d = sideShift(), H = PI * .5f; auto add = [&](float s, float l, float z, float yaw, int role, int team, int sit) { V p(s, -(l + d), z);
#ifdef BH_HAS_ROAD
        p = bh::lift(p);   // the same rise as the floor they stand on
#endif
        out.push_back({p, yaw, role, team, sit}); };
    for (int t = 0; t < 10; t++) {
        if (t < STANDS) for (int i = 0; i < 4; i++) { int k = i + (i > 1 && hash(t, 4) > .5f); add(STAND[t] - 2.03f + k * .955f, 11.23f, 1.20f, H, 1, t, 1); }
        int n = 0; for (int k = 0; k < 36 && n < 7; k++) if (TEAM_OF[k] == t) { float s = bayS(k); add(s - .6f, 26.6f, 0, H + .5f * (hash(k, 1) - .5f), 0, t, 0); n++; if (n < 7) { add(s + 1.75f + .5f * hash(k, 2), 29.0f, .006f, H + 1.2f * (hash(k, 3) - .5f), 0, t, 0); n++; } }
    }
    // People standing on the walkway are placed from the clip in bh_people.cpp.
    for (int m = 0; m < 6; m++) for (int k = 0; k < 34; k++) { const int row = k % 4 == 1 ? 1 : k % 4 == 3 ? 2 : 0; float s = MODULE[m] + 1.0f + 1.22f * k + .4f * hash(m * 40 + k, 6); bool taken = hash(m * 40 + k, 5) > .92f; if (row == 2) { for (int q = 0; q < 6; q++) for (float d : {-2.1f, 1.6f}) taken |= std::fabs(s - (MODULE[m] + BAY * (q + .5f) + d)) < .75f; for (int c = 0; c < 20; c++) for (float o : {.02f, .5f}) taken |= std::fabs(s - (47.6f + 16.1f * (c + o))) < .6f; } if (taken) continue; add(s, 26.85f + .70f * row + .12f * hash(m * 40 + k, 8), 4.955f, H + .9f * (hash(m * 40 + k, 7) - .5f), 4, -1, 0); }
    for (int k = 0; k < 9; k++) add(24.2f + 1.62f * k + .4f * hash(k, 8), 26.5f + (k % 4 == 1 ? .8f : 0), 3.705f, H + .7f * (hash(k, 9) - .5f), 4, -1, 0);
    add(26.7f, 25.2f, 0, H, 2, -1, 0); add(26.7f, 23.2f, 0, H + .3f, 2, -1, 0); add(40.f, 26.f, 0, 0, 2, -1, 0);
}
}
