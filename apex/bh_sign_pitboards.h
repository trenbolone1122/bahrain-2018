#pragma once
// Pit boards held over the pit wall, the plates and carriers fixed to it, and the folding white frames along its top. Header only, metres.
// Places and colours are measured on clip frames 296 to 305, 404, 432 and 446. Hardly any of the characters can be read there, so the
// numbers and codes are filled in here. The crew who hold the boards are in bh_people.cpp.
#include "bh_sign_kit.h"
#include "bh_barrier.h"
namespace bh { namespace sg {
static void slab(Scene& S, const Sheet& q, float w, float h, float t, int m);   // in bh_sign.cpp
struct PitInk { int orange, neon, olive, white, black, yellow, red, crimson, grey; };
static PitInk pitInks(Scene& S) {
    auto ink = [&](V c, float r = .46f) { return S.mat(c, r, 0, PLAIN, .06f); };
    return {ink({.92f, .115f, .030f}), ink({.62f, .80f, .010f}), ink({.34f, .36f, .035f}), ink({.82f, .82f, .80f}), ink({.016f, .016f, .018f}), ink({.78f, .66f, .030f}), ink({.72f, .030f, .035f}), ink({.36f, .022f, .026f}), ink({.46f, .49f, .50f})};
}
// Character centred on (x, y), cap height k.
static void glyph(Scene& S, const Sheet& q, const char* text, float x, float y, float k, int m, float lift = .0035f) {
    char id[8] = "B"; std::strncat(id, text, 6); const auto* b = bhmarks::find("TYPE", id); if (!b) return;
    const float ox = x - (b->x0 + b->x1) * .5f * k, oy = y - (b->y0 + b->y1) * .5f * k;
    for (const auto& t : bhmarks::triangles("TYPE", id, .0006f / k)) { P2 a[3]; for (int i = 0; i < 3; i++) a[i] = {ox + t[i].x * k, oy + t[i].y * k}; drape(S, q, a[0], a[1], a[2], lift, m); }
}
// Board in a thin aluminium channel, facing Turn 1; tilt turns the track side up, in degrees. Slot rails run under each row of plates.
static Sheet pitBoard(Scene& S, const Mats& M, V c, float w, float h, float tilt, int front, int back, int rows = 0, float y0 = 0, float pitch = 0) {
    const float a = tilt * PI / 180; Sheet q{c, V{0, std::cos(a), std::sin(a)}, V{0, -std::sin(a), std::cos(a)}, V{1, 0, 0}, nullptr};
    slab(S, q, w, h, .004f, back); panel(S, q, -w * .5f, -h * .5f, w * .5f, h * .5f, 0, front);
    Sheet r = q; r.r = q.r * -1.f; r.n = q.n * -1.f; r.o = q.o - q.n * .0125f; panel(S, r, -w * .5f, -h * .5f, w * .5f, h * .5f, 0, back);
    const float b = .014f;
    for (float s : {-1.f, 1.f}) {
        block(S, q.o + q.u * (s * (h * .5f + b * .5f)) - q.n * .006f, q.r, q.u, q.n, {w * .5f + b, b * .5f, .011f}, .002f, M.alu);
        block(S, q.o + q.r * (s * (w * .5f + b * .5f)) - q.n * .006f, q.r, q.u, q.n, {b * .5f, h * .5f, .011f}, .002f, M.alu);
        S.cyl(q.o + q.u * (s * h * .27f) - q.r * (w * .5f - .03f) - q.n * .045f, q.o + q.u * (s * h * .27f) + q.r * (w * .5f - .03f) - q.n * .045f, .011f, M.plastic, 12);   // grips on the back
        for (float e : {-1.f, 1.f}) S.cyl(q.o + q.u * (s * h * .27f) + q.r * (e * (w * .5f - .05f)) - q.n * .045f, q.o + q.u * (s * h * .27f) + q.r * (e * (w * .5f - .05f)) - q.n * .008f, .008f, M.plastic, 10);
    }
    for (int i = 0; i < rows; i++) block(S, q.o + q.u * (y0 - pitch * i) + q.n * .002f, q.r, q.u, q.n, {w * .5f - .012f, .004f, .003f}, .001f, front);
    return q;
}
// Folding wire carrier standing out from the wall face, with a middle bar.
static void carrier(Scene& S, const Mats& M, float x, float y0, float y1, float z0, float z1) {
    const float r = .008f, m = (z0 + z1) * .5f; const V a{x, y0, z0}, b{x, y1, z0}, c{x, y1, z1}, d{x, y0, z1};
    S.cyl(a, b, r, M.plastic, 10); S.cyl(b, c, r, M.plastic, 10); S.cyl(c, d, r, M.plastic, 10); S.cyl(d, a, r, M.plastic, 10); S.cyl({x, y0, m}, {x, y1, m}, r * .8f, M.plastic, 10);
    for (V p : {a, b, c, d}) S.sphere(p, r * 1.05f, M.plastic);
}
static void pitBoards(Scene& S, const Mats& M, const std::function<void(V, float, float)>& fPlateAt) {
    const PitInk P = pitInks(S); auto handle = [&](V a, V b) { S.cyl(a, b, .018f, M.plastic, 16); S.sphere(b, {.018f, .018f, .018f}, M.plastic, 16, 10); }; auto mid = [](float x, float y0, float y1, float z0, float z1) { return V{x, (y0 + y1) * .5f, (z0 + z1) * .5f}; };
    {   // orange board, four rows of four; the colour of every character is from frame 404
        const float w = .90f, h = 1.28f; const Sheet q = pitBoard(S, M, mid(204.3f, -9.42f, -8.52f, .48f, 1.76f), w, h, 0, P.orange, P.black, 4, .235f, .284f); handle({204.28f, -9.84f, 1.67f}, {204.28f, -9.38f, 1.67f});
        struct Cell { const char* t; int m; }; const Cell c[4][4] = {{{"3", P.white}, {"1", P.yellow}, {"6", P.black}, {"7", P.yellow}}, {{"2", P.black}, {"1", P.black}, {"8", P.yellow}, {"4", P.black}},
            {{"5", P.black}, {"1", P.black}, {"0", P.yellow}, {"9", P.neon}}, {{"6", P.white}, {"8", P.white}, {"3", P.black}, {"2", P.black}}};
        const float x[4] = {-.300f, -.055f, .120f, .300f};
        for (int j = 0; j < 4; j++) for (int i = 0; i < 4; i++) glyph(S, q, c[j][i].t, x[i], .325f - .284f * j, .155f, c[j][i].m);
        panel(S, {q.o - q.n * .013f, q.r * -1.f, q.u, q.n * -1.f, nullptr}, -w * .5f, h * .5f - .10f, w * .5f, h * .5f, .002f, P.orange); panel(S, {q.o - q.n * .013f, q.r * -1.f, q.u, q.n * -1.f, nullptr}, -w * .5f, h * .5f - .20f, w * .5f, h * .5f - .10f, .002f, P.yellow);
    }
    {   // bright yellow board; from Turn 1 the orange one hides all but its top and one edge
        const float w = .85f, h = 1.39f; const Sheet q = pitBoard(S, M, mid(197.2f, -9.60f, -8.75f, .45f, 1.84f), w, h, 0, P.neon, P.neon, 4, .20f, .29f); const Sheet r{q.o - q.n * .013f, q.r * -1.f, q.u, q.n * -1.f, nullptr};
        const char* t[4][3] = {{"1", "4", "2"}, {"0", "7", "5"}, {"3", "8", "6"}, {"9", "1", "0"}};
        for (int j = 0; j < 4; j++) for (int i = 0; i < 3; i++) { glyph(S, q, t[j][i], (i - 1) * .26f, .30f - .29f * j, .20f, P.black); glyph(S, r, t[3 - j][i], (i - 1) * .26f, .30f - .29f * j, .20f, P.black); }
    }
    for (float z : {1.462f}) for (float x : {197.155f, 197.23f}) {   // the yellow board hangs from two flat hooks over the wall top; the fence is closed here
        block(S, {x - .02f, -9.60f, z}, {1, 0, 0}, {0, 1, 0}, Z, {.012f, .25f, .004f}, .001f, M.galv); block(S, {x - .02f, -9.355f, z - .10f}, {1, 0, 0}, {0, 1, 0}, Z, {.012f, .004f, .10f}, .001f, M.galv);
    }
    {   // tall black board with yellow characters
        const float w = .57f, h = 1.53f; const Sheet q = pitBoard(S, M, mid(235, -9.40f, -8.83f, .38f, 1.91f), w, h, 0, P.black, P.black, 5, .44f, .28f); const char* t[5][2] = {{"1", "0"}, {"2", "7"}, {"5", "3"}, {"8", "4"}, {"6", "1"}};
        for (int j = 0; j < 5; j++) for (int i = 0; i < 2; i++) glyph(S, q, t[j][i], (i - .5f) * .25f, .56f - .28f * j, .19f, j % 2 ? P.neon : P.yellow);
        panel(S, q, -w * .5f, -h * .5f, -w * .5f + .035f, h * .5f, .002f, P.neon);
    }
    {   // tilted black board with white plates
        const Sheet q = pitBoard(S, M, {262, -9.21f, 1.20f}, .66f, .46f, 35, P.black, P.black); handle({261.98f, -9.84f, 1.67f}, {261.98f, -9.50f, 1.67f}); handle({261.98f, -9.50f, 1.67f}, {261.98f, -9.505f, 1.25f});
        for (int j = 0; j < 2; j++) for (int i = 0; i < 3; i++) { const float x = (i - 1) * .205f, y = (.5f - j) * .215f; panel(S, q, x - .085f, y - .09f, x + .085f, y + .09f, .002f, P.white); }
        const char* n[6] = {"1", "2", "8", "4", "0", "7"}; for (int k = 0; k < 6; k++) glyph(S, q, n[k], (k % 3 - 1) * .205f, (.5f - k / 3) * .215f, .135f, P.black);
    }
    {   // black boards with red codes, held high
        const Sheet a = pitBoard(S, M, mid(184, -9.90f, -9.02f, 1.71f, 2.50f), .76f, .60f, 15, P.black, P.black); glyph(S, a, "GRO", .03f, .02f, .235f, P.red);
        const Sheet b = pitBoard(S, M, mid(181.8f, -9.70f, -8.84f, 1.50f, 2.24f), .74f, .58f, 15, P.black, P.black); glyph(S, b, "MAG", .06f, -.02f, .205f, P.red); rhs(S, {181.76f, -9.75f, 1.45f}, {181.76f, -9.75f, 2.00f}, {1, 0, 0}, .03f, .03f, M.plastic);   // on a stub post in the wall top
    }
    {   // white board just above the wall: grey head, black numbers, red column and a bright edge
        const float w = .73f, h = .86f; const Sheet q = pitBoard(S, M, mid(312, -9.90f, -9.17f, 1.48f, 2.34f), w, h, 0, P.white, P.black, 2, .015f, .275f);
        panel(S, q, -w * .5f, .125f, w * .5f, h * .5f, .002f, P.grey); panel(S, q, .165f, -h * .5f, .315f, .125f, .002f, P.crimson); panel(S, q, .315f, -h * .5f, w * .5f, h * .5f, .0025f, P.neon);
        glyph(S, q, "12", -.03f, -.015f, .205f, P.black); glyph(S, q, "46", -.03f, -.290f, .205f, P.black); glyph(S, q, "5", -.27f, -.015f, .205f, P.red); glyph(S, q, "1", -.27f, -.290f, .205f, P.crimson);
    }
    {   // black board with bright yellow plates, two by three
        const Sheet q = pitBoard(S, M, mid(323, -10.20f, -9.65f, 2.0f, 2.60f), .46f, .52f, -14, P.black, P.black); const char* t[6] = {"8", "2", "1", "5", "3", "0"};
        for (int k = 0; k < 6; k++) { const float x = (k % 2 - .5f) * .205f, y = (1 - k / 2) * .160f; panel(S, q, x - .088f, y - .066f, x + .088f, y + .066f, .002f, P.neon); glyph(S, q, t[k], x, y, .095f, P.black); }
    }
    {   // small yellow plate low on the wall, on two hooks
        const Sheet q = pitBoard(S, M, mid(254, -9.40f, -9.03f, .43f, .76f), .37f, .33f, 0, P.olive, P.black); glyph(S, q, "VAN", 0, 0, .125f, P.black);
        for (float z : {.52f, .68f}) S.cyl({254, -9.66f, z}, {254, -9.39f, z}, .007f, M.plastic, 10);
    }
    carrier(S, M, 319, -9.65f, -9.00f, .72f, 1.14f); carrier(S, M, 284, -9.65f, -8.89f, .40f, .99f);
    for (const V p : {V{332, -9.80f, 2.61f}, V{230, -9.80f, 2.33f}, V{140, -9.80f, 2.25f}}) { fPlateAt(p, p.x > 300 ? .26f : .28f, p.x > 300 ? .26f : .46f); rhs(S, {p.x - .04f, p.y, barrierFace(p.x, -1).top}, {p.x - .04f, p.y, p.z + .1f}, V{1, 0, 0}, .035f, .035f, M.galv); }
    // White frames folded out from the wall top towards the track, one every 4.64 m. Their first and last are not known; this is the stretch seen.
    const int white = S.mat({.80f, .80f, .79f}, .45f, 0, PAINT, .08f);
    for (int n = -13; n <= 14; n++) {
        const float x0 = 126.5f + 4.46f * n, x1 = x0 + 3.80f, z = barrierFace(x0 + 1.9f, -1).top, y0 = PIT_WALL_Y + .03f, y1 = y0 + .32f; if (z < .6f || z > 1.8f) continue;
        for (float y : {y0, y1}) S.cyl({x0, y, z}, {x1, y, z}, .014f, white, 12);
        for (float x : {x0, x1}) S.cyl({x, y0, z}, {x, y1, z}, .014f, white, 12);
        for (int i = 1; i < 6; i++) S.cyl({x0 + 3.80f * i / 6, y0, z}, {x0 + 3.80f * i / 6, y1, z}, .009f, white, 10);
        for (int i = 1; i < 4; i++) S.cyl({x0, y0 + .32f * i / 4, z}, {x1, y0 + .32f * i / 4, z}, .005f, white, 8);
        for (float x : {x0 + .5f, x1 - .5f}) { S.cyl({x, y0, z - .24f}, {x, y1 - .06f, z}, .009f, white, 10); block(S, {x, PIT_WALL_Y + .008f, z - .14f}, {1, 0, 0}, {0, 1, 0}, Z, {.035f, .008f, .16f}, .002f, M.galv); }
    }
}
}}
