#pragma once
// Solids, lettering surfaces and mark placement for bh_sign.cpp. Header only, metres.
#include "bh_track.h"
#include "bh_sign_marks.h"
#include <functional>
#include <cstring>
namespace bh { namespace sg {
const V Z{0, 0, 1};
constexpr int TONES = 8;
struct Mats {
    int galv, alu, bolt, steel, dark, black, plastic, back, rubber, concrete, white, bridge, green, crown, yellow, pirelli, dhl, gold, navy;
    int goldWear[TONES], navyWear[TONES], sheetWear[TONES], floorRed, floorInk;
    int tower, ledRolex, signGold, lampRim, lampEdge, bezel, lensOff, lampGreen, screen, ledWhite, ledYellow, ledRed, ledPirelli, ledBlue, ledOrange, ledPale, ledGrey, ledGold, dial;
};
static float hash(int i, int salt) {
    uint32_t h = uint32_t(i) * 374761393u + uint32_t(salt) * 668265263u + 0x9e3779b9u;
    h = (h ^ (h >> 13)) * 1274126177u; h ^= h >> 16;
    return float(h & 0xffffffu) / float(0x1000000);
}

// ---- Solids ------------------------------------------------------------------------------------------
static void face(Scene& S, V a, V b, V c, V d, V n, int m) {
    S.smooth({a, n, {0, 0}}, {b, n, {1, 0}}, {c, n, {1, 1}}, m);
    S.smooth({a, n, {0, 0}}, {c, n, {1, 1}}, {d, n, {0, 1}}, m);
}
// Oriented box with 45 degree chamfers; x y z are unit axes, h half extents.
static void block(Scene& S, V c, V x, V y, V z, V h, float b, int m) {
    const V ax[3] = {x, y, z};
    b = std::min({b, h.x * .9f, h.y * .9f, h.z * .9f});
    for (int i = 0; i < 3; i++) {
        int j = (i + 1) % 3, k = (i + 2) % 3;
        for (float s : {-1.f, 1.f}) {
            V o = c + ax[i] * (s * h[i]), u = ax[j] * (h[j] - b), v = ax[k] * (h[k] - b);
            face(S, o - u - v, o + u - v, o + u + v, o - u + v, ax[i] * s, m);
            if (b > 1e-5f) for (float t : {-1.f, 1.f}) {
                V p = c + ax[i] * (s * h[i]) + ax[j] * (t * (h[j] - b)), q = c + ax[i] * (s * (h[i] - b)) + ax[j] * (t * h[j]);
                face(S, p - v, q - v, q + v, p + v, unit(ax[i] * s + ax[j] * t), m);
            }
        }
    }
    if (b > 1e-5f) for (int i = 0; i < 8; i++) {
        V a = x * (i & 1 ? 1.f : -1.f), d = y * (i & 2 ? 1.f : -1.f), e = z * (i & 4 ? 1.f : -1.f);
        V o = c + a * (h.x - b) + d * (h.y - b) + e * (h.z - b), n = unit(a + d + e);
        S.smooth({o + a * b, n, {}}, {o + d * b, n, {}}, {o + e * b, n, {}}, m);
    }
}

struct Frame {      // f along the lap, l driver's left, z up; o on the road surface
    V o, f, l;
    V at(float a, float b, float c) const { return o + f * a + l * b + Z * c; }
    void box(Scene& S, float a, float b, float c, V h, int m, float bevel = .004f) const { block(S, at(a, b, c), f, l, Z, h, bevel, m); }
};

static void bolt(Scene& S, V p, V n, float r, int m) {
    S.cyl(p, p + n * (r * .25f), r * 1.7f, m, 14); S.cyl(p, p + n * (r * 1.35f), r, m, 6);
}

// Square hollow section.
static void rhs(Scene& S, V a, V b, V side, float w, float h, int m) {
    V d = unit(b - a), s = unit(side - d * dot(side, d)); block(S, (a + b) * .5f, d, s, cross(d, s), {len(b - a) * .5f, w * .5f, h * .5f}, .008f, m);
}

// Four-chord aluminium stage truss from a to b; u, v are unit cross axes, w and h chord spacing.
static void truss(Scene& S, const Mats& M, V a, V b, V u, V v, float w, float h, float chord = .025f, float brace = .0125f) {
    const V d = unit(b - a); const float L = len(b - a); const int n = std::max(2, int(std::lround(L / .52f)));
    V c[4] = {u * (-w / 2) + v * (-h / 2), u * (w / 2) + v * (-h / 2), u * (w / 2) + v * (h / 2), u * (-w / 2) + v * (h / 2)};
    for (auto& k : c) S.cyl(a + k, b + k, chord, M.alu, 20);
    for (int i = 0; i < n; i++) for (int q = 0; q < 4; q++) {
        float s0 = L * i / n + .035f, s1 = L * (i + 1) / n - .035f; const V &p = c[q], &r = c[(q + 1) % 4];
        V in = unit(r - p) * (chord * .8f); bool even = ((i + q) & 1) == 0;
        S.cyl(a + d * (even ? s0 : s1) + p + in, a + d * (even ? s1 : s0) + r - in, brace, M.alu, 12, false);
        if (i == 0 || i == n - 1) S.cyl(a + d * (i ? L - .03f : .03f) + p + in, a + d * (i ? L - .03f : .03f) + r - in, brace, M.alu, 12, false);
    }
    // Conical couplers and pins where 3 m sections join.
    for (float s = 3; s < L - .8f; s += 3) for (int q = 0; q < 4; q++) {
        V p = a + d * s + c[q];
        S.cyl(p - d * .062f, p - d * .003f, chord * 1.22f, M.alu, 20); S.cyl(p + d * .003f, p + d * .062f, chord * 1.22f, M.alu, 20);
        V x = unit(cross(d, c[q])); for (float k : {-.034f, .034f}) S.cyl(p + d * k - x * (chord * 1.55f), p + d * k + x * (chord * 1.7f), .0065f, M.bolt, 8);
    }
}
// ---- Vector lettering: outlines and triangulation live in brand_marks.h ----------------------------------
using marks::P2; using marks::Ring;
// A drawing surface: x to the reader's right, y up, both in metres from the centre. `wave` is out-of-plane relief.
struct Sheet {
    V o, r, u, n; std::function<float(float, float)> wave;
    V p(float x, float y, float lift) const { return o + r * x + u * y + n * (lift + (wave ? wave(x, y) : 0.f)); }
    V nor(float x, float y) const {
        if (!wave) return n;
        const float e = .01f; return unit(n - r * ((wave(x + e, y) - wave(x - e, y)) / (2 * e)) - u * ((wave(x, y + e) - wave(x, y - e)) / (2 * e)));
    }
    Vert v(float x, float y, float lift) const { return {p(x, y, lift), nor(x, y), {x, y}}; }
};
// Splits on edge length only, so neighbours sharing an edge always split it the same way.
static void drape(Scene& S, const Sheet& q, P2 a, P2 b, P2 c, float lift, int m, int level = 0) {
    const float lim = .11f; auto d = [](P2 s, P2 t) { return std::hypot(s.x - t.x, s.y - t.y); };
    auto mid = [](P2 s, P2 t) { return P2{(s.x + t.x) * .5f, (s.y + t.y) * .5f}; };
    bool ab = q.wave && d(a, b) > lim, bc = q.wave && d(b, c) > lim, ca = q.wave && d(c, a) > lim;
    if (level > 9 || !(ab || bc || ca)) { S.smooth(q.v(a.x, a.y, lift), q.v(b.x, b.y, lift), q.v(c.x, c.y, lift), m); return; }
    P2 x = mid(a, b), y = mid(b, c), z = mid(c, a); auto go = [&](P2 i, P2 j, P2 k) { drape(S, q, i, j, k, lift, m, level + 1); };
    if (ab && bc && ca) { go(a, x, z); go(x, b, y); go(z, y, c); go(x, y, z); }
    else if (ab && bc) { go(x, b, y); go(a, x, y); go(a, y, c); }
    else if (bc && ca) { go(y, c, z); go(b, y, z); go(b, z, a); }
    else if (ca && ab) { go(z, a, x); go(c, z, x); go(c, x, b); }
    else if (ab) { go(a, x, c); go(x, b, c); }
    else if (bc) { go(b, y, a); go(y, c, a); }
    else { go(c, z, b); go(z, a, b); }
}
static void panel(Scene& S, const Sheet& q, float x0, float y0, float x1, float y1, float lift, int m) {
    int nx = q.wave ? std::max(1, int(std::ceil((x1 - x0) / .1f))) : 1, ny = q.wave ? std::max(1, int(std::ceil((y1 - y0) / .1f))) : 1;
    for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++) {
        float a = x0 + (x1 - x0) * i / nx, b = x0 + (x1 - x0) * (i + 1) / nx, c = y0 + (y1 - y0) * j / ny, d = y0 + (y1 - y0) * (j + 1) / ny;
        Vert A = q.v(a, c, lift), B = q.v(b, c, lift), C = q.v(b, d, lift), D = q.v(a, d, lift);
        S.smooth(A, B, C, m); S.smooth(A, C, D, m);
    }
}

}}
