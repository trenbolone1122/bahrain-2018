#pragma once
// Refraction by turbulent air over warm asphalt, for very long lenses. Each camera ray is bent before it is traced, so the
// picture is never resampled and no value is added to it: light only arrives from a slightly different direction.
//
// The air is three upright sheets across the line of sight, fixed in the world. The bend of a sheet is the gradient of a sum of
// plane waves, evaluated in closed form where the ray crosses it. A sheet at distance s moves an object at distance R by the
// share 1 - s/R of its bend, and by nothing when the object stands in front of it. R is where the ray meets the road.
// No random numbers are drawn, so the sampler and split jobs are unaffected.
//
// Plain functions shared by optix_device.cu, optix_main.cpp and the CPU test.
#include <cmath>
#ifdef __CUDACC__
#define AIR_FN static __forceinline__ __host__ __device__
#else
#define AIR_FN static inline
#endif

namespace air {
constexpr int SHEETS = 3, WAVES = 16, PLANES = 2;

struct Wave { float ku, kv, bu, bv, phase; };  // radians per metre sideways and up, bend in radians, phase at this instant

struct Bend {
    int on;                             // 0 = every ray stays straight
    float along[2], side[2];            // level unit directions: down the view, and across it
    float drop[PLANES], tilt[PLANES];   // eye height over each road plane, and how fast that plane falls away
    float farthest;                     // reach of rays that never meet the road
    float dist[SHEETS];                 // ascending
    Wave wave[SHEETS][WAVES];
};

struct Shift { float side, up; };       // add to the ray direction, along Bend::side and world z

// Level distance at which the direction meets the road, at most `farthest`.
AIR_FN float reach(const Bend& b, float slope) {
    float r = b.farthest;
    for (int i = 0; i < PLANES; i++) {
        const float fall = -(slope + b.tilt[i]);
        if (fall * r > b.drop[i]) r = b.drop[i] / fall;
    }
    return r;
}

// (dx, dy, dz) need not have unit length; the result has the same scale.
AIR_FN Shift bend(const Bend& b, float dx, float dy, float dz) {
    Shift out = {0, 0};
    const float ahead = dx * b.along[0] + dy * b.along[1];
    if (!(ahead > 0)) return out;
    const float across = (dx * b.side[0] + dy * b.side[1]) / ahead, slope = dz / ahead, r = reach(b, slope);
    for (int k = 0; k < SHEETS; k++) {
        const float share = 1 - b.dist[k] / r;
        if (!(share > 0)) break;
        const float u = across * b.dist[k], v = slope * b.dist[k];
        float su = 0, sv = 0;
        for (int i = 0; i < WAVES; i++) {
            const Wave& w = b.wave[k][i];
            const float c = cosf(w.ku * u + w.kv * v + w.phase);
            su += w.bu * c;
            sv += w.bv * c;
        }
        out.side += share * su;
        out.up += share * sv;
    }
    out.side *= ahead;
    out.up *= ahead;
    return out;
}
}  // namespace air

#ifndef __CUDACC__
#include "optix_api.h"
#include <cstdint>
namespace air {
// Lays out the air for one frame: world eye in metres, t in seconds. False when the settings make no sense.
//
// Each sheet is WAVES plane waves from .16 m, twice the front element of a long lens (shorter ones would average out over it),
// to 1.28 m, with the Kolmogorov slope of ray angle, bend^2 ~ k^(1/3) per octave. Everything drifts at 2 m/s across the view and
// rises at .5 m/s; each wave also has its own .6 m/s, so the pattern changes shape as it moves. The state depends on t alone.
inline bool settle(const Refraction& r, const double eye[3], double t, Bend& b) {
    b = Bend{};
    const double flat = std::hypot(double(r.along.x), double(r.along.y));
    if (!(r.bend > 0 && r.bend < 1e-4f) || !(std::fabs(flat - 1) < 1e-3) || r.along.z != 0 || !(r.typical > 0) ||
        !(r.farthest >= r.typical && r.farthest < 1e5f) || !std::isfinite(t)) return false;
    const double pi = 3.14159265358979323846, ax = r.along.x / flat, ay = r.along.y / flat;
    b.along[0] = float(ax); b.along[1] = float(ay);
    b.side[0] = float(ay); b.side[1] = float(-ax);
    b.farthest = r.farthest;
    for (int i = 0; i < PLANES; i++) {
        b.drop[i] = float(eye[2] - r.road[i].height);
        b.tilt[i] = r.road[i].fall;
        if (!(b.drop[i] > .5f)) return false;
    }
    // Where the sheets stand, as a share of `typical`, and how strong they are: the line of sight sinks towards the road, so
    // the far air is the hottest. The strengths add up to 1 rms at `typical`.
    const double place[SHEETS] = {.25, .5, .8}, strength[SHEETS] = {.893, 1.08, 2.55};
    uint64_t state = 0x9e3779b97f4a7c15ull * (r.seed + 1ull);
    const auto roll = [&state] {        // SplitMix64, 0 to 1
        uint64_t z = (state += 0x9e3779b97f4a7c15ull);
        z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
        z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
        return double((z ^ (z >> 31)) >> 11) * 0x1p-53;
    };
    for (int k = 0; k < SHEETS; k++) {
        b.dist[k] = float(place[k] * r.typical);
        double wu[WAVES], wv[WAVES], size[WAVES], uu = 0, vv = 0;
        const double turn = roll();
        for (int i = 0; i < WAVES; i++) {
            const double length = .16 * std::pow(8., (i + roll()) / WAVES), w = 2 * pi / length;
            // Directions step by the golden ratio, so every octave has waves of all orientations.
            const double a = pi * std::fmod(turn + i * .6180339887498949, 1.);
            wu[i] = w * std::cos(a); wv[i] = w * std::sin(a);
            size[i] = std::pow(w, 1. / 6);
            uu += .5 * size[i] * size[i] * std::cos(a) * std::cos(a);
            vv += .5 * size[i] * size[i] * std::sin(a) * std::sin(a);
        }
        const double gain = r.bend * strength[k];
        for (int i = 0; i < WAVES; i++) {
            const double w = std::hypot(wu[i], wv[i]), swing = 2 * pi * roll(), du = 2 + .6 * std::cos(swing), dv = .5 + .6 * std::sin(swing);
            // World phase of the point straight ahead of the eye on this sheet, now.
            const double phase = 2 * pi * roll() + wu[i] * (eye[0] * b.side[0] + eye[1] * b.side[1] - du * t) + wv[i] * (eye[2] - dv * t);
            b.wave[k][i] = {float(wu[i]), float(wv[i]), float(gain * size[i] * wu[i] / w / std::sqrt(uu)), float(gain * size[i] * wv[i] / w / std::sqrt(vv)),
                            float(phase - 2 * pi * std::floor(phase / (2 * pi)))};
        }
    }
    b.on = 1;
    return true;
}
}  // namespace air
#endif
