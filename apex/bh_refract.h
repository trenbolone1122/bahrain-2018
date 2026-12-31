#pragma once
// Heat shimmer of the two longest trackside lenses, T1_LONG and T3_LONG. Opt-in: only BH_REFRACT=1 turns it on, and any other
// value or none leaves every camera ray untouched. Owner: optix_engineer.
//
// Strength is authored: 0.38 px rms on each axis, about 0.44 px as a mean distance, averaged over the picture at frames 333
// and 960. With the earlier lenses that matched the clip on the far banner, once its video noise was allowed for, and
// gave about half the clip's movement on nearer road lines. It is an angle, so it shrinks in pixels as T1_LONG zooms out.
#include "bh_camera.h"
#include <cstdlib>
#include <cstring>

namespace bh {
inline bool refractionOn() {
    static const bool on = [] { const char* v = std::getenv("BH_REFRACT"); return v && !std::strcmp(v, "1"); }();
    return on;
}
// Settings for a shot() index. Zero bend, which is off, for every other shot and for the onboard.
inline Refraction refraction(int shot) {
    Refraction r;
    if (!refractionOn() || (shot != T1_LONG && shot != T3_LONG)) return r;
    if (shot == T1_LONG) {              // the straight falls away from the camera for 470 m, then lies level
        r.bend = 6.8e-6f;
        r.along = {-1, 0, 0};
        r.typical = 550; r.farthest = 850;
        r.road[0] = {4.30f, .0091f}; r.road[1] = {0, 0};
        r.seed = 1;
    } else {                            // the road climbs towards this camera, whose eye is 6.5 m over its plane; level ground past the crest
        r.bend = 6.4e-6f;
        r.along = {.15224f, .98834f, 0};
        r.typical = 680; r.farthest = 1080;
        r.road[0] = {19.06f, .01905f}; r.road[1] = {3, 0};
        r.seed = 4;
    }
    return r;
}
}
