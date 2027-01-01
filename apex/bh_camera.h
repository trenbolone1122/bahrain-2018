#pragma once
// Camera and clock for the 2018 Bahrain sequence, solved from the broadcast clip.
//
// Clip frames are counted from 0 at 50 fps. Race time t is seconds after car 44 crosses the finish line to start
// lap 5 (911.931 s of race time). raceTime() is the only place where a frame becomes a time:
//     live, frames 0-305     t = (n - 167.5) / 50     car 44 on the painted finish line, +/- 1.5 frames
//     live, from frame 306   t = (n - 162) / 50       matched to the onboard on shared paint, +/- 1.5 frames
//     onboard                t = (n - 994 - e) / 50   e = 0 up to 1456, then rises smoothly by 1 at each frame the clip
//                                                     repeats (1465, 1478, 1512, 1554), so no picture is shown twice
// The two live zeros differ because about 5.5 frames of race time are missing at the cut on frame 306.
//
// World axes: origin on the finish line at the middle of the main straight, +X in the direction of travel,
// +Y to the driver's left, +Z up, metres.
#include "optix_api.h"
#include <initializer_list>

namespace bh {
constexpr int CLIP_FRAMES = 2046;        // 40.92 s
constexpr double CLIP_FPS = 50.;
constexpr double FINISH_FRAME = 167.5;   // zero of live frames 0-305 only
constexpr double LIVE_ZERO = 162;        // zero of live frames from 306
constexpr double ONBOARD_ZERO = 994;     // zero of the onboard, before the late repeats
constexpr double REPLAY_LAG = 826.5;     // onboard zero less FINISH_FRAME. Against live frames from 306 the lag is 832.
static_assert(REPLAY_LAG + FINISH_FRAME == ONBOARD_ZERO);

enum Shot { STRAIGHT, T1_LONG, T1_HIGH, T2_EXIT, T3_LONG, ONBOARD, END_CARD, SHOTS };
constexpr int SHOT_START[SHOTS + 1] = {0, 306, 492, 720, 960, 1097, 1598, CLIP_FRAMES};

// The wipe tints the picture on 1071-1113. T3_LONG is last seen on 1093, 1094-1096 are fully covered, and the onboard
// is first seen on 1097, so no frame shows both sources.
constexpr int WIPE_FIRST = 1071, WIPE_LAST = 1113, WIPE_COVER_FIRST = 1094, WIPE_COVER_LAST = 1096;
constexpr int CARD_FIRST = 1553, CARD_LAST = 1597;      // the end card slides over the onboard; last footage on 1593

inline int shot(int frame) {                            // shot in the picture; the onboard from frame 1097
    int k = 0;
    while (k < SHOTS - 1 && frame >= SHOT_START[k + 1]) k++;
    return k;
}
inline bool isReplay(int frame) { return shot(frame) >= ONBOARD; }

// replay picks the source explicitly, for the wipe. Frames may be fractional.
inline double raceTime(double frame, bool replay) {
    if (!replay) return (frame - (frame < 306 ? FINISH_FRAME : LIVE_ZERO)) / CLIP_FPS;
    double zero = ONBOARD_ZERO;
    for (double r : {1465., 1478., 1512., 1554.}) {
        double u = (frame - r + 9) / 18;
        u = u < 0 ? 0 : u > 1 ? 1 : u;
        zero += u * u * (3 - 2 * u);
    }
    return (frame - zero) / CLIP_FPS;
}
inline double raceTime(double frame) { return raceTime(frame, isReplay(int(frame))); }   // source chosen by shot()

// Camera with its pose at t - shutter/2 and t + shutter/2. `t` is normally raceTime(frame, replay); any other value
// samples the same camera move at that moment. replay = true gives the onboard (parent 1, car 44's instance, car
// axes); false gives the trackside camera of the live shot (parent -1).
Camera lens(int frame, double t, double shutter, bool replay);
Camera lens(int frame, double t, double shutter);
}
