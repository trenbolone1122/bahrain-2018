// Trackside cameras solved from the clip; the onboard comes from bh_onboard.h. Owner: reference_renderer.
#include "bh_camera.h"
#include "bh_camera_data.h"
#include "bh_onboard.h"
#include "bh_track.h"
#include <algorithm>
#include <cmath>
namespace bh {
namespace {
struct Pose { float v[7]; };
// Solved rows are at whole frames. Between them a Catmull-Rom curve, past a cut a straight line.
Pose pose(int k, double f) {
    const int a = SHOT_START[k], b = SHOT_START[k + 1] - 1;
    auto row = [&](int n, int j) {
        if (n < a) return detail::LENS[a][j] + (n - a) * (detail::LENS[a + 1][j] - detail::LENS[a][j]);
        if (n > b) return detail::LENS[b][j] + (n - b) * (detail::LENS[b][j] - detail::LENS[b - 1][j]);
        return detail::LENS[n][j];
    };
    f = std::clamp(f, a - 2., b + 2.);
    const int i = int(std::floor(f));
    const float u = float(f - i);
    Pose q;
    for (int j = 0; j < 7; j++) {
        const float p0 = row(i - 1, j), p1 = row(i, j), p2 = row(i + 1, j), p3 = row(i + 2, j);
        q.v[j] = p1 + .5f * u * (p2 - p0 + u * (2 * p0 - 5 * p1 + 4 * p2 - p3 + u * (3 * (p1 - p2) + p3 - p0)));
    }
    return q;
}
V aim(const Pose& q) {
    const float c = std::cos(q.v[4]);
    return {c * std::cos(q.v[3]), c * std::sin(q.v[3]), std::sin(q.v[4])};
}
}
Camera lens(int frame, double t, double shutter, bool replay) {
    if (replay) return onboard(frame, t, shutter);
    const int k = std::min(shot(frame), int(T3_LONG));
    const double f = t * CLIP_FPS + (k == STRAIGHT ? FINISH_FRAME : LIVE_ZERO), h = shutter * CLIP_FPS / 2;
    const Pose m = pose(k, f), o = pose(k, f - h), c = pose(k, f + h);
    const V d = aim(m);
    // Focus on the road at the middle of the picture, a little above the ground.
    float far = 1500;
    for (float s = 10; s < 1500; s += 1) {
        const V p{m.v[0] + d.x * s, m.v[1] + d.y * s, m.v[2] + d.z * s};
        if (p.z < ground(p.x, p.y) + .5f) { far = s; break; }
    }
    // The two long lenses focus on car 44, a straight-line fit to its distance: the middle of the picture falls well
    // short of the cars into turn 1 and passes over the crest at turn 3.
    if (k == T1_LONG) far = 569 - 1.811f * float(f - 306);
    if (k == T3_LONG) far = 669 - 1.2985f * float(f - 962);
    Camera q;
    q.parent = -1;
    q.moving = shutter > 0;
    q.eye = {o.v[0], o.v[1], o.v[2]};
    q.eyeClose = {c.v[0], c.v[1], c.v[2]};
    const V a = aim(o), b = aim(c);
    q.target = {q.eye.x + a.x * far, q.eye.y + a.y * far, q.eye.z + a.z * far};
    q.targetClose = {q.eyeClose.x + b.x * far, q.eyeClose.y + b.y * far, q.eyeClose.z + b.z * far};
    const float sp = std::sin(m.v[3]), cp = std::cos(m.v[3]), sr = std::sin(m.v[5]), cr = std::cos(m.v[5]);
    const V u{-d.z * cp, -d.z * sp, std::cos(m.v[4])};      // upright in the picture
    q.up = {cr * u.x - sr * sp, cr * u.y + sr * cp, cr * u.z};
    q.vfov = 2 * std::atan(540 / m.v[6]);
    // 9.6 mm wide sensor at f/4, an assumption: gives the slight softness of the far background.
    q.lensRadius = m.v[6] / 1920 * .0096f / 8;
    q.focus = far;
    q.blades = 9;
    return q;
}
Camera lens(int frame, double t, double shutter) { return lens(frame, t, shutter, isReplay(frame)); }
}
