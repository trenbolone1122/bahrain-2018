#pragma once
// One head pose for the helmet mesh (pilot.cpp) and the driver's-eye camera (stage.h), so the lens can never drift out of the visor.
// Cabin coordinates, before CABIN_SHIFT; the height follows wheel_mount::lift(). Position fitted to the helmet outline in the
// onboard stills, good to a few centimetres. Motion under load is an estimate. Deterministic in Pose: call it at shutter open and close.
#include "scene.h"
#include "wheel_mount.h"

namespace driver_head {
// Car 44's seat was fitted separately from the rival cars. Scoped so generated
// components of two cars sharing a worker cannot accidentally use each other's fit.
inline thread_local V seatOffset{};
struct HeroSeat {
    V old;
    HeroSeat():old(seatOffset){seatOffset={0,-.009f,.036f};}
    ~HeroSeat(){seatOffset=old;}
};
inline constexpr float X = -1.840f, Z = .845f; // helmet centre at lift 0; outline fits of frame_064 and frame_007
struct Head { V o, x, y, z; V dir(V v) const { return x * v.x + y * v.y + z * v.z; } V pt(V v) const { return o + dir(v); } };
inline Head pose(const Pose& q) {
    auto cl = [](float a, float lo, float hi) { return std::min(hi, std::max(lo, a)); };
    const float gy = cl(q.ay / 45, -1.2f, 1.2f), gx = cl(q.ax / 45, -1.3f, 1.f), v = cl(q.speed / 90, 0, 1.1f), t = float(q.t), turn = 2 * PI;
    auto buzz = [&](float a, float b, float c) { return v * v * (std::sin(turn * a * t) * .5f + std::sin(turn * b * t + 1.3f) * .3f + std::sin(turn * c * t + 4.1f) * .2f); };
    const float roll = .075f * gy + .0045f * buzz(11.3f, 17.9f, 6.1f), pitch = .055f * gx + .012f + .0040f * buzz(9.1f, 14.7f, 23.3f), yaw = cl(q.steer * .085f, -.17f, .17f) + .003f * buzz(5.3f, 8.9f, 12.1f);
    auto r = [&](V p) { p = rot(p, {1.f, 0, 0}, roll); p = rot(p, {0, 1, 0}, -pitch); return rot(p, {0, 0, 1}, yaw); };
    Head f; f.x = r({1.f, 0, 0}); f.y = r({0, 1, 0}); f.z = r({0, 0, 1});
    // The driver leans into the corner with the wheel: frames 061, 062 and 063 put the crown 19 to 28 mm further inside than a centred head, and lower.
    // Nothing within 5 degrees of straight and full by 85, so small corrections on the straights do not move the head.
    const float into = cl((std::abs(q.steer) - .087f) / 1.396f, 0, 1), lean = std::copysign(into * into * (3 - 2 * into), q.steer);
    // Car 44 only (hero is 1 inside HeroSeat, 0 for every other car and for the driver's-eye camera). Fitted to the helmet's top edge and two shell
    // vents in the onboard clip, 1128 to 1548: the head sits highest at top speed, settles 13 to 20 mm by the corner and rises again under power.
    // A smooth law in speed and ax, good to about 4 mm on average; the driver's own glances are not in it. Never above the seat's rest height.
    auto ease = [&](float a, float b, float x) { x = cl((x - a) / (b - a), 0, 1); return x * x * (3 - 2 * x); };
    const float hero = seatOffset.z / .036f, brake = std::max(0.f, -gx);
    const float drop = hero * (.017f * (1 - ease(20, 90, q.speed)) * (1 - .8f * ease(0, .25f, gx)) + .007f * brake);
    // Sideways, the same clip has the head only slightly inside at turn-in and slightly outside once the wheel is past about 90 degrees.
    const float held = ease(1.2f, 1.75f, std::abs(q.steer)), sway = hero * std::copysign(.010f * ease(.087f, .75f, std::abs(q.steer)) * (1 - held) - .006f * held, q.steer);
    f.o = V{X - .009f * (gx + hero * brake), (1 - hero) * .036f * lean + sway - .010f * gy, Z - drop - (1 - hero) * .007f * lean * lean + wheel_mount::lift() + .0006f * buzz(12.7f, 19.3f, 7.7f)} + V{0, 0, -.13f} + r({0, 0, .13f}); // pivot at the base of the neck
    f.o+=seatOffset;
    return f;
}
// Lens fixed to the helmet at eye height. Measured on the mesh (build/pilot_visor.cpp): the visor opening runs from z = -.032 to .046 and nothing
// on the helmet reaches past x = .1456, so the whole helmet stays 4 mm behind the lens plane and 19 mm from the lens. The lens sits just outside
// the visor near the top of the opening, not at the eye: from z = .012 the raised arm hid half of the road at 90 degrees of wheel.
inline V lens(const Head& h) { return h.pt({.150f, 0, .040f}); }
inline V aim(const Head& h) { return h.pt({2.150f, 0, -.172f}); }
}
