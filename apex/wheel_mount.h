#pragma once
// Steering wheel mounting in cabin coordinates, shared by cockpit.cpp and the driver rig so the
// wheel, column and hands always move together. The common cabin shift is applied elsewhere.
#include "scene.h"
#include <cstdlib>

namespace wheel_mount {
// Fit to the display, rotary knobs and switches in the straight and at lock.
// The upper edge leans slightly toward the driver. Not a measured factory angle.
inline constexpr float RAKE = -5 * PI / 180;
// Trial height change in metres, read once per process: WHEEL_Z=-0.08 lowers the wheel by 80 mm. Default 0.
inline float lift() {
    static const float z = [] { const char* e = std::getenv("WHEEL_Z"); return e ? std::clamp(float(std::atof(e)), -.16f, .04f) : 0.f; }();
    return z;
}
inline V centre() { return {-1.375f, 0, .697f + lift()}; }
}
