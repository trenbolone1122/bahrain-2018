#pragma once
#include "optix_api.h"
namespace bh {
// A fixed, asymmetric race mount, in the car's frame (not in the pilot's frame).
// Intrinsics/extrinsics fitted against the observed tyre, halo, mirror and dashboard points.
inline Camera onboard(int frame,double time,double shutter) {
    Camera lens;
    // Joint fit including the distant vanishing point along the pit-exit strip.
    lens.parent=1; lens.eye={-1.825382f,.113484f,1.119851f};
    const float pan=-.028047f,tilt=-.259092f,roll=-.005451f;
    const V d{std::cos(tilt)*std::cos(pan),std::cos(tilt)*std::sin(pan),std::sin(tilt)};
    lens.target=lens.eye+d;
    lens.up=rot(unit(cross(unit(cross(d,{0,0,1})),d)),d,roll);
    lens.vfov=.802913f;lens.k1=-.039182f;lens.k2=.000676f;
    lens.lensRadius=.00069f;lens.focus=1.55f;lens.blades=7;
    (void)frame;(void)time;(void)shutter;
    return lens;
}
}
