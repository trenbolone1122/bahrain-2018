#pragma once
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <stdexcept>

namespace bts {
// The exposure is integrated over the simulated scene time. This is a
// camera-rate ramp: there is no optical flow, image blending or frame synthesis.
inline double ease(double t) {
    t=std::clamp(t,0.,1.);
    return t*t*(3.-2.*t);
}
inline double integral(double x) {
    if(x<=0)return 0;
    if(x>=42)return x-21;
    const double t=x/42.;
    return 42.*t*t*t*(1.-.5*t);
}
// 200 dry pictures cover f0..199; 280 wet pictures cover f40..319.
// For f40..199 both are independent full 3D renders at identical instants.
inline int output(int slot) { return slot<200?slot:slot-160; }
inline double picture(int slot) {
    const double f=output(slot);
    return 1116.+f-.62*(integral(f-39.)-integral(f-245.));
}
inline double rate(int slot) {
    const double f=output(slot);
    return 1.-.62*(ease((f-39.)/42.)-ease((f-245.)/42.));
}
inline float water(int slot) { return slot>=200?1.f:0.f; }
}
