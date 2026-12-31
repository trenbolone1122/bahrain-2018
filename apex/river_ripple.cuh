#pragma once
// River ripples: moving water normals for the WATER finish. Included by shading.cuh inside namespace sh, after
// resolved() and gnoise(). No other file should copy it.
//
// All waves, from 4.2 m of old wash down to 4 cm ripples, are normals evaluated at the hit point. Waves the footprint
// cannot show are returned as slope variance, so the water has the same steepness at every distance. The pattern is
// fixed to world coordinates and moves only with film time, so camera motion cannot drag it.
//
// Measured or physical
//   Wind 1.1 m/s from 160 degrees (session weather feed). Every wave moves at the speed gravity and surface tension
//   give it in deep fresh water. Surface drift is 3 percent of the wind. Assume no tide.
// Authored
//   The share of steepness per wavelength (weighted to 0.2-0.6 m, since such a light wind raises few finer ripples), the
//   individual waves, the wash, gust lanes, silt tint and the glow response. Overall steepness
//   follows a sea-surface fit (Cox and Munk), which nobody has measured on this water.

constexpr int kWaves = 44;
constexpr float kWaveShare = 0.85f;                      // of the slope variance; the rest is finer than 4 cm
constexpr float kWindX = -0.34215f, kWindY = 0.93965f;   // unit direction the wind blows towards
constexpr float kDrift = 0.033f;                         // m/s, surface drift with the wind
constexpr float kGustSpeed = 0.8f;                       // m/s, speed of the gust patches across the water

// c: world metres. zone: x = wind exposure 0..1, y = silt 0..1. foot: ray footprint across the view, metres.
// view: horizontal unit view direction. stretch: footprint length along the view / foot. t: film lap time, seconds.
// variance: slope variance (sx^2 + sy^2) of fully exposed water. Adds to the height gradient (gx, gy).
// Returns the slope variance that is not in the gradient.
SH_FN float waterRipple(F2 c, F2 zone, float foot, F2 view, float stretch, float t, float variance, float& gx, float& gy) {
    // cycles per metre in x and y, phase in turns, cycles per second, share of the slope variance
    static constexpr float w[kWaves][5] = {
        {-0.20204f, 0.16240f, 0.4392f, 0.6362f, 0.01000f}, {0.10055f, -0.27872f, 0.0950f, 0.6802f, 0.01000f}, {-0.03416f, 0.31979f, 0.9950f, 0.7086f, 0.01000f},
        {-0.01747f, -0.40155f, 0.7710f, 0.7922f, 0.01000f}, {0.19173f, 0.40062f, 0.6797f, 0.8327f, 0.01000f}, {0.28067f, 0.39588f, 0.6373f, 0.8705f, 0.01000f},
        {0.03618f, 0.56596f, 0.8634f, 0.9410f, 0.01000f}, {-0.43010f, 0.51326f, 0.1071f, 1.0226f, 0.01875f}, {-0.52833f, 0.55260f, 0.7394f, 1.0926f, 0.01875f},
        {0.11677f, 0.85951f, 0.9697f, 1.1639f, 0.01875f}, {-0.45375f, 0.80809f, 0.8990f, 1.2031f, 0.01875f}, {-0.02076f, 1.11759f, 0.3908f, 1.3213f, 0.01875f},
        {0.64269f, -1.09651f, 0.2788f, 1.4090f, 0.01875f}, {-0.47233f, 1.29152f, 0.7131f, 1.4657f, 0.01875f}, {-0.79059f, 1.42075f, 0.8173f, 1.5939f, 0.01875f},
        {-1.14374f, 1.21374f, 0.7692f, 1.6143f, 0.03717f}, {-1.12853f, 1.46543f, 0.7118f, 1.7002f, 0.03548f}, {-1.80229f, 0.92837f, 0.1653f, 1.7802f, 0.03404f},
        {-0.86278f, 2.00178f, 0.6817f, 1.8461f, 0.03295f}, {-2.45772f, 0.59038f, 0.1048f, 1.9884f, 0.03083f}, {-1.74821f, 2.08476f, 0.2102f, 2.0633f, 0.02982f},
        {-1.08576f, 2.68294f, 0.8928f, 2.1284f, 0.02900f}, {-0.14479f, 3.17238f, 0.4776f, 2.2300f, 0.02782f}, {-0.65902f, 3.62794f, 0.4714f, 2.4042f, 0.02601f},
        {-1.01235f, 3.83469f, 0.7871f, 2.4942f, 0.02517f}, {-2.27873f, 3.75622f, 0.1608f, 2.6264f, 0.02404f}, {-3.06544f, 3.72138f, 0.3309f, 2.7530f, 0.02305f},
        {-5.08311f, 1.79941f, 0.7263f, 2.9139f, 0.02192f}, {1.10094f, 5.58150f, 0.0716f, 2.9944f, 0.02140f}, {-6.46055f, 0.98239f, 0.0832f, 3.2141f, 0.02010f},
        {-3.51295f, 5.79521f, 0.5728f, 3.2746f, 0.01978f}, {-3.47386f, 6.56056f, 0.8987f, 3.4318f, 0.01898f}, {1.01481f, 8.38668f, 0.7342f, 3.6695f, 0.01791f},
        {-2.08507f, 8.92533f, 0.7804f, 3.8292f, 0.01727f}, {1.31561f, 10.04335f, 0.8497f, 4.0361f, 0.01651f}, {-9.62971f, 5.19148f, 0.6496f, 4.2047f, 0.01594f},
        {-12.30924f, -0.48080f, 0.5601f, 4.4820f, 0.01511f}, {5.14757f, 12.36497f, 0.5759f, 4.6916f, 0.01456f}, {-3.77497f, 14.65583f, 0.8150f, 5.0214f, 0.01378f},
        {-6.56115f, 14.97963f, 0.0206f, 5.2472f, 0.01331f}, {-4.91449f, 17.28243f, 0.2954f, 5.5413f, 0.01275f}, {-3.33536f, 19.50408f, 0.5229f, 5.8684f, 0.01221f},
        {-1.13947f, 21.72074f, 0.6964f, 6.2182f, 0.01170f}, {-17.82034f, 14.74167f, 0.4993f, 6.4628f, 0.01138f}};
    // Everything rides on the slow surface drift. The offset keeps phases small enough for single precision.
    F2 p(c.x + 1050.f - kDrift * kWindX * t, c.y + 420.f - kDrift * kWindY * t);
    // Bend the wave trains so crests stay short.
    F2 q(p.x + 0.27f * gnoise(p * (1.f / 3.1f), 301u).x + 1.3f * gnoise(p * (1.f / 17.f), 304u).x,
         p.y + 0.27f * gnoise(p * (1.f / 3.1f), 302u).x + 1.3f * gnoise(p * (1.f / 17.f), 305u).x);
    // Gusts darken and calm the water in lanes along the wind. They change wave height only, never wave position.
    float along = p.x * kWindX + p.y * kWindY - kGustSpeed * t, across = p.y * kWindX - p.x * kWindY;
    float lane = gnoise(F2(along * (1.f / 62.f), across * (1.f / 15.f)), 306u).x, puff = gnoise(F2(along * (1.f / 13.f), across * (1.f / 6.f)), 307u).x;
    float gust = clampf(0.965f + 1.05f * lane + 0.55f * puff, 0.30f, 1.70f) * lerpf(0.30f, 1.f, sat(zone.x));
    float hidden = (1.f - kWaveShare) * gust * gust, sx = 0.f, sy = 0.f;
    for (int i = 0; i < kWaves; ++i) {
        float inv = 1.f / sqrtf(w[i][0] * w[i][0] + w[i][1] * w[i][1]), kx = w[i][0] * inv, ky = w[i][1] * inv;
        float d = kx * view.x + ky * view.y, f = foot * sqrtf(1.f + (stretch * stretch - 1.f) * d * d), v = resolved(f, inv);
        float a = inv > 1.6f ? 0.5f + 0.5f * gust : gust;  // wash outlives the wind that hides it
        hidden += w[i][4] * a * a * (1.f - v * v);
        if (v <= 0.f) continue;
        float turn = w[i][0] * q.x + w[i][1] * q.y + w[i][2] - w[i][3] * t; turn -= floorf(turn);
        float s = v * a * sqrtf(2.f * w[i][4]) * cosf(6.2831853f * turn);
        sx += s * kx; sy += s * ky;
    }
    float k = sqrtf(fmax2(variance, 0.f)); gx += k * sx; gy += k * sy;
    return variance * hidden;
}

// Silt tint of the water body, multiplies color and emit. Clearer water is darker and bluer.
SH_FN F3 waterTint(F2 zone) {
    float s = sat(zone.y), g = 0.62f + 0.95f * s;
    return F3(g * (0.92f + 0.18f * s), g, g * (1.06f - 0.18f * s));
}

// How much of the city's light a tilted facet returns, multiplies emit. Pass the gradient from waterRipple(). Authored:
// the light comes mostly from the towers to the south-west. It averages to 1, so the overall colour does not change.
SH_FN float waterFacing(float gx, float gy) { return clampf(1.f + 3.f * (0.55f * gx + 0.835f * gy), 0.4f, 1.6f); }
