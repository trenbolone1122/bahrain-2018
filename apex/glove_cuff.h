// Outside of the glove's gauntlet: a soft, rounded cuff with a rolled hem. Authored shape, judged by eye against the onboard stills.
// The inside of the cuff, the wrist joint and the sleeve fit (ra, rb, WALL, CAVITY) are not touched. Metres, grip space.
#pragma once
#include <algorithm>
#include <cmath>
namespace glovecuff {
constexpr float GROW = .0007f;                        // target for the most the cloth moves out; measured on the mesh
constexpr float HEM = .0075f, LIP = .0026f;           // rounding of the hem's outer and inner edge
constexpr float TRIM = .0055f;                        // seam edging stops this far short of the hem, before the rounding starts
inline float ramp(float a, float b, float x) { float t = std::min(1.f, std::max(0.f, (x - a) / (b - a))); return t * t * (3 - 2 * t); }
inline float low(float a, float b, float k) { float h = std::max(k - std::abs(a - b), 0.f) / k; return std::min(a, b) - h * h * h * k * (1.f / 6); }
// d: cloth relief already on the glove, outward positive. t: distance from the wrist joint toward the hem. a: angle round the hand, 0 = back.
// A, B: the cuff's half thickness and half width at t. The glove's oval field runs slow on the wide sides, so the limit is scaled to be true millimetres there too.
inline float soften(float d, float t, float a, float A, float B) {
    if (t <= .018f) return d;
    const float c = std::cos(a) / A, s = std::sin(a) / B, G = GROW * A * std::sqrt((c * c / (A * A) + s * s / (B * B)) / (c * c + s * s));
    const float body = .0038f * ramp(.002f, .040f, t) * (1 - .55f * ramp(.056f, .078f, t));                      // fullest mid-cuff, easing in to the hem
    const float roll = .0011f * ramp(.070f, .0775f, t);                                                          // the turned hem stands a little proud
    const float fold = .0007f * ramp(.010f, .030f, t) * ramp(.080f, .062f, t) * std::sin(t * 150.f + 1.3f * std::sin(a + .6f)); // two broad, shallow folds
    return d + (low(d + G, body + roll + fold, .0018f) - d) * ramp(.018f, .034f, t); // starts past the fold behind the wrist, where the cuff still blends into the heel of the hand
}
} // namespace glovecuff
