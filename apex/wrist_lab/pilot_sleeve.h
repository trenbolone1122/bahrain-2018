#pragma once
// Race-suit sleeve surface for the pilot rig. Returns a radius only, so the caller keeps its own grid and topology.
// Standalone: no scene.h. Pure function of its inputs, continuous in all of them, 2*pi periodic in f.
//
//   d         metres from the elbow along the arm, + toward the wrist, - toward the shoulder
//   f         geometric angle round the arm, 0 = outside of the elbow (pass the angle used to place the vertex, twist included)
//   wristDir  f angle of the inside of the wrist bend; dorsal: f angle of the back of the hand at the wrist
//   twist     forearm roll between elbow and wrist, unwrapped
//   hemA/B    gauntlet inner half-sizes at the hem, through the hand and across it
//   endA/B    optional: inner half-sizes where the sleeve ends inside the gauntlet; 0 = same as the hem
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace pilotsleeve {
struct Bend { float elbow = 0, wrist = 0, wristDir = 0, dorsal = 0, twist = 0, LU = .318f, LF = .258f, hemA = .034f, hemB = .048f, endA = 0, endB = 0; };
constexpr float HEM = .086f, END = .044f, LEAD = .045f; // hem and sleeve end ahead of the wrist joint; sleeve start behind the shoulder

inline float clamp1(float a, float lo, float hi) { return std::min(hi, std::max(lo, a)); }
inline float mixf(float a, float b, float t) { return a + (b - a) * t; }
inline float ease(float a, float b, float x) { float t = clamp1((x - a) / (b - a), 0, 1); return t * t * t * (t * (t * 6 - 15) + 10); }
inline float hash3(int x, int y, int z) {
    uint32_t h = uint32_t(x) * 374761393u + uint32_t(y) * 668265263u + uint32_t(z) * 2147483647u;
    h = (h ^ (h >> 13)) * 1274126177u; return float((h ^ (h >> 16)) & 0xffffff) / 16777215.f;
}
inline float noise3(float x, float y, float z) { // 0..1
    int i = int(std::floor(x)), j = int(std::floor(y)), k = int(std::floor(z));
    auto q = [](float t) { return t * t * t * (t * (t * 6 - 15) + 10); };
    float u = q(x - i), v = q(y - j), w = q(z - k);
    auto e = [&](int a, int b) { return mixf(hash3(i, j + a, k + b), hash3(i + 1, j + a, k + b), u); };
    return mixf(mixf(e(0, 0), e(1, 0), v), mixf(e(0, 1), e(1, 1), v), w);
}
// Cloth fold: near-straight faces meeting in a crisp crest, softer trough; the face toward the hand is the steeper one.
// About +.50 on the crest, -.44 in the trough, near zero mean. Period 1 in p.
inline float fold(float p) { float s = std::sin(3.14159265f * (p + .095f * std::sin(6.2831853f * p))), q = s * s; return .57f - .5f * (std::sqrt(q + .022f) + q); }
// Narrow crease for the sleeve: the crest is rounded over about 2 mm, so it stays clean on the caller's 2 mm grid when it runs diagonally.
inline float crease(float p) { float s = std::sin(3.14159265f * (p + .055f * std::sin(6.2831853f * p))), q = s * s; return .59f - .5f * (std::sqrt(q + .060f) + q); }

// Bare forearm and upper arm under a loosely cut suit, before folds.
inline float arm(float d, const Bend& b) {
    const float s = b.LU + d;                                     // from the shoulder joint
    float up = mixf(.0590f, .0510f, ease(.02f, .17f, s));
    up = mixf(up, .0432f, ease(.15f, b.LU - .02f, s));
    float fore = mixf(.0428f, .0420f, ease(-.01f, .06f, d));      // the suit is cut close here: about cuff width all the way to the elbow
    fore = mixf(fore, .0384f, ease(.06f, b.LF - HEM - .015f, d));
    return mixf(up, fore, ease(-.05f, .05f, d));
}
inline float oval(float ang, float a, float b) { float c = std::cos(ang), s = std::sin(ang); return a * b / std::sqrt(b * b * c * c + a * a * s * s); }

inline float radius(float d, float f, const Bend& b, int side) {
    const float hem = b.LF - HEM, end = b.LF - END, back = hem - d;    // back: distance behind the hem, toward the elbow
    const float w = ease(.02f, hem - .004f, d), cloth = f - b.twist * w; // cloth: angle that travels with the fabric
    const float axis = b.dorsal - b.twist * (1 - w);                  // back of the forearm at this station

    // Section: round above the elbow, slightly oval across radius and ulna, matching the gauntlet at the hem.
    const float R = arm(d, b), flat = ease(.05f, hem - .035f, d);
    const float ea = b.endA > 0 ? b.endA : b.hemA, eb = b.endB > 0 ? b.endB : b.hemB, in = ease(hem, end, d);
    const float seat = oval(f - axis, mixf(b.hemA, ea, in), mixf(b.hemB, eb, in)) - mixf(.0012f, .0019f, in);
    const float body = oval(f - axis, R * mixf(1, .90f, flat), R * mixf(1, 1.12f, flat));
    const float seated = ease(.030f, .002f, back);                    // 1 at and inside the hem
    float r = mixf(body, seat, seated);

    // Low-frequency variation, sampled on a cylinder so it closes round the arm.
    const float cx = std::cos(cloth), sx = std::sin(cloth), ox = side > 0 ? 3.7f : 11.2f;
    const float n1 = noise3(d * 11 + ox, cx * 1.2f + 5, sx * 1.2f + 5), n2 = noise3(d * 26 + ox, cx * 2.4f + 9, sx * 2.4f + 2);
    float h = 0;

    // Elbow. Inside: creases fan out from the crook and run diagonally up the sides. Outside: cloth pulled over the joint.
    {
        const float bend = clamp1(b.elbow / 1.15f, 0, 1.4f), inner = .5f - .5f * std::cos(f), outer = 1 - inner;
        const float zone = ease(-.115f, -.012f, d) * ease(.105f, .010f, d);
        const float p = d / (.0190f * (1 + 1.1f * outer)) + 1.5f * (n1 - .5f) + .30f * std::sin(cloth + 1.9f * n2) + .25f;
        h += .0070f * bend * zone * inner * std::sqrt(inner + .02f) * (.45f + 1.1f * n2) * crease(p);
        h -= .0030f * bend * zone * inner * inner;                   // crook closes up
        h += .0042f * bend * std::exp(-d * d / .0019f) * outer * outer * outer;
    }
    // Creases behind the gauntlet. Two sets of narrow folds slant opposite ways and take turns being the stronger one, so they run
    // diagonally, stop short, and meet in sharp points with flat facets between, instead of ringing the arm.
    if (back > 0 && back < .185f) {
        const float bw = std::min(b.wrist, 1.f), press = bw * std::cos(f - b.wristDir); // + inside of the wrist bend
        const float on = ease(.003f, .016f, back), big = on * ease(.185f, .110f, back), fine = on * ease(.120f, .050f, back);
        const float run = back / (.0215f + .022f * back), lean = cloth - .7f * side;    // spacing opens from 22 to about 25 mm
        const float m = ease(.30f, .70f, noise3(d * 17 + ox, cx * 1.5f + 21, sx * 1.5f + 13)); // which set leads here
        const float p1 = run + 0.95f * std::cos(lean) + .20f * std::cos(2 * lean + 1.3f) + .65f * (n1 - .5f) - .42f;
        const float p2 = .92f * run - 1.10f * std::cos(lean + .9f) + .45f * (n2 - .5f) + .20f;
        const float grow = clamp1(1 + .80f * press, .45f, 1.7f);
        const float a = mixf(.35f, 1.f, m) * crease(p1), c = mixf(1.f, .30f, m) * crease(p2), q = a - c;
        h += big * grow * .0068f * (.75f + .5f * n1) * (.5f * (a + c + std::sqrt(q * q + .012f)) - .20f); // the higher fold wins
        h += fine * grow * .0008f * crease(1.6f * run - .7f * std::cos(lean + .4f) + .6f * n1);
        h += big * (.0018f * press - .0006f);
    }
    // Long drag folds that wind round the forearm as it rolls, and shallow ones at the shoulder.
    {
        const float turn = clamp1(std::abs(b.twist) / 1.6f, 0, 1.2f), mid = ease(.035f, .085f, d) * ease(.012f, .060f, back);
        h += (.0014f + .0026f * turn) * mid * n2 * 1.6f * fold(d / .072f + (side > 0 ? 1.f : -1.f) * cloth / 6.2831853f + .7f * n1);
        const float s = b.LU + d, sh = ease(-.01f, .05f, s) * ease(.20f, .09f, s);
        h += .0040f * sh * fold(s / .043f + .30f * std::sin(cloth + 1.1f) + 1.1f * n1);
    }
    // Loose cloth everywhere outside the gauntlet.
    h += .0036f * (n1 - .5f) + .0020f * (n2 - .5f);
    r += h * (1 - seated) * ease(-b.LU - LEAD, -b.LU + .02f, d);

    // Closed, rounded start inside the shoulder.
    const float s0 = d + b.LU + LEAD;
    if (s0 < .055f) { const float q = 1 - std::max(s0, 0.f) / .055f; r *= std::sqrt(std::max(.0004f, 1 - q * q)); }
    return r;
}
} // namespace pilotsleeve
