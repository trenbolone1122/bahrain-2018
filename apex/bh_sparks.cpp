// See bh_sparks.h. Every spark is a pure function of its burst and index, so frames can be built in any order, on any
// thread, and the live shot and the replay show the same sparks from opposite sides.
#include "bh_sparks.h"
#include "bh_motion.h"
#include "bh_camera.h"
#include "bh_track.h"
#include <stdexcept>

namespace bh {
namespace {
// One rubbing contact. a, b: first and last live frame. rate: sparks per second at the peak, in thousands. side: where the
// plank touches, +1 the driver's left. kick: height of the plume, 1 = the tallest in the clip. peak: 0..1 through the burst.
// low: share that stays on the road. Those entries are the bright drops behind 31 and its jets at replay 1240-1252.
// low = 1 marks the opening shot's pulses: one to three frames of contact, then a small cloud that stops where it was thrown.
// wide: sideways spread; the columns behind 44 and 27 into Turn 1 are narrow and upright. stay: how long they glow, 1 = the usual.
struct Burst { int car; float a, b, rate, side, kick, peak, low = .06f, wide = 1, stay = 1; };
const Burst BURSTS[] = {
    {20, 371, 391, 1.8f,  .75f, .62f, .5f}, {20, 391, 402, 32.f, .55f, 1.05f, .65f, .06f, .75f}, {20, 416, 431, 5.f, .1f, .85f, .3f, .06f, .6f}, {20, 433, 446, .8f, -.3f, .6f, .1f},
    {31, 234.6f, 236.8f, 2.6f, .1f, .6f, .5f, 1}, {31, 239.4f, 241.2f, 2.6f, .1f, .6f, .5f, 1}, {31, 244.8f, 247.f, 2.4f, .1f, .6f, .6f, 1}, {31, 249.6f, 252.6f, 5.f, .1f, .8f, .55f, 1}, {31, 255.6f, 258.6f, 5.f, .1f, .9f, .55f, 1},
    {31, 312, 326, .5f, .0f, .35f, .5f},
    {31, 354, 366, 1.3f, .1f, .16f, .6f, .02f, .5f}, {31, 359.5f, 372, 9.f, .1f, 1.05f, .38f, .03f, .85f}, {31, 358.5f, 369, 6.f, .0f, .3f, .6f, .95f, .24f, .5f}, {31, 377.5f, 384, 9.0f, .0f, .3f, .7f, .95f, .30f, .36f}, {31, 377, 383, 1.2f, .15f, .7f, .5f}, {31, 379.5f, 386, 5.6f, .15f, 1.1f, .6f, .03f, .9f},  {31, 391, 430, .15f, .1f, .4f, .3f},
    {31, 406.5f, 408.3f, 7.f, .5f, .3f, .5f, .95f, .3f, .4f}, {31, 407.4f, 409.2f, 20.f, .7f, .8f, .5f, .95f, .6f, .11f}, {31, 411.6f, 412.8f, 36.f, .5f, .3f, .5f, .95f, .35f, .12f}, {31, 412.3f, 413.4f, 4.f, .8f, .9f, .5f, .95f, 1.1f, .2f}, {31, 418.8f, 420.5f, 8.f, .5f, .3f, .5f, .95f, .35f},
     {31, 430.5f, 436.5f, 12.f, .75f, 1.25f, .45f, .06f, .6f},  {31, 455, 480, .3f, .2f, .5f, .1f},   {31, 479, 494, 5.f, -.1f, 1.3f, .65f, .06f, .3f},
    {31, 493.9f, 499.6f, 40.f, -.4f, 1.45f, .3f, .05f, .40f}, {31, 501, 507, 1.4f, -.4f, .9f, .2f}, {31, 507, 518, .55f, -.5f, .7f, .3f, .06f, .6f},
    {27, 330, 337, .3f, .1f, .4f, .4f},   {27, 357, 377, 2.8f, .7f, .55f, .45f, .25f, 1.2f},     {27, 374, 390, 3.2f, .7f, .7f, .5f, .2f, 1.1f},  {27, 390.5f, 401.5f, 8.f, .15f, .42f, .45f, .06f, .45f, .6f}, {27, 403, 408.2f, 2.5f, .5f, .6f, .5f, .95f, .35f, .3f},
    {27, 410, 434, .5f, .1f, .5f, .5f},   {27, 439, 452, 17.f, .3f, 1.f, .5f},  {27, 451, 468, 8.f, .0f, .95f, .6f}, {27, 479, 496, 6.5f, -.1f, 1.3f, .7f, .10f, .26f},
    {27, 493, 503, 3.0f, -.8f, .8f, .5f, .12f, .8f}, {27, 502, 518, 3.8f, -.35f, 1.25f, .45f, .10f, .22f}, {27, 516, 527, 1.5f, -.35f, .8f, .4f, .10f, .5f},
    {10, 372, 384, 1.5f, -.25f, .75f, .3f}, {10, 403, 413, 1.2f, -.1f, .7f, .35f},
    {44, 260.8f, 262.3f, .9f, .0f, .4f, .5f, 1}, {44, 264.8f, 266.8f, 1.7f, .0f, .5f, .5f, 1}, {44, 269.8f, 271.7f, 1.7f, .0f, .5f, .5f, 1}, {44, 274.8f, 276.7f, 3.f, .0f, .5f, .5f, 1}, {44, 278.7f, 280.4f, 3.f, .0f, .5f, .5f, 1}, {44, 287.8f, 289.3f, 1.2f, .0f, .4f, .5f, 1},
    {44, 438, 486, .45f, .1f, .5f, .4f},  {44, 482, 503, 3.6f, .0f, 1.1f, .45f, .10f, .22f}, {44, 484, 496, 22.f, .0f, 1.1f, .6f, .08f, .16f}, {44, 501, 515, 4.f, .0f, 1.f, .45f, .10f, .18f}, {44, 513, 525, 1.4f, .0f, .6f, .4f, .10f, .25f},
    // Added at the end: a burst's place in this table seeds its sparks.
    {31, 382.6f, 385.2f, 26.f, -.2f, .3f, .5f, .95f, .22f, .24f}, {31, 386, 394, 1.8f, .1f, .3f, .3f, .95f, .30f, .12f},
    {20, 398, 409, 40.f, -.4f, 1.35f, .5f, .06f, .8f}, {20, 402, 419, 42.f, .1f, 1.45f, .32f, .06f, .55f},
    {31, 436, 443, 6.f, .5f, .75f, .5f}, {31, 441, 452, 31.f, .5f, 1.3f, .34f, .06f, .7f}, {31, 456, 480, 2.4f, .3f, .7f, .3f, .3f, 1.3f},
    {27, 432, 441, 5.f, .2f, .75f, .5f}, {44, 476, 484, 7.f, .0f, .9f, .5f, .10f, .6f}, {44, 440, 456, 1.6f, -.3f, .7f, .5f, .2f, 1.f},
    {20, 371.5f, 379, 11.f, .9f, .8f, .4f, .06f, .6f}, {27, 391.5f, 402.5f, 10.f, .5f, .3f, .4f, .95f, .30f, .36f},
    // #31's first short skid. Tiny glint on 229, clear at 230, with
    // chips hanging briefly at the scrape before the stronger 235 burst.
    // Append so none of the existing contacts acquire a new random seed.
    {31,228.54f,230.24f,.94f,.12f,1.08f,.38f,1.f,.72f,.71f},
};
// Sparks from the car ahead that hit 44's own front end and burst for a single frame, seen only by the onboard camera at
// replay 1204-1205, 1208 and 1219-1220. at: where, in 44's axes. out: which way, +1 the driver's left. The air, which 44
// meets at full speed, bends them back towards the lens.
// back: spread of speeds away from the nose towards the lens. fall: how much faster those are pressed down, which bends the
// spray at 1204 past the mirror. loose: up and down scatter. pack: above 1 keeps more of them near the source.
struct Splash { float live; int count; V at; float out, fastest, up, back = 42, fall = 0, loose = 9, pack = .7f; };
const Splash SPLASHES[] = {
    {372, 260, {-.28f, .37f, .69f}, 1, 90, 2.5f, 100, 15, 6.5f, 1.4f}, {373, 16, {-.2f, .55f, .70f}, 1, 70, 2}, {376, 210, {.0f, -.86f, .72f}, -1, 62, 3},
    {387, 170, {-.20f, .45f, .68f}, 1, 70, 2.5f, 34, 6, 6, 1.7f}, {388, 44, {-.15f, .70f, .66f}, 1, 110, -.5f, 38, 0, 10, .8f},
};
const double LIFE = 1.1;
double liveTime(double f) { return raceTime(f, false); }  // live frames only; the replay shares the same t

uint32_t mixBits(uint32_t x) { x ^= x >> 16; x *= 0x7feb352du; x ^= x >> 15; x *= 0x846ca68bu; return x ^ (x >> 16); }
struct Dice {
    uint32_t s;
    float operator()() { s += 0x9e3779b9u; return (mixBits(s) >> 8) * (1.f / 16777216.f); }
    float bell() { return ((*this)() + (*this)() + (*this)() + (*this)() - 2.f) * 1.7320508f; }   // unit variance
};

// pose() sampled every 4 ms once per car, because thousands of sparks ask for it.
struct Rail {
    static constexpr double H = .004;
    double t0 = 0; std::vector<V> p; std::vector<float> yaw, v; std::vector<char> on;
    Rail(int car, double a, double b) : t0(a) {
        for (double t = a; t <= b + H; t += H) { const Pose q = pose(car, t); p.push_back(q.pos); yaw.push_back(q.yaw); v.push_back(q.speed); on.push_back(active(car, t)); }
    }
    struct At { V p, f, l; float v; bool on; };          // p.z is 0: sparks fly in heights above the road, whatever the road does
    At at(double t) const {
        const double k = std::clamp((t - t0) / H, 0., double(p.size()) - 1.001); const size_t i = size_t(k); const float u = float(k - double(i));
        const float y = yaw[i] + (yaw[i + 1] - yaw[i]) * u, c = std::cos(y), s = std::sin(y);
        const V q = mix(p[i], p[i + 1], u);
        return {{q.x, q.y, 0}, {c, s, 0}, {-s, c, 0}, v[i] + (v[i + 1] - v[i]) * u, bool(on[i])};
    }
};
const Rail& rail(int car) {
    static const std::vector<std::pair<int, Rail>> all = [] {
        std::vector<std::pair<int, Rail>> r;
        for (int c : {44, 31, 27, 10, 20}) r.emplace_back(c, Rail(c, liveTime(225), liveTime(526) + LIFE + .1));
        return r;
    }();
    for (const auto& e : all) if (e.first == car) return e.second;
    throw std::invalid_argument("bh_sparks: no rail for that car");
}

struct Spark {
    double born; float life, floorTime, tau, radius, heat; V p0, vFloor, p1, v1, drift; float ground;
    float wobble = 0, rate = 0, phase = 0; V bent;       // tumbling chips do not fly straight
    float beat = 1, duty = 1, start = 0;                 // and they flare on and off as fresh metal is exposed
    V path(float a) const {
        V p = at(a); const float f = a - floorTime; if (f <= 0 || wobble <= 0) return p;
        p += bent * (wobble * std::min(f * 40.f, 1.f) * (std::sin(rate * f + phase) + .5f * std::sin(2.7f * rate * f + 2 * phase))); p.z = std::max(p.z, ground + .004f); return p;
    }
    // Position `a` seconds after birth: under the floor at constant speed, then free flight with drag, gravity and bounces.
    V at(float a) const {
        if (a <= floorTime) return p0 + vFloor * a;
        a -= floorTime; V p = p1, v = v1;
        const V vt = drift + V(0, 0, -9.81f * tau);
        auto fly = [&](float s) { return p + vt * s + (v - vt) * (tau * (1 - std::exp(-s / tau))); };
        const float lo = ground + .004f;
        for (int hop = 0; hop < 4; hop++) {
            if (fly(a).z >= lo) return fly(a);
            float x = 0, y = a;                          // the last airborne moment before this contact
            for (int i = 0; i < 18; i++) { const float m = (x + y) * .5f; (fly(m).z >= lo ? x : y) = m; }
            const V hit = fly(x), w = vt + (v - vt) * std::exp(-x / tau);
            p = {hit.x, hit.y, lo}; v = {w.x * .72f, w.y * .72f, std::fabs(w.z) * .42f + .15f}; a -= x;
            if (a <= 0) return p;
        }
        const V q = fly(a); return {q.x, q.y, std::max(q.z, lo)};
    }
};

bool insideCar(const Rail::At& c, V p) {                 // tyres, bodywork and halo, front axle origin
    const V d = p - c.p; const float x = dot(d, c.f), y = std::fabs(dot(d, c.l));
    return x > -4.35f && x < 1.f && ((y < 1.f && d.z < .62f) || (y < .42f && d.z < .95f));
}

template <class F> void eachSpark(double t, double half, F&& use) {
    constexpr float HEAVIEST = 2.7f;
    for (size_t b = 0; b < std::size(BURSTS); b++) {
        const Burst& B = BURSTS[b]; const double t0 = liveTime(B.a), t1 = liveTime(B.b);
        if (t + half < t0 || t - half > t1 + LIFE) continue;
        const Rail& R = rail(B.car); const int n = int(B.rate * 1000 * (t1 - t0) * HEAVIEST);
        for (int i = 0; i < n; i++) {
            Dice d{mixBits(uint32_t(b * 7919 + 17)) ^ mixBits(uint32_t(i) * 2654435761u + 5u)};
            // Triangular strength through the burst, broken into scrapes: the plank skips over the bumps, so each scrape has
            // its own weight and throws its jet its own way.
            const float u = d(), w = B.peak; float q = u < w ? std::sqrt(u * w) : 1 - std::sqrt((1 - u) * (1 - w));
            const float cells = float(t1 - t0) * 85, cell = std::floor(q * cells), in = q * cells - cell; q = (cell + in * in) / cells;
            Dice g{mixBits(uint32_t(b * 131 + 7) ^ uint32_t(cell) * 73856093u)}; const float h = g(), jetSide = .42f * g.bell(), jetUp = .55f + .75f * g(), spot = .10f * g.bell();
            const bool pulse = B.low >= 1; if (d() * HEAVIEST > (pulse ? 1.5f : .25f + 2.45f * h * h)) continue;
            Spark s; s.born = t0 + (t1 - t0) * std::clamp(q, 0.f, 1.f);
            if (s.born > t + half || s.born + LIFE < t - half) continue;
            const float pick = d(), k = d(); const int kind = pick < B.low ? 2 : pick < B.low + (1 - B.low) * .34f ? 0 : 1;   // scrape, fountain, skitter
            const Rail::At c = R.at(s.born); if (!c.on) continue;
            const float V0 = std::max(c.v, 20.f), y = std::clamp(B.side * .30f + spot + .05f * d.bell(), -.48f, .48f);
            const bool fore = d() < .12f; const float x0 = pulse ? -3.75f - .3f * d() : fore ? -.55f - .5f * d() : -2.9f - .9f * d(), xe = -4.12f - .1f * d();
            const float slip = V0 * (.42f + .30f * d());       // how much slower than the car it runs under the floor
            s.floorTime = (x0 - xe) / slip; s.ground = 0;
            const float z0 = .012f + .012f * d(), ze = kind != 1 ? .010f + .03f * d() : .03f + .15f * std::sqrt(d());
            s.p0 = c.p + c.f * x0 + c.l * y + V(0, 0, z0);
            const float ye = y * 1.1f + .04f * d.bell();
            s.vFloor = c.f * (c.v - slip) + c.l * ((ye - y) / s.floorTime) + V(0, 0, (ze - z0) / s.floorTime);
            s.p1 = s.p0 + s.vFloor * s.floorTime;
            const float r = d(), e = d.bell(), l2 = d.bell(); float up, fan, keep;
            if (kind == 0) {                                   // white-hot, short-lived, dragged along the road under the car
                up = .1f + 1.6f * r * r; fan = .9f * e; keep = .30f + .55f * d(); s.life = .010f + .060f * k * k; s.tau = .10f + .1f * d();
                s.drift = c.f * (6 + 10 * d());
            } else if (kind == 1) {                            // lifted by the diffuser and the wing: keeps up with the car, spreads and slows
                up = B.kick * jetUp * (4.f + 27.f * std::pow(r, .85f)); fan = B.wide * (up * (jetSide + .42f * e) + 3.0f * l2) + .10f * B.side * up; keep = .58f + .42f * std::sqrt(d());
                s.life = B.stay * (.03f + .13f * k + .40f * std::pow(k, 9.f)); s.tau = .07f + .20f * d() * d(); s.drift = c.f * (V0 * (.10f + .55f * d())) + c.l * (2.f * d.bell()) + V(0, 0, 2.6f * d());
            } else {                                           // left behind on the road, bouncing low
                up = .4f + 4.2f * r * r; fan = (B.wide * (jetSide + 1.1f * e) + .4f * B.side) * 3.6f; keep = .05f + .36f * d();
                s.life = B.stay * (.05f + .20f * k + .30f * k * k * k * k); s.tau = .14f + .22f * d(); s.drift = c.f * (1 + 5 * d()) + c.l * (.9f * d.bell());
                if (pulse) { up = B.kick * (1 + 15 * r); fan *= .75f; keep = .02f + .22f * d(); s.tau = .04f + .06f * d(); s.life = .025f + .10f * k * k; }
            }
            s.life += s.floorTime; s.v1 = c.f * (V0 * keep) + c.l * fan + V(0, 0, up);
            const float big = d(); s.radius = .0012f + .0028f * big * big * big; s.heat = std::exp((kind == 0 || pulse ? .8f : 0.f) + .75f * d.bell());
            s.wobble = kind == 0 ? .004f : .004f + .030f * big * d(); s.rate = 90 + 260 * d(); s.phase = TAU * d(); s.bent = unit(c.l * d.bell() + V(0, 0, 1) * d.bell() + c.f * (.4f * d.bell()));
            s.beat = .008f + .030f * d(); s.duty = .30f + .75f * d(); s.start = d();
            if (pulse) { s.beat = .006f + .010f * d(); s.duty = .15f + .25f * d(); }        // the clip shows points here, not dashes
            if (s.born + s.life >= t - half) use(s, B.car);
            // A chip that bursts: two to five fragments leave from where it was, each its own way.
            if (kind == 0 || d() > .24f) continue;
            const float split = s.floorTime + (s.life - s.floorTime) * (.15f + .6f * d()); const V from = s.path(split), v = (from - s.path(split - .001f)) * 1000.f; const int parts = 2 + int(3.99f * d());
            for (int j = 0; j < parts; j++) {
                Spark f = s; f.born = s.born + split; f.floorTime = 0; f.life = (.015f + .10f * d() * d()) * B.stay; f.p0 = f.p1 = from;
                f.v1 = v * (.75f + .3f * d()) + c.l * (5.f * d.bell()) + V(0, 0, 4.5f * d.bell()) + c.f * (5.f * d.bell()); f.tau = .05f + .10f * d();
                f.radius = s.radius * (.45f + .4f * d()); f.heat = s.heat * (.6f + 1.2f * d()); f.phase = TAU * d(); f.start = d(); f.duty = 1;
                if (f.born <= t + half && f.born + f.life >= t - half) use(f, B.car);
            }
        }
    }
}

template <class F> void eachSplash(double t, double half, F&& use) {
    for (size_t b = 0; b < std::size(SPLASHES); b++) {
        const Splash& B = SPLASHES[b]; const double mid = liveTime(B.live); if (std::fabs(t - mid) > half + .04) continue;
        for (int i = 0; i < B.count; i++) {
            Dice d{mixBits(uint32_t(b * 6151 + 401)) ^ mixBits(uint32_t(i) * 2654435761u + 77u)}; Spark s;
            s.born = mid - .0085 + .0075 * d(); s.life = std::min(.0045f + .0125f * d(), float(mid + .0105 - s.born)); s.floorTime = 0;   // gone before the next frame opens
            const Rail::At c = rail(44).at(s.born); s.ground = 0; if (!c.on) continue;
            const float r = d(), w0 = d(); const bool across = d() < .1f; const float w = across ? .25f * w0 : w0, out = B.out * (6 + B.fastest * std::pow(r, B.pack)) * (across ? -.25f : 1.f);
            s.p0 = s.p1 = c.p + c.f * (B.at.x + .05f * d.bell()) + c.l * (B.at.y + .05f * d.bell()) + V(0, 0, B.at.z + .03f * d.bell()); s.vFloor = {};
            s.v1 = c.f * (c.v + 14 - B.back * w) + c.l * out + V(0, 0, B.up - B.fall * w + B.loose * d.bell());
            s.tau = .010f + .030f * d(); s.drift = c.f * (.12f * c.v) + V(0, 0, -24.f * d());     // the wash over the nose presses them down
            s.radius = .0008f + .0013f * std::pow(d(), 3.f); s.heat = std::exp(.25f + .8f * d.bell()); s.phase = TAU * d();
            if (s.born <= t + half && s.born + s.life >= t - half) use(s, 44);
        }
    }
}

struct Mapper {                                          // world, or the axes of a carrying car that moves during the shutter
    bool ride = false; Xform a, b; double t = 0, half = 1;
    V operator()(V p, double when) const {               // p.z comes in as height above the road
        p.z += bh::ground(p.x, p.y);
        if (!ride) return p;
        const double u = (when - t + half) / (2 * half); double m[12];
        for (int i = 0; i < 12; i++) m[i] = a.m[i] + (b.m[i] - a.m[i]) * u;
        const double x = p.x - m[3], y = p.y - m[7], z = p.z - m[11];      // the matrices are rotations: transpose to invert
        return {float(m[0] * x + m[4] * y + m[8] * z), float(m[1] * x + m[5] * y + m[9] * z), float(m[2] * x + m[6] * y + m[10] * z)};
    }
};

constexpr int LEVELS = 18;
constexpr float DIM = 1.6f, BRIGHT = 420.f;              // radiance of the first and last level, evenly spaced in stops
// The clip's streaks fit an exposure about 1.9 times what the onboard and Turn 1 pictures are rendered with, and the long
// trackside lens spreads each hot point over about two pixels. Both are matched here, on the sparks alone.
struct Look { float spread, gain, open; V dim, hot; };   // streak thickness, brightness, exposure factor, colour of the coolest and hottest
Look trackside(double t) {
    if (t < liveTime(306)) return {1.f, 40, 1, {1, .55f, .24f}, {1, .86f, .66f}};    // wide opening lens: fine and nearly white
    if (t < liveTime(491.5)) return {1.05f, 40, .8f, {1, .42f, .11f}, {1, .76f, .51f}};   // long lens down the straight
    return {.75f, 22, 1.9f, {1, .36f, .17f}, {1, .68f, .45f}};                         // high at Turn 1: thin pale orange streaks
}
void build(Scene& S, double t, double shutter, const Mapper& map) {
    const Look look = map.ride ? Look{1, 62, 1.9f, {.92f, .80f, 1}, {.93f, .97f, 1}} : trackside(t);
    const double half = std::max(shutter, 1e-5) * .5 * look.open;
    int mats[LEVELS]; bool made = false;
    auto draw = [&](const Spark& s, int owner) {
        const double from = std::max(t - half, s.born), to = std::min(t + half, s.born + s.life);
        if (to <= from) return;
        // A spark ends where another car sweeps through it.
        for (int other : {44, 31, 27, 20, 10}) {
            if (other == owner) continue;
            const Rail& R = rail(other); const Rail::At now = R.at(to);
            const V q = s.path(float(to - s.born)); if (std::fabs(dot(q - now.p, now.l)) > 6 || dot(q - now.p, now.f) > 6) continue;
            for (double w = s.born + s.floorTime; w <= to; w += .006) { const Rail::At c = R.at(w); if (c.on && insideCar(c, s.path(float(w - s.born)))) return; }
        }
        if (!made) {
            // Cooling metal. The two broadcast cameras see it differently: the trackside one keeps yellow-white to orange, the
            // onboard one clips to a cool white and leaves its dim ends faintly lilac.
            for (int i = 0; i < LEVELS; i++) {
                const float h = i / float(LEVELS - 1), L = DIM * std::pow(BRIGHT / DIM, h);
                const V tint = mix(look.dim, look.hot, map.ride ? std::min(1.f, 1.6f * h) : h);
                mats[i] = S.mat({.02f, .02f, .02f}, .6f, 0, PLAIN, 0, tint * L);
            }
            made = true;
        }
        // Each flare inside the exposure is its own streak, so lengths and gaps come out uneven.
        const double beat = s.beat, first = std::floor((from - s.born) / beat - s.start - 1); const double span = beat * std::min(s.duty, 1.f);
        for (double n = first; ; n += 1) {
            double a = s.born + (n + s.start) * beat, b = a + span; if (s.duty >= 1) { a = from; b = to; }
            if (a >= to) break;
            a = std::max(a, from); b = std::min(b, to);
            if (b - a > 1e-5) {
                Dice z{mixBits(uint32_t(int(n)) * 2654435761u ^ uint32_t(s.phase * 1e6f))}; const float flare = .5f + 1.1f * z();
                const float age = float((a + b) * .5 - s.born) / s.life, heat = s.heat * flare * std::pow(std::clamp(1 - age, 0.f, 1.f), .8f);
                const int K = map.ride && owner != 20 ? 4 : 2; V p[5];
                const float lowest = s.ground + s.radius * 1.15f * look.spread;
                for (int i = 0; i <= K; i++) { const double w = a + (b - a) * i / K; V q = s.path(float(w - s.born)); q.z = std::max(q.z, lowest); p[i] = map(q, w); }
                float way = 0; for (int i = 0; i < K; i++) way += len(p[i + 1] - p[i]);
                // Chips passing within a few metres of the onboard lens would draw as thick beams; the clip shows fine lines there.
                const float close = map.ride ? std::clamp(len((p[0] + p[K]) * .5f - V(-1.6f, 0, 1.f)) / 5.f, .3f, 1.f) : look.spread;
                const float r = s.radius * std::clamp(.75f + .12f * heat, .75f, 1.15f) * close;
                V dir = p[K] - p[0]; dir = len(dir) > 1e-6f ? unit(dir) : V(0, 0, 1);
                if (way < 3 * r) { const V m = (p[0] + p[K]) * .5f; for (int i = 0; i <= K; i++) p[i] = m + dir * (3 * r * (i / float(K) - .5f)); way = 3 * r; }
                // A fast streak spreads the same light over a longer line.
                const float lit = look.gain * heat * std::clamp(std::pow(.12f / (way + .03f), .45f), .45f, 1.6f);
                const int m = mats[std::clamp(int(std::log(std::max(lit, DIM) / DIM) / std::log(BRIGHT / DIM) * (LEVELS - 1) + .5f), 0, LEVELS - 1)];
                static const float five[5] = {.30f, .80f, 1.f, .85f, .45f}, three[5] = {.38f, 1.f, .50f};
                const float* shape = K == 4 ? five : three;
                V ring[5][4];
                for (int i = 0; i <= K; i++) {
                    V along = p[std::min(i + 1, K)] - p[std::max(i - 1, 0)]; along = len(along) > 1e-6f ? unit(along) : dir;
                    const V side = unit(cross(along, std::fabs(dir.z) < .9f ? V(0, 0, 1) : V(1, 0, 0))), top = cross(side, along);
                    for (int j = 0; j < 4; j++) ring[i][j] = p[i] + (j == 0 ? side : j == 1 ? top : j == 2 ? -side : -top) * (r * shape[i]);
                }
                for (int i = 0; i < K; i++) for (int j = 0; j < 4; j++) {
                    const V A = ring[i][j], B = ring[i][(j + 1) % 4], C = ring[i + 1][(j + 1) % 4], D = ring[i + 1][j];
                    S.tri(A, B, C, m); S.tri(D, A, C, m);     // no shared first corner: the renderer cannot take the pair for a light
                }
            }
            if (s.duty >= 1) break;
        }
    };
    eachSpark(t, half, draw); if (map.ride) eachSplash(t, half, draw);
}
}

void sparks(Scene& s, double t, double shutter) { build(s, t, shutter, Mapper{}); }
void sparksRiding(Scene& s, double t, double shutter, const Xform& open, const Xform& close) {
    Mapper m; m.ride = true; m.a = open; m.b = close; m.t = t; m.half = std::max(shutter, 1e-5) * .5; build(s, t, shutter, m);
}
int sparkCount(double t) { int n = 0; eachSpark(t, 0, [&](const Spark&, int) { n++; }); return n; }
}
