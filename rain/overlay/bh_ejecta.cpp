// Water the tyres throw up in the wet onboard shot: jets, sheets and beads big enough to see one by one.
//
// Authored reconstruction. The race was dry, so nothing here is read from footage. Car paths, speeds and the camera are the
// ones the renderer uses. Launch speeds follow a rolling tyre, flight follows drag, gravity and the car's wake. The amounts,
// sizes and wake strength are authored.
//
// Every drop has a fixed birth time and seed, and is flown from there in fixed steps. A frame only chooses when to look, so
// drops carry on from picture to picture at any playback speed, and the result does not depend on the number of threads.
#include "bh_ejecta.h"
#include "bh_light.h"
#include "bh_motion.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <stdexcept>
#include <thread>

namespace bh {
namespace {
constexpr double STEP = .004, LIFE = .25;                 // flight step and longest life looked at, seconds
constexpr float R = .335f, REAR = -3.725f;                // tyre radius, rear axle from the front one
constexpr int LOOKS = 4;                                  // pieces per streak, so it bends with the path and the camera
constexpr float MOST = .68f;                              // densest the water gets, so some of the scene always shows
constexpr float TINT[3] = {.935f, 1.f, 1.065f};

uint32_t mixBits(uint32_t x) { x ^= x >> 16; x *= 0x7feb352du; x ^= x >> 15; x *= 0x846ca68bu; return x ^ (x >> 16); }
uint32_t join(uint32_t a, uint32_t b) { return mixBits(a * 0x9e3779b9u ^ (b + 0x7f4a7c15u)); }
float unitOf(uint32_t x) { return (x >> 8) * (1.f / 16777216.f); }
struct Dice {
    uint32_t s;
    float operator()() { s += 0x9e3779b9u; return unitOf(mixBits(s)); }
    float bell() { return ((*this)() + (*this)() + (*this)() + (*this)() - 2.f) * 1.7320508f; }
};
float smooth(float a, float b, float x) { x = std::clamp((x - a) / (b - a), 0.f, 1.f); return x * x * (3 - 2 * x); }
float field(uint32_t salt, float x, double y) {           // smooth 2D value noise, 0..1
    const float fx = std::floor(x); const double fy = std::floor(y); const int i = int(fx), j = int(fy);
    float u = x - fx, v = float(y - fy); u = u * u * (3 - 2 * u); v = v * v * (3 - 2 * v);
    auto c = [&](int a, int b) { return unitOf(join(join(salt, uint32_t(a)), uint32_t(b))); };
    return (c(i, j) * (1 - u) + c(i + 1, j) * u) * (1 - v) + (c(i, j + 1) * (1 - u) + c(i + 1, j + 1) * u) * v;
}
float erfOf(float x) {
    const float a = std::fabs(x), q = 1 + a * (.278393f + a * (.230389f + a * (.000972f + a * .078108f))), k = 1 / (q * q * q * q);
    return x < 0 ? k - 1 : 1 - k;
}

template <class F> void share(int n, F&& f) {             // f(i) for every i, on BH_THREADS threads
    static const int threads = [] { const char* v = std::getenv("BH_THREADS"); return std::clamp(v ? std::atoi(v) : 10, 1, 64); }();
    std::atomic<int> next{0}; auto run = [&] { for (int i; (i = next.fetch_add(1)) < n;) f(i); };
    std::vector<std::thread> pool; for (int k = 1; k < std::min(threads, n); k++) pool.emplace_back(run);
    run(); for (auto& p : pool) p.join();
}

struct Spot { V p; float c = 1, s = 0, v = 0; };          // a car: front axle on the road, heading, speed
struct Path {                                             // one car over the last moments, on a fixed clock
    long first; std::vector<Spot> at;
    Path(int car, double t0, double t1, V origin) : first(long(std::floor(t0 / STEP)) - 1) {
        for (long i = first; i * STEP < t1 + 3 * STEP; i++) { const Pose q = pose(car, i * STEP); at.push_back({q.pos - origin, std::cos(q.yaw), std::sin(q.yaw), q.speed}); }
    }
    Spot operator()(double t) const {
        const double x = t / STEP - double(first); const int i = std::clamp(int(x), 0, int(at.size()) - 2); const float u = float(x - i);
        const Spot &a = at[i], &b = at[i + 1]; return {a.p + (b.p - a.p) * u, a.c + (b.c - a.c) * u, a.s + (b.s - a.s) * u, a.v + (b.v - a.v) * u};
    }
};
V toCar(const Spot& c, V p) { const V d = p - c.p; return {d.x * c.c + d.y * c.s, d.y * c.c - d.x * c.s, d.z}; }
V turn(const Spot& c, V d) { return {d.x * c.c - d.y * c.s, d.x * c.s + d.y * c.c, d.z}; }

// Solid parts of car 44, in its own axes. Water from the cars ahead ends here instead of flying through the cockpit.
bool strikes(V q) {
    const float y = std::fabs(q.y); if (q.z > 1.08f || q.x > 1.25f || q.x < -4.6f || y > 1.02f) return false;
    if (q.x > .60f && y < .98f && q.z < .30f) return true;                                         // front wing
    if (q.x > -1.1f && q.x <= .95f && y < .24f && q.z < .62f) return true;                         // nose
    if (q.x <= -.9f && q.x > -3.4f && y < .43f) return true;                                       // cockpit and halo
    if (q.x <= -1.75f && q.x > -3.6f && y < .74f && q.z < .62f) return true;                       // sidepods
    for (float x : {0.f, REAR}) { const float a = q.x - x, b = q.z - R; if (std::fabs(y - (x < 0 ? .772f : .814f)) < (x < 0 ? .20f : .15f) && a * a + b * b < .105f) return true; }
    return false;
}

struct Lamp { V p, j; };                                  // a lamp block: position, and power along its facing
const std::vector<std::pair<V, V>>& lampBlocks() {
    static const std::vector<std::pair<V, V>> all = [] {
        Scene s; light(s); std::vector<std::pair<V, V>> sum; std::vector<int> count;
        for (const auto& l : s.lights) {
            const V j = cross(l.u, l.v) * (4 * l.emission.y); size_t k = 0; while (k < sum.size() && len(sum[k].first / float(count[k]) - l.p) > 5) k++;
            if (k == sum.size()) { sum.push_back({V(), V()}); count.push_back(0); }
            sum[k].first += l.p; sum[k].second += j; count[k]++;
        }
        for (size_t k = 0; k < sum.size(); k++) sum[k].first = sum[k].first / float(count[k]);
        return sum;
    }();
    return all;
}
// Radiance of the water seen along w. The peak follows geometric optics for clear spheres: lamp light passes through and bends a
// little, so water between the camera and a lamp is brightest. The level part is the white of torn, airy water, and is authored.
float glow(const std::vector<Lamp>& lamps, V p, V w) {
    float sum = 0;
    for (const Lamp& l : lamps) {
        const V d = p - l.p; const float r2 = dot(d, d), r = std::sqrt(r2), face = dot(l.j, d) / r; if (face <= 0) continue;
        const float x = 1 + dot(d, w) / r, q = 1 + 14 * x;                     // 1 - cos of the angle the light turns through
        sum += face / r2 * (2.7f + 8 / (q * std::sqrt(q)));
    }
    return sum * .0795775f;
}

struct Eye { V o, r, u, f; };                             // camera at one moment, world axes about the common origin
struct Lens {
    Eye open, close; float tanHalf, aspect, k1, k2, blur, focus; int w, h;
    Lens(const Camera& c, double t, double shutter, V origin, int W, int H) : tanHalf(std::tan(c.vfov * .5f)), aspect(float(W) / H), k1(c.k1), k2(c.k2), blur(c.lensRadius), focus(c.focus), w(W), h(H) {
        for (int k = 0; k < 2; k++) {
            const V e = k && c.moving ? c.eyeClose : c.eye, a = k && c.moving ? c.targetClose : c.target; Eye& out = k ? close : open;
            V f = unit(a - e), r = unit(cross(f, c.up)), u = cross(r, f), o = e - origin;
            if (c.parent == 1) {
                const Xform m = onRoad(pose(44, t + (k - .5) * shutter)); const double* q = m.m;
                auto dir = [&](V d) { return V(float(q[0] * d.x + q[1] * d.y + q[2] * d.z), float(q[4] * d.x + q[5] * d.y + q[6] * d.z), float(q[8] * d.x + q[9] * d.y + q[10] * d.z)); };
                o = dir(e) + V(float(q[3] - origin.x), float(q[7] - origin.y), float(q[11] - origin.z)); f = dir(f); r = dir(r); u = dir(u);
            }
            out = {o, r, u, f};
        }
    }
    Eye at(float a) const { return {mix(open.o, close.o, a), mix(open.r, close.r, a), mix(open.u, close.u, a), mix(open.f, close.f, a)}; }
    bool see(const Eye& e, V p, float& x, float& y, float& perMetre, float& far, float& z) const {
        const V q = p - e.o; z = dot(q, e.f); if (z < .35f) return false;
        const float a = dot(q, e.r) / (z * tanHalf), b = dot(q, e.u) / (z * tanHalf), s = a * a + b * b; if (s > 12) return false;
        const float k = 1 + s * (k1 + s * k2); x = (a * k / aspect * .5f + .5f) * w; y = (.5f - b * k * .5f) * h;
        perMetre = h * .5f / (z * tanHalf); far = std::sqrt(dot(q, q)); return true;
    }
};

// One tyre. tread and splash are the numbers of strands: slowly wandering jets that share a noise field with their neighbours,
// so that several together read as a torn sheet.
struct Tyre { int car; float x, y, half; int tread, splash; float amount; uint32_t salt; };
struct Piece { float x0, y0, x1, y1, d0, d1, sigma, peak, light; };

struct Flight { V p[LOOKS + 1]; bool on[LOOKS + 1]; };
// Flies one drop from its launch and notes where it is at each look.
void fly(V p, V v, double born, float drag, float swirl, float phase, const Path& own, const Path& ours, float road, const double* look, Flight& out) {
    int next = 0; while (next <= LOOKS && look[next] < born) out.on[next++] = false;
    auto pull = [&](V q, V u, double when) {
        const Spot c = own(when); const V e = toCar(c, q); const float behind = std::max(0.f, -3.4f - e.x), age = float(when - born);
        // Air dragged along behind the car, lifted by the diffuser and rear wing, and rolled outwards near the ground.
        const float core = std::exp(-e.y * e.y * .75f - e.z * e.z * .40f) * std::exp(-behind * .10f) * smooth(-2.2f, -4.2f, e.x);
        const float wave = std::sin(phase + 38 * age), other = std::cos(phase * 1.7f + 29 * age);
        const V air = turn(c, V(c.v * .40f * core, c.v * (.045f * core * std::clamp(e.y * 1.4f, -1.f, 1.f) + swirl * wave), c.v * (.085f * core + swirl * .7f * other)));
        const V rel = u - air; return rel * (-len(rel) / drag) + V(0, 0, -9.81f);
    };
    for (int n = 0; next <= LOOKS; n++) {
        const double a = born + n * STEP; const V k = pull(p, v, a), pm = p + v * float(STEP * .5), vm = v + k * float(STEP * .5), m = pull(pm, vm, a + STEP * .5);
        const V q = p + vm * float(STEP), u = v + m * float(STEP);
        while (next <= LOOKS && look[next] <= a + STEP) {
            const float s = float((look[next] - a) / STEP), s2 = s * s, s3 = s2 * s;
            out.p[next] = p * (2 * s3 - 3 * s2 + 1) + v * (float(STEP) * (s3 - 2 * s2 + s)) + q * (3 * s2 - 2 * s3) + u * (float(STEP) * (s3 - s2)); out.on[next] = out.p[next].z > road; next++;
        }
        p = q; v = u; if (p.z < road || strikes(toCar(ours(a + STEP), p))) { while (next <= LOOKS) out.on[next++] = false; return; }
    }
}

struct Look { const Lens& lens; const std::vector<Lamp>& lamps; const Path& ours; const std::vector<V>& bodies; double t, shutter; float wet; };

constexpr float BODY = .85f;                              // radius of the balls that stand for a rival's bodywork
// Authored, for legibility: how much of a drop to keep. Water close to the lens, or in front of a rival's bodywork, is thinned.
// Both change smoothly along the drop's flight, so nothing pops.
float keep(const std::vector<V>& bodies, V eye, V p) {
    const V d = p - eye; const float far = len(d); const V w = d / std::max(far, .01f); float over = 0;
    for (const V& c : bodies) {
        const V e = c - eye; const float along = dot(e, w); if (along < far - BODY) continue;
        over = std::max(over, (1 - smooth(.75f, 1.45f, len(e - w * along) / BODY)) * smooth(far - BODY, far, along));
    }
    return (.38f + .62f * smooth(4.f, 15.f, far)) * (1 - .62f * over);
}

void strand(const Tyre& w, int id, const Path& own, const Look& at, float road, std::vector<Piece>& out) {
    const bool splash = id >= w.tread; const int across = splash ? w.splash : w.tread, lane = splash ? id - w.tread : id;
    const bool ourOwn = w.car == 44, rear = w.x < -1; const float side = w.y > 0 ? 1.f : -1.f, place = (lane + .5f) / across;
    const uint32_t salt = join(w.salt, splash ? 77u : 11u), seed = join(salt, uint32_t(lane) + 1000u);
    const double rate = splash ? 1000 : 900, end = at.t + at.shutter * .5;
    const float X = (place - .5f) * (splash ? 9.f : 13.f);                              // neighbours sit close together in the noise
    for (long k = long(std::floor((at.t - (ourOwn ? .09 : LIFE)) * rate)); k <= long(end * rate) + 1; k++) {
        Dice dice{join(seed, uint32_t(k))}; const double born = (double(k) + dice()) / rate; if (born >= end) continue;
        const float gate = .62f * field(salt + 1, X, born * 58) + .38f * field(salt + 2, X * 2.3f, born * 145);
        const float full = smooth(.36f, .66f, gate); if (dice() > full * w.amount * (splash || ourOwn ? 1.f : lane % 3 == 0 ? .75f : .42f)) continue;     // thin right behind a car, so it can still be made out
        if (dice() > at.wet) continue;                                          // a drier track sheds fewer jets, on the same paths
        const float a1 = field(salt + 3, X, born * 34), a2 = field(salt + 4, X, born * 41), a3 = field(salt + 5, X * .7f, born * 27), loose = dice.bell();
        const Spot c = own(born); V from, vel; float size, drag;
        if (splash) {
            // Water squeezed out sideways at the front of the contact patch. Some of it is pushed along by the tyre.
            const float up = (.18f + (ourOwn ? 1.25f : 1.05f) * place * (.55f + .75f * a1)) + .05f * loose, out_ = (ourOwn ? 7.f : 5.f) + 11.f * a2 + 1.1f * dice.bell(), along = (ourOwn ? .46f : .16f) + .55f * a3 + .035f * dice.bell();
            const float way = lane % 9 == 8 && !ourOwn ? -1.f : 1.f;            // a few go inwards, under the car
            from = {w.x + .10f - .16f * dice(), w.y + way * side * (w.half + .01f), .015f + .05f * place};
            vel = V(c.v * along, way * side * out_ * std::cos(up), out_ * std::sin(up)) * (.35f + .65f * std::min(1.f, c.v / 80));
            size = (ourOwn ? .0027f : .0022f) * std::exp(.33f * dice.bell()); drag = 2.6f + 900 * size + 1.6f * dice();
        } else {
            // Water carried round in the tread and let go at a tangent. Most leaves low behind the contact patch.
            const float kick = lane % 3 == 0 ? .10f + .20f * a3 : 0.f;             // every third jet leaves higher and makes the rising tail
            const float turnBy = kick + (rear ? .05f : .07f) + (rear ? .085f : .16f) * -std::log(1 - .93f * std::clamp(.55f * a1 + .45f * dice(), 0.f, .999f)) + .012f * loose;
            const float seat = std::clamp((place * 2 - 1) + .12f * dice.bell(), -1.f, 1.f), grip = .80f + .17f * a2;
            from = {w.x - (R + .012f) * std::sin(turnBy), w.y + w.half * .95f * seat, R - (R + .012f) * std::cos(turnBy) + .012f};
            vel = {c.v * (1 - grip * std::cos(turnBy)), seat * 2.4f + side * (ourOwn ? 1.6f + 3.4f * a3 : .5f) + 1.3f * dice.bell(), c.v * grip * std::sin(turnBy)};
            size = .0020f * std::exp(.33f * dice.bell()); drag = 1.5f + 900 * size + 1.4f * dice();
        }
        // A ligament at first, a string of beads later. It lies along its own path, so its length counts as extra time.
        const float age = float(at.t - born), ligament = dice() < (splash ? .60f : .42f) ? 1.f : .12f, stretch = .30f + ligament * std::exp(-std::max(0.f, age) / (ourOwn ? .030f : .080f));
        const double extra = .0009 * stretch, a = at.t - at.shutter * .5 - extra, b = end + extra;
        double look[LOOKS + 1]; for (int i = 0; i <= LOOKS; i++) look[i] = a + (b - a) * i / LOOKS;
        const float swirl = (ourOwn ? .010f : .028f) * (field(salt + 6, X, born * 19) - .2f), phase = 6.2831853f * 2 * field(salt + 7, X * .6f, born * 9);
        Flight path; fly(c.p + turn(c, from), turn(c, vel), born, drag, swirl, phase, own, at.ours, c.p.z + road, look, path);
        int mid = -1; for (int i = 0; i <= LOOKS; i++) if (path.on[i] && (mid < 0 || i <= LOOKS / 2)) mid = i;
        if (mid < 0 || age > .235f) continue;
        std::array<Eye, LOOKS + 1> eye; for (int i = 0; i <= LOOKS; i++) eye[i] = at.lens.at(float((look[i] - (at.t - at.shutter * .5)) / std::max(at.shutter, 1e-6)));
        float x, y, m, far, z; bool seen = false;
        for (int i = 0; i <= LOOKS && !seen; i++) seen = path.on[i] && at.lens.see(eye[i], path.p[i], x, y, m, far, z) && x > -200 && y > -200 && x < at.lens.w + 200 && y < at.lens.h + 200;
        if (!seen) continue;
        const float lit = glow(at.lamps, path.p[mid], unit(path.p[mid] - eye[mid].o));
        // What is left of it: the rest has broken down into the mist, sooner the higher it flew.
        const float whole = (1 - smooth(.06f, .235f, age)) * (1 - .93f * smooth(1.0f, 2.3f, path.p[mid].z - c.p.z));
        const float patchy = .45f + 1.35f * std::pow(field(salt + 8, X * 1.7f, born * 95), 1.5f);
        const float shown = ourOwn ? 1.f : keep(at.bodies, eye[mid].o, path.p[mid]);
        const int beads = 6; const float spread = (splash ? .006f : .010f) + (splash ? .55f : .75f) * std::max(0.f, age) * (.5f + dice());
        // While a sheet is young, a faint film hangs between its jets.
        const float film = splash ? .16f * std::exp(-std::max(0.f, age) / .022f) : 0;
        for (int j = film > .01f ? -1 : 0; j < beads; j++) {
            const V off = j <= 0 ? V() : V(dice.bell(), dice.bell(), dice.bell()) * spread; const float d = j < 0 ? .020f : j == 0 ? size * 1.35f : size * (.45f + .75f * dice());
            const float spark = j < 0 ? .75f : .40f + 2.1f * std::pow(dice(), 4.f), body = whole * shown * (j < 0 ? film : ourOwn ? .85f : .72f), length = j <= 0 ? 1.f : .45f;
            float px[LOOKS + 1], py[LOOKS + 1], pm[LOOKS + 1], pd[LOOKS + 1], pz[LOOKS + 1]; bool ok[LOOKS + 1]; float run = 0, metres = 0;
            for (int i = 0; i <= LOOKS; i++) {
                ok[i] = path.on[i] && at.lens.see(eye[i], path.p[i] + off, px[i], py[i], pm[i], pd[i], pz[i]);
                if (i && ok[i] && ok[i - 1]) { run += std::hypot(px[i] - px[i - 1], py[i] - py[i - 1]); metres += len((path.p[i] - eye[i].o) - (path.p[i - 1] - eye[i - 1].o)); }
            }
            const float strung = 1 + length * std::min(metres * float(2 * extra / (b - a)) / d, 24.f);
            // Old drops coming straight at the camera hardly streak and would look like snow, so they are held back.
            const float fleck = 1 - .75f * smooth(.020f, .055f, age) * (1 - smooth(4, 15, run * 1080 / at.lens.h));
            const int stride = run < 1.5f ? LOOKS : 1;                          // too short to show a bend: one piece will do
            for (int i = 0; i < LOOKS; i += stride) {
                const int n = i + stride; if (!ok[i] || !ok[n]) continue;
                const float scale = .5f * (pm[i] + pm[n]), zz = .5f * (pz[i] + pz[n]), wide = d * scale, soft = at.lens.blur * std::fabs(1 / at.lens.focus - 1 / zz) * scale * zz * .6f;
                const float s2 = wide * wide * .125f + .30f + soft * soft, sigma = std::sqrt(s2), near = smooth(.55f, 1.25f, zz);
                const float peak = body * near * fleck * std::min(1.f, wide * wide * .125f / s2 * strung) * stride / LOOKS; if (peak < 1e-6f) continue;
                const float reach = 3 * sigma + 1; if (std::max(px[i], px[n]) < -reach || std::min(px[i], px[n]) > at.lens.w + reach || std::max(py[i], py[n]) < -reach || std::min(py[i], py[n]) > at.lens.h + reach) continue;
                out.push_back({px[i], py[i], px[n], py[n], pd[i], pd[n], sigma, peak, lit * spark * patchy});
            }
        }
    }
}
}  // namespace

void ejecta(Film& film, const Camera& lens, double t, double shutter, float wetness) {
    if (!(wetness > 0)) return;
    const int W = film.width, H = film.height; const size_t n = size_t(W) * H; if (!n) return;
    if (film.hdr.size() != 3 * n || film.depth.size() != n) throw std::runtime_error("bh::ejecta needs keepHdr");
    if (lens.parent != 1 && lens.parent != -1) throw std::invalid_argument("bh::ejecta: camera must ride on car 44 or stand still");
    shutter = std::max(shutter, 1e-5);
    const Pose us = pose(44, t); const V origin = us.pos; const double t0 = t - LIFE - .01, t1 = t + shutter * .5 + .004;
    const Lens view(lens, t, shutter, origin, W, H); const Path ours(44, t0, t1, origin);

    std::vector<Lamp> lamps;
    for (const auto& l : lampBlocks()) { const V p = l.first - origin; const float r2 = dot(p, p); if (r2 < 400.f * 400.f) lamps.push_back({p, l.second * (1 - smooth(300, 400, std::sqrt(r2)))}); }

    std::vector<Path> paths; std::vector<V> bodies; std::vector<Tyre> tyres; std::vector<int> pathOf; const Spot here = ours(t);
    paths.push_back(ours);
    for (float s : {1.f, -1.f}) { tyres.push_back({44, 0, s * .814f, .153f, 34, 72, .36f, join(44, s > 0 ? 1 : 2)}); pathOf.push_back(0); }
    for (int car : cars()) {
        if (car == 44 || !active(car, t)) continue;
        const V e = toCar(here, pose(car, t).pos - origin); const float amount = (1 - smooth(45, 62, e.x)) * (car == 31 || car == 27 ? .404f : .30f); if (e.x < -3 || amount <= 0) continue;
        paths.emplace_back(car, t0, t1, origin); const Spot c = paths.back()(t);
        for (float x : {-4.1f, -3.f, -1.9f, -.8f, .3f}) bodies.push_back(c.p + turn(c, V(x, 0, .50f)));
        for (float s : {1.f, -1.f}) for (bool rear : {true, false}) {
            tyres.push_back({car, rear ? REAR : 0.f, s * (rear ? .772f : .814f), rear ? .2025f : .153f, rear ? 96 : 24, rear ? 50 : 36, amount, join(uint32_t(car), (rear ? 3u : 1u) + (s > 0 ? 0u : 1u))});
            pathOf.push_back(int(paths.size()) - 1);
        }
    }
    struct Job { int tyre, id; }; std::vector<Job> jobs;
    for (size_t i = 0; i < tyres.size(); i++) for (int k = 0; k < tyres[i].tread + tyres[i].splash; k++) jobs.push_back({int(i), k});
    std::vector<std::vector<Piece>> made(jobs.size()); const Look at{view, lamps, ours, bodies, t, shutter, std::min(wetness, 1.f)};
    share(int(jobs.size()), [&](int i) { const Tyre& w = tyres[jobs[i].tyre]; strand(w, jobs[i].id, paths[pathOf[jobs[i].tyre]], at, .004f, made[i]); });

    // Every piece is the exact time integral of a small round spot along its line, so pieces join without seams. They add up as
    // optical depth, in a fixed order per pixel.
    constexpr int BAND = 24; const int bands = (H + BAND - 1) / BAND; std::vector<std::vector<const Piece*>> rows(bands);
    for (const auto& list : made) for (const Piece& p : list) {
        const float reach = 3 * p.sigma + 1; const int a = std::clamp(int((std::min(p.y0, p.y1) - reach) / BAND), 0, bands - 1), b = std::clamp(int((std::max(p.y0, p.y1) + reach) / BAND), 0, bands - 1);
        for (int k = a; k <= b; k++) rows[k].push_back(&p);
    }
    share(bands, [&](int band) {
        const int ya = band * BAND, yb = std::min(H, ya + BAND); std::vector<float> depth(size_t(W) * (yb - ya)), glare(depth.size());
        for (const Piece* q : rows[band]) {
            const Piece& p = *q; float dx = p.x1 - p.x0, dy = p.y1 - p.y0; const float L = std::max(std::hypot(dx, dy), .02f), reach = 3 * p.sigma; dx /= L; dy /= L;
            const float dwell = p.peak * p.sigma * 2.5066283f / L * .5f, k = .70710678f / p.sigma;
            const int y0 = std::max(ya, int(std::floor(std::min(p.y0, p.y1) - reach))), y1 = std::min(yb - 1, int(std::ceil(std::max(p.y0, p.y1) + reach)));
            for (int y = y0; y <= y1; y++) {
                const float ry = y + .5f - p.y0; float lo = std::min(p.x0, p.x1) - reach, hi = std::max(p.x0, p.x1) + reach;
                if (std::fabs(dy) > 1e-3f) {                                    // only the part of the row near the line
                    const float mid = p.x0 + ry * dx / dy, half = reach / std::fabs(dy); lo = std::max(lo, mid - half); hi = std::min(hi, mid + half);
                }
                const int x0 = std::max(0, int(std::floor(lo - .5f))), x1 = std::min(W - 1, int(std::ceil(hi)));
                for (int x = x0; x <= x1; x++) {
                    const float rx = x + .5f - p.x0, s = rx * dx + ry * dy, c = ry * dx - rx * dy, e = c * k; if (e * e > 4.5f) continue;
                    const float far = p.d0 + (p.d1 - p.d0) * std::clamp(s / L, 0.f, 1.f), D = film.depth[size_t(y) * W + x];
                    // Sky counts as 1e16 m in the renderer's average, so a huge value gives the share of the pixel that is sky.
                    float open = 1;
                    if (D > 1e6f) {
                        const float sky = std::min(1.f, D * 1e-16f);
                        if (sky < .995f) { float edge = 1e9f; for (int j = -1; j <= 1; j++) for (int i = -1; i <= 1; i++) { const int X = x + i, Y = y + j; if (X < 0 || Y < 0 || X >= W || Y >= H) continue; const float o = film.depth[size_t(Y) * W + X]; if (o > 0 && o < edge) edge = o; } if (far > edge) open = sky; }
                    } else if (D > 0 && far >= D) continue;
                    const float m = open * dwell * std::exp(-e * e) * (erfOf(s * k) - erfOf((s - L) * k)); const size_t i = size_t(y - ya) * W + x; depth[i] += m; glare[i] += m * p.light;
                }
            }
        }
        for (size_t i = 0; i < depth.size(); i++) if (depth[i] > 1e-6f) {
            const float cover = MOST * (1 - std::exp(-depth[i] / MOST)), shine = glare[i] / depth[i] * cover; float* c = &film.hdr[3 * (size_t(ya) * W + i)];
            for (int k = 0; k < 3; k++) c[k] = c[k] * (1 - .80f * cover) + TINT[k] * shine;      // drops still pass a little of what is behind them
        }
    });
}
}
