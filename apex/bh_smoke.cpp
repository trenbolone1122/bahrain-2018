// Tyre smoke from car 31's locked front left wheel at Turn 1 (live frames 574-601), hanging over the tarmac beside the kerb afterwards.
// Start, end, extent and thinning were read from the clip. Puff speeds, growth and masses are authored to match it.
//
// The cloud is a sum of soft round puffs in world space, each a 3D Gaussian of extinction. Its integral along a camera ray up
// to the first surface has a closed form, so there is no marching, no noise to denoise and no layering. Cars and road cut the
// cloud through film.depth. The light on it is read from the lit road in the same picture, so it follows the scene's lamps.
#include "bh_sparks.h"
#include "bh_motion.h"
#include "bh_camera.h"
#include <array>
#include <stdexcept>
#include <thread>

namespace bh {
namespace {
double liveTime(double f) { return raceTime(f, false); }
const double LOCK_ON = liveTime(574.6), LOCK_FULL = liveTime(577.5), LOCK_OFF = liveTime(601), GONE = liveTime(720);
constexpr int PUFFS = 130;
constexpr float MASS = 13.f;          // extinction cross-section of the whole cloud, square metres
constexpr float WHITENESS = .54f;     // radiance of thick smoke over that of a white matt road in the same light

uint32_t mixBits(uint32_t x) { x ^= x >> 16; x *= 0x7feb352du; x ^= x >> 15; x *= 0x846ca68bu; return x ^ (x >> 16); }
struct Dice {
    uint32_t s;
    float operator()() { s += 0x9e3779b9u; return (mixBits(s) >> 8) * (1.f / 16777216.f); }
    float bell() { return ((*this)() + (*this)() + (*this)() + (*this)() - 2.f) * 1.7320508f; }
};
float cell(int x, int y, int z) { return (mixBits(uint32_t(x) * 73856093u ^ uint32_t(y) * 19349663u ^ uint32_t(z) * 83492791u) >> 8) * (1.f / 16777216.f); }
float lattice(V p) {                                     // smooth value noise, 0..1
    const float fx = std::floor(p.x), fy = std::floor(p.y), fz = std::floor(p.z); const int x = int(fx), y = int(fy), z = int(fz);
    float u = p.x - fx, v = p.y - fy, w = p.z - fz; u *= u * (3 - 2 * u); v *= v * (3 - 2 * v); w *= w * (3 - 2 * w);
    auto row = [&](int j, int k) { const float a = cell(x, y + j, z + k); return a + (cell(x + 1, y + j, z + k) - a) * u; };
    const float a = row(0, 0), b = row(1, 0), c = row(0, 1), d = row(1, 1), e = a + (b - a) * v, f = c + (d - c) * v;
    return e + (f - e) * w;
}
// Share of a unit Gaussian behind z (Abramowitz and Stegun 7.1.27, error under 3e-4). No exp, so the pixel loop vectorises.
inline float share(float z) {
    const float a = std::min(std::fabs(z) * .70710678f, 4.f), q = 1 + a * (.278393f + a * (.230389f + a * (.000972f + a * .078108f))), y = 1 / (q * q * q * q);
    return z < 0 ? .5f * y : 1 - .5f * y;
}

struct Puff { V c; float sigma, tau, shade; };           // tau: optical depth through the centre

V along(const Pose& p) { return {std::cos(p.yaw), std::sin(p.yaw), 0}; }

std::vector<Puff> cloud(double t) {
    std::vector<Puff> out; if (t <= LOCK_ON || t >= GONE) return out;
    static const std::vector<Pose> chaser = [] {         // car 14 every 10 ms: it drives through the cloud and drags it along
        std::vector<Pose> v; for (double u = LOCK_ON; u < GONE; u += .01) v.push_back(pose(14, u)); return v;
    }();
    for (int i = 0; i < PUFFS; i++) {
        Dice d{mixBits(uint32_t(i) * 2654435761u + 31u)};
        // Rises while the tread heats up, then stays strong until he releases the brake.
        const float u = (i + d()) / PUFFS; const double ramp = LOCK_FULL - LOCK_ON, area = ramp * .5 + (LOCK_OFF - LOCK_FULL), s = u * area;
        const double born = s < ramp * .5 ? LOCK_ON + std::sqrt(2 * s * ramp) : LOCK_FULL + (s - ramp * .5);
        const float size = .7f + .6f * d(), carry = .06f + .30f * d(), r = d(), b0 = d.bell(), b1 = d.bell(), b2 = d.bell(), b3 = d.bell();
        // Puffs leave in clumps that part company as they age, so the old cloud is ragged and not one round ball.
        Dice g{mixBits(uint32_t(i / 12) * 73856093u + 9u)}; const float part = .45f * g.bell(), climb = g();
        if (born >= t) continue;
        const Pose q = pose(31, born); const V f = along(q), l(-f.y, f.x, 0); const float a0 = .16f;
        const V start = q.pos + f * (-.22f + .08f * b0) + l * (.85f + .07f * b1) + V(0, 0, .12f);
        const V v0 = f * (q.speed * carry) + l * (.3f + 1.7f * b2) + V(0, 0, 1.2f + 4.2f * r), drift = l * (-.70f + part + .35f * b1) + f * (.9f + .7f * b3) + V(0, 0, .10f + .55f * climb);
        auto at = [&](double when) { const float a = float(when - born); return start + drift * a + (v0 - drift) * (a0 * (1 - std::exp(-a / a0))); };
        const float age = float(t - born); V c = at(t); float wake = 0;
        for (size_t k = size_t(std::max(0., std::ceil((born - LOCK_ON) / .01))); k < chaser.size() && LOCK_ON + .01 * k <= t; k++) {
            const double when = LOCK_ON + .01 * k; const Pose& n = chaser[k]; const V g = along(n), e = at(when) - n.pos; if (dot(e, g) > 0) continue;
            const float side = dot(e, V(-g.y, g.x, 0)), hold = std::exp(-side * side / 1.7f), pull = hold * (1 - std::exp(-float(t - when) / .22f));
            c += g * (2.4f * pull) + V(-g.y, g.x, 0) * (.35f * pull * (side < 0 ? -1.f : 1.f)); wake = pull; break;
        }
        const float sigma = size * std::sqrt(.022f + .75f * age / (1 + .9f * age)) * (1 + .3f * wake);
        const float first = .45f + .55f * std::min(1.f, float((born - LOCK_ON) / .16));     // a wisp at first, full once the tread is hot
        const float mass = MASS / PUFFS * first * size * size * (.21f + .79f * std::exp(-age / .24f));    // fades fast to a haze that lingers
        out.push_back({c, sigma, mass / (2 * PI * sigma * sigma), .88f + .24f * std::clamp((c.z - q.pos.z) / 1.4f, 0.f, 1.f)});
    }
    return out;
}

struct Eye {                                             // the pinhole of optix_device.cu's path raygen, at one moment of the shutter
    V o, r, u, f; float tanHalf, aspect, k1, k2; int w, h;
    Eye(const Camera& c, float at, int W, int H) : tanHalf(std::tan(c.vfov * .5f)), aspect(float(W) / H), k1(c.k1), k2(c.k2), w(W), h(H) {
        V e[2], R[2], U[2], F[2];
        for (int k = 0; k < 2; k++) {
            const bool late = k && c.moving; e[k] = late ? c.eyeClose : c.eye; F[k] = unit((late ? c.targetClose : c.target) - e[k]);
            R[k] = unit(cross(F[k], c.up)); U[k] = cross(R[k], F[k]);
        }
        o = mix(e[0], e[1], at); r = mix(R[0], R[1], at); u = mix(U[0], U[1], at); f = mix(F[0], F[1], at);
    }
    V ray(int px, int py) const {
        float x = ((px + .5f) / w * 2 - 1) * aspect, y = 1 - (py + .5f) / h * 2;
        if (k1 != 0 || k2 != 0) {
            const float rd = std::sqrt(x * x + y * y); float s = rd;
            if (rd > 1e-6f) { for (int i = 0; i < 6; i++) { const float q = s * s; s = std::max(0.f, s - (s * (1 + q * (k1 + q * k2)) - rd) / std::max(1 + q * (3 * k1 + q * 5 * k2), .05f)); } x *= s / rd; y *= s / rd; }
        }
        return unit(r * (x * tanHalf) + u * (y * tanHalf) + f);
    }
    bool pixel(V p, float& x, float& y, float& perMetre) const {
        const V q = p - o; const float z = dot(q, f); if (z < .5f) return false;
        const float a = dot(q, r) / (z * tanHalf), b = dot(q, u) / (z * tanHalf), s = a * a + b * b, k = 1 + s * (k1 + s * k2);
        x = (a * k / aspect * .5f + .5f) * w; y = (.5f - b * k * .5f) * h; perMetre = h * .5f / (z * tanHalf); return true;
    }
};
struct Box { int x0, y0, x1, y1; };

template <class F> void rows(int a, int b, F&& f) {      // three threads, like the lens pass
    const int n = b - a; std::thread p([&] { f(a, a + n / 3); }), q([&] { f(a + n / 3, a + 2 * n / 3); }); f(a + 2 * n / 3, b); p.join(); q.join();
}
}

float smokeDensity(V p, double t) {
    float sum = 0; for (const Puff& q : cloud(t)) { const V e = p - q.c; sum += q.tau / (q.sigma * 2.5066283f) * std::exp(-dot(e, e) / (2 * q.sigma * q.sigma)); }
    return sum;
}

void smoke(Film& film, const Camera& lens, double t, double shutter) {
    const std::vector<Puff> puffs = cloud(t); if (puffs.empty()) return;
    const int W = film.width, H = film.height; const size_t n = size_t(W) * H;
    if (lens.parent >= 0) throw std::invalid_argument("bh::smoke: trackside cameras only");
    if (film.hdr.size() != 3 * n || film.depth.size() != n || film.albedo.size() != 3 * n || film.normal.size() != 3 * n) throw std::runtime_error("bh::smoke needs keepHdr");
    // The puffs hardly move in one exposure, but the camera pans: two Gauss points across the shutter carry that blur.
    const bool pan = lens.moving && shutter > 0; const int looks = pan ? 2 : 1;
    const std::array<Eye, 2> eyes{Eye(lens, pan ? .2113249f : 0.f, W, H), Eye(lens, .7886751f, W, H)};
    constexpr float CUT = 2.7f; std::vector<std::array<Box, 2>> boxes(puffs.size()); Box all{W, H, 0, 0};
    for (size_t i = 0; i < puffs.size(); i++) for (int k = 0; k < looks; k++) {
        Box b{0, 0, 0, 0}; float x, y, m; const float reach = CUT * puffs[i].sigma;
        if (eyes[k].pixel(puffs[i].c, x, y, m)) {
            const float R = std::min(m * reach * 1.25f + 2, 4.f * W);
            b = {std::clamp(int(x - R), 0, W), std::clamp(int(y - R), 0, H), std::clamp(int(x + R) + 1, 0, W), std::clamp(int(y + R) + 1, 0, H)};
        }
        boxes[i][k] = b; if (b.x1 <= b.x0 || b.y1 <= b.y0) continue;
        all = {std::min(all.x0, b.x0), std::min(all.y0, b.y0), std::max(all.x1, b.x1), std::max(all.y1, b.y1)};
    }
    if (all.x1 <= all.x0 || all.y1 <= all.y0) return;

    // Light arriving at the cloud: picture radiance over albedo on level ground inside its bounds.
    std::vector<float> lit[3]; const int step = std::max(1, W / 480);
    for (int y = all.y0; y < all.y1; y += step) for (int x = all.x0; x < all.x1; x += step) {
        const size_t p = size_t(y) * W + x; if (!(film.normal[3 * p + 2] > .85f)) continue;
        const float *c = &film.hdr[3 * p], *a = &film.albedo[3 * p]; if (std::min({a[0], a[1], a[2]}) < .025f || std::max({a[0], a[1], a[2]}) > .75f) continue;
        for (int k = 0; k < 3; k++) if (std::isfinite(c[k])) lit[k].push_back(std::max(0.f, c[k]) / a[k]);
    }
    if (lit[0].size() < 40 || lit[1].size() < 40 || lit[2].size() < 40) return;   // no ground in view to light it by
    float glow[3];
    for (int k = 0; k < 3; k++) { auto m = lit[k].begin() + lit[k].size() / 2; std::nth_element(lit[k].begin(), m, lit[k].end()); glow[k] = *m; }
    const float grey = .2126f * glow[0] + .7152f * glow[1] + .0722f * glow[2], tint[3] = {.86f, .97f, 1.16f};    // fine smoke scatters more blue
    for (int k = 0; k < 3; k++) glow[k] = WHITENESS * tint[k] * (.5f * glow[k] + .5f * grey);

    const int bw = all.x1 - all.x0; const V rise = V(.3f, .2f, .5f) * float(t - LOCK_ON) - V(200, 400, 40);    // keeps the noise cells positive
    rows(all.y0, all.y1, [&](int ya, int yb) {
        std::vector<float> tau(bw), shade(bw); std::vector<float> clear(3 * bw);
        for (int y = ya; y < yb; y++) {
            std::fill(clear.begin(), clear.end(), 0.f); bool any = false;
            for (int k = 0; k < looks; k++) {
                std::fill(tau.begin(), tau.end(), 0.f); std::fill(shade.begin(), shade.end(), 0.f); int xa = all.x1, xb = all.x0;
                for (size_t i = 0; i < puffs.size(); i++) { const Box& b = boxes[i][k]; if (y >= b.y0 && y < b.y1) { xa = std::min(xa, b.x0); xb = std::max(xb, b.x1); } }
                for (size_t i = 0; i < puffs.size(); i++) {
                    const Box& b = boxes[i][k]; if (y < b.y0 || y >= b.y1) continue;
                    const Puff& q = puffs[i]; const V e = q.c - eyes[k].o; const float ee = dot(e, e), inv = 1 / (2 * q.sigma * q.sigma), far2 = CUT * CUT * q.sigma * q.sigma;
                    const float floor = std::exp(-CUT * CUT * .5f);
                    // The puff itself is smooth, so it is worked out at nodes a tenth of its size apart; the depth cut is per pixel.
                    const int gap = std::clamp(int(q.sigma * eyes[k].h * .05f / (std::sqrt(ee) * eyes[k].tanHalf)), 1, 32); const float fade = 1 / q.sigma;
                    auto node = [&](int x, float& body, float& mid) {
                        const V w = eyes[k].ray(x, y); mid = dot(e, w); const float d2 = std::max(0.f, ee - mid * mid); body = 0; if (d2 > far2) return;
                        // Billows: one noise field for all puffs, rising slowly, sampled where the ray passes nearest this centre.
                        // Overlapping puffs then thin out together and the gaps stay open.
                        const V o = eyes[k].o + w * mid - rise; const float n = .46f * lattice(o * 1.1f) + .32f * lattice(o * 2.7f) + .22f * lattice(o * 6.1f), lump = std::clamp((n - .33f) * 3.1f, 0.f, 1.f);
                        body = q.tau * (std::exp(-d2 * inv) - floor) * 2.1f * lump * lump * (3 - 2 * lump);
                    };
                    float b0, m0, b1, m1; node(b.x0, b0, m0);
                    for (int x = b.x0; x < b.x1; x += gap, b0 = b1, m0 = m1) {
                        node(x + gap, b1, m1); if (b0 <= 0 && b1 <= 0) continue;
                        const int end = std::min(gap, b.x1 - x); const float g = 1.f / gap, db = (b1 - b0) * g, dm = (m1 - m0) * g, sh = q.shade;
                        const float* depth = &film.depth[size_t(y) * W + x]; float *to = &tau[x - all.x0], *ts = &shade[x - all.x0];
                        for (int j = 0; j < end; j++) {
                            const float D = depth[j] > 0 ? depth[j] : 1e9f, m = (b0 + db * j) * share((D - m0 - dm * j) * fade); to[j] += m; ts[j] += m * sh;
                        }
                    }
                }
                for (int x = xa; x < xb; x++) {
                    const int j = x - all.x0; if (!(tau[j] > 1e-5f)) continue;
                    const float gone = 1 - std::exp(-tau[j]); clear[3 * j] += gone / looks; clear[3 * j + 1] += gone * shade[j] / tau[j] / looks; any = true;
                }
            }
            if (!any) continue;
            for (int j = 0; j < bw; j++) if (clear[3 * j] > 0) {
                float* c = &film.hdr[3 * (size_t(y) * W + all.x0 + j)]; for (int k = 0; k < 3; k++) c[k] = c[k] * (1 - clear[3 * j]) + glow[k] * clear[3 * j + 1];
            }
        }
    });
}
}
