// Interpose the PhysX rail only inside the original authored FX. In
// particular do not modify bh_motion.cpp, the contact solve or a scene.
#include "capture.h"
#include <iostream>
#include <cstdlib>
#include <stdexcept>
#define pose incidentPose
#define active incidentActive
#include "bh_sparks.cpp"
#undef active
#undef pose

namespace bh {
namespace {
struct State { double x, y, z, yaw, speed, flx, fly; };
struct Tick { double t; State car[4]; };
struct Key { double frame, t; };
static_assert(sizeof(Tick) == 29 * sizeof(double) && sizeof(Key) == 16);
std::vector<Tick> ticks;
bool traffic;

template<class T> void read(T* x, size_t n) {
    if (!std::cin.read(reinterpret_cast<char*>(x), n * sizeof(T)))
        throw std::runtime_error("Incomplete FX input stream");
}

Pose focal(int number, double t, bool contact) {
    int i = number == 44 ? 0 : number == 14 ? 1 : number == 31 ? 2 : number == 27 ? 3 : -1;
    if (i < 0 || t < ticks.front().t || t > ticks.back().t)
        throw std::runtime_error("Missing PhysX rail");
    const auto b = std::lower_bound(ticks.begin()+1, ticks.end(), t,
        [](const Tick& a, double w) { return a.t < w; });
    const auto a = b - 1;
    const double u = (t-a->t)/(b->t-a->t);
    auto field = [&](double State::*f) {
        return float((1-u)*(a->car[i].*f) + u*(b->car[i].*f));
    };
    Pose q{};
    q.t = t;
    q.yaw = field(&State::yaw);
    q.speed = field(&State::speed);
    q.pos = {field(&State::x), field(&State::y), field(&State::z)};
    if (contact) {
        // GroundHitPosition belongs to the earlier SDK query. Use the
        // current measured hub over the same graded road used by Apex.
        const float x = field(&State::flx), y = field(&State::fly);
        const V left(-std::sin(q.yaw), std::cos(q.yaw), 0);
        // bh_smoke.cpp adds +.85 left. Replace that assumed track width
        // with the true FL contact; its -.22 tyre-exit offset stays intact.
        q.pos = V(x,y,ground(x,y)) - .85f*left;
    }
    return q;
}
}

Pose incidentPose(int number, double t) {
    // #10 and #20 use the same original spline as traffic/pose.cpp.
    if (number == 10 || number == 20) return traffic ? pose(number,t) : Pose{};
    return focal(number,t,false);
}
bool incidentActive(int number, double t) {
    return (number == 10 || number == 20) ? traffic && active(number,t) : true;
}
Pose smokePose(int number, double t) {
    if (number != 31 && number != 14) throw std::runtime_error("Unexpected smoke participant");
    return focal(number,t,number == 31);
}

int capture() {
    int64_t spec[3];
    read(spec,3);
    if (spec[0] < 2 || spec[0] > 100000 || spec[1] < 1 || spec[1] > 10000)
        throw std::runtime_error("Invalid FX table dimensions");
    ticks.resize(spec[0]);
    std::vector<Key> keys(spec[1]);
    traffic = bool(spec[2]);
    read(ticks.data(),ticks.size());
    read(keys.data(),keys.size());
    std::vector<Sample> out;
    for (size_t k=0; k<keys.size(); ++k) {
        const auto& a = keys[k];
        if (!std::isfinite(a.frame) || !std::isfinite(a.t) ||
            (k && (keys[k-1].frame >= a.frame || keys[k-1].t > a.t)) ||
            (a.frame == std::floor(a.frame) && std::abs(a.t - raceTime(a.frame,false)) > 1e-8))
            throw std::runtime_error("Camera/Apex clock disagreement");
        // The original source's GONE is the *centre* of f720; the asset
        // belongs to S3 only, including the guard before the cut, never S4.
        if (a.frame < 719.5) captureCloud(a.t, int(k), out);
    }

    // Enumerate the source's deterministic trajectories once, not the
    // streak meshes it integrates over a shutter. This includes fragments,
    // drag, bounce and floor travel. Never call eachSplash (onboard only).
    int serial = 0;
    const bool fullDensity = std::getenv("BH_ALL_CHIPS") != nullptr;
    const double first = keys.front().t, last = keys.back().t;
    eachSpark((first+last)*.5, (last-first)*.5 + 1.e-7, [&](const Spark& s, int owner) {
        const bool early = s.born < raceTime(306,false);
        const uint32_t hash = mixBits(uint32_t((s.born+5)*1.e6) ^
            uint32_t(s.phase*1.e6f) ^ uint32_t(owner)*2654435761u);
        // Thin the very dense native field by persistent ID, never by frame.
        // At the wide opening lens the chips occupy a fraction of a pixel.
        const float retained = fullDensity ? (early ? 1.f : .235f) : (early ? .44f : .145f);
        if ((hash >> 8)*(1./16777216.) >= retained) return;
        const int id = ++serial;
        const int band = s.heat > 1.45f || s.radius > .0031f;
        auto a = std::lower_bound(keys.begin(),keys.end(),s.born,
            [](const Key& k, double t) { return k.t < t; });
        double check = s.born + s.floorTime;
        for (; a != keys.end() && a->t <= s.born+s.life; ++a) {
            // A different car sweeping through extinguishes a chip, as in
            // the original. Test between keys to avoid skipping a contact.
            for (; check <= a->t; check += .006) {
                const V p = s.path(float(check-s.born));
                for (int other : {44,31,27,20,10}) {
                    if (other == owner || (!traffic && (other==10 || other==20))) continue;
                    const auto c = rail(other).at(check);
                    if (c.on && insideCar(c,p)) return;
                }
            }
            const float age = float(a->t - s.born);
            V p = s.path(age);
            // Integrate with the renderer's shutter, not a second shutter
            // or a baked trail. The compact proxy tapers as a chip cools.
            const float fade = std::sqrt(std::max(0.f, 1.f - age/s.life));
            const float pulse = .90f + .10f*std::cos(TAU*(age/s.beat - s.start));
            const float original = std::min(.011f, (.0026f + 1.64f*s.radius) *
                (early ? 1.33f : 1.f) * (.22f + .78f*fade) * pulse);
            // Restore every trajectory but share the old projected radiance
            // budget among finer pieces. Stronger falloff at the cold tail.
            const float r=fullDensity ? original*(early?.666f:.71f)*(.69f+.31f*fade) : original;
            p.z = ground(p.x,p.y) + std::max(p.z, r + .0005f);
            out.push_back({int(a-keys.begin()), id, owner, band, p.x, p.y, p.z, r, 0});
        }
    });
    if (!std::cout.write(reinterpret_cast<const char*>(out.data()), out.size()*sizeof(Sample)))
        throw std::runtime_error("Incomplete FX output stream");
    return 0;
}
}

#ifndef BH_ONBOARD_EXPOSURE
int main() {
    try {
        std::ios::sync_with_stdio(false);
        std::cin.tie(nullptr);
        return bh::capture();
    } catch (const std::exception& e) {
        std::cerr << "Incident capture: " << e.what() << '\n';
        return 1;
    }
}
#endif
