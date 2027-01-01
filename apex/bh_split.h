#pragma once
// Cars uploaded in parts. The same triangles as before, cut so that what does not move is not sent again.
//
// Rival core: the triangles that are the same bytes in every pose stay on the GPU; the rest go up each frame.
//   Every frame the whole core is still generated and its fixed part compared byte for byte with what is on the
//   GPU. Anything that differs joins the moving part for good and the fixed part is uploaded again, in that same
//   frame. If the triangle count changes, the whole core is uploaded. So the parts always add up to rivalCore().
// Wheels: whole, on every key, unless BH_SPLIT_WHEELS=1. When split: tyres and rotors keep every key. Uprights and links do not spin, so they get the first, middle and last
//   key, after checking that a straight blend of those three lands on every other key to within LIMIT_P and
//   LIMIT_N. If it does not, they keep every key too.
//
// Entry has the members and methods of the Director's own Entry and can replace it. BH_SPLIT=0 uploads everything
// whole, for comparison renders.
//
// Threads: warm() and Core::learn() from one thread, because the first rivalCore() of a car writes shared tables.
// After that, tasks() may run on any number of threads. install() belongs to the renderer's thread, with no task running.
#include "stage.h"
#include "rival_cars.h"
#include "bh_motion.h"
#include <atomic>
#include <cstring>
#include <functional>
#include <future>
#include <iostream>

namespace bh::split {

constexpr float KEY_ARC = .268f;     // at most .134 rad of wheel rotation between keys
constexpr float LIMIT_P = 5e-6f;     // metres; under .02 px at half a metre with a 60 degree lens
constexpr float LIMIT_N = 1e-4f;     // length of the normal's error

static_assert(sizeof(Tri) == 25 * 4 && sizeof(Mat) == 11 * 4 && sizeof(Vert) == 8 * 4, "padding would make the byte comparison unreliable");

inline bool enabled() { static const bool on = [] { const char* v = std::getenv("BH_SPLIT"); return !v || std::strcmp(v, "0"); }(); return on; }
// Off unless BH_SPLIT_WHEELS=1. Brake hoses and looms flex with steering and load, so on a moving car the uprights and
// links always need every key, and cutting the wheels then only adds a copy and a second build.
inline bool wheelsToo() { static const bool on = [] { const char* v = std::getenv("BH_SPLIT_WHEELS"); return v && std::atoi(v) != 0; }(); return on && enabled(); }
inline int wheelKeys(float sweep) { return 1 + 2 * std::max(1, int(std::ceil(sweep / KEY_ARC))); }
inline bool same(const Tri* a, const Tri* b, size_t n = 1) { return !std::memcmp(static_cast<const void*>(a), static_cast<const void*>(b), n * sizeof(Tri)); }
inline void clear(Scene& s, size_t n) { s.tris.clear(); s.mats.clear(); s.lights.clear(); s.textures.clear(); s.tris.reserve(n); }

// A mesh cut in two along its triangle order. Both parts keep that order.
struct Cut {
    struct Run { size_t first, count; };
    size_t total = 0, lifted = 0;
    std::vector<Run> lift, rest;
    Cut() {}
    explicit Cut(const std::vector<char>& out) : total(out.size()) {
        for (size_t i = 0; i < total;) {
            size_t j = i;
            while (j < total && !out[j] == !out[i]) j++;
            (out[i] ? lift : rest).push_back({i, j - i});
            if (out[i]) lifted += j - i;
            i = j;
        }
    }
    void copyLifted(const std::vector<Tri>& from, std::vector<Tri>& to) const {
        to.resize(lifted);
        auto o = to.begin();
        for (const Run& r : lift) o = std::copy(from.begin() + r.first, from.begin() + r.first + r.count, o);
    }
    void keepRest(std::vector<Tri>& t) const {
        auto o = t.begin();
        for (const Run& r : rest) o = std::copy(t.begin() + r.first, t.begin() + r.first + r.count, o);      // never moves a triangle up
        t.resize(total - lifted);
    }
    // The inverse, for tests.
    std::vector<Tri> join(const std::vector<Tri>& lifts, const std::vector<Tri>& rests) const {
        std::vector<Tri> t(total);
        auto a = lifts.begin(), b = rests.begin();
        for (const Run& r : lift) { std::copy(a, a + r.count, t.begin() + r.first); a += r.count; }
        for (const Run& r : rest) { std::copy(b, b + r.count, t.begin() + r.first); b += r.count; }
        return t;
    }
};

class Core {
public:
    Scene fixed, moving;      // when whole, moving is the complete core and fixed is not drawn
    Cut cut;
    bool whole = true, stale = true;      // stale: the GPU does not have this fixed part yet
    std::string note;

    // Finds the fixed part by posing the car several ways. What these poses miss, make() catches.
    void learn(int car, const Pose& at, bool parallel = true) {
        clear(moving, 5050000);
        rivalCore(moving, at, car);                                        // fills this car's tables: nothing else may run
        const size_t n = moving.tris.size();
        if (enabled() && moving.lights.empty()) {
            std::vector<std::future<std::vector<char>>> tests;
            for (int k = 0; k < 3; k++) tests.push_back(std::async(parallel ? std::launch::async : std::launch::deferred, [this, car, at, n, k] {
                Scene s;
                rivalCore(s, probe(at, k), car);
                std::vector<char> eq(n, 0);
                if (s.tris.size() == n) for (size_t i = 0; i < n; i++) eq[i] = same(&s.tris[i], &moving.tris[i]);
                return eq;
            }));
            still.assign(n, 1);
            for (auto& t : tests) { const auto eq = t.get(); for (size_t i = 0; i < n; i++) still[i] = still[i] && eq[i]; }
            cut = Cut(still);
            adopt();
        }
        moving = Scene{};
    }
    void make(int car, const Pose& p) {
        clear(moving, 5050000);
        rivalCore(moving, p, car);
        divide();
    }
    // Splits the core now in `moving`. Public so that a test can hand it any mesh.
    void divide() {
        whole = !cut.lifted || moving.tris.size() != cut.total || !moving.lights.empty();
        if (whole) {
            if (cut.lifted) note = "triangle count or lights changed, uploaded whole";
            return;
        }
        size_t at = 0, changed = 0;
        for (const Cut::Run& r : cut.lift) {
            const Tri *now = &moving.tris[r.first], *was = &fixed.tris[at];
            if (!same(now, was, r.count)) for (size_t i = 0; i < r.count; i++) if (!same(now + i, was + i)) { still[r.first + i] = 0; changed++; }
            at += r.count;
        }
        const bool repainted = !samePaint();
        if (changed) cut = Cut(still);
        if (changed || repainted) {
            adopt();
            note = std::to_string(changed) + " triangles joined the moving part" + (repainted ? ", materials changed" : "") + ", fixed part uploaded again";
        }
        whole = !cut.lifted;
        if (!whole) cut.keepRest(moving.tris);
    }
    template <class R, class Mount> void install(R& r, const Mount& mount) {
        if (!whole) {
            if (fixedSlot < 0) fixedSlot = r.addScene(fixed); else if (stale) r.updateScene(fixedSlot, fixed);
            stale = false;
            mount(fixedSlot);
        }
        if (moving.tris.empty()) return;
        if (movingSlot < 0) movingSlot = r.addScene(moving); else r.updateScene(movingSlot, moving);
        mount(movingSlot);
    }

private:
    int fixedSlot = -1, movingSlot = -1;
    std::vector<char> still;
    std::vector<int> paint;      // materials the fixed part uses

    static Pose probe(Pose p, int k) {
        const float s = k == 1 ? -1.f : 1.f, m = k == 2 ? .37f : 1.f;
        p.t += 7.3 + k; p.speed = k == 1 ? 21.f : 88.f * m; p.rpm = 11800 * m; p.gear = 8 - 3 * k;
        p.throttle = k == 1 ? 0 : m; p.brake = k == 1 ? 1.f : 0; p.drs = k == 1 ? 0 : m;
        p.steer = s * 2.6f * m; p.frontL = p.frontR = s * .2f * m; p.spinF += 1.1f + k; p.spinR += 1.7f + k;
        p.heave = s * .012f * m; p.pitch = s * .011f * m; p.roll = s * .014f * m; p.yaw += s * .6f * m;
        p.ax = s * 38 * m; p.ay = s * 36 * m; p.pos = p.pos + V{31.f * s, 4.f * m, .2f};
        p.paddleUp = k == 0; p.paddleDown = k == 1;
        return p;
    }
    void adopt() {
        cut.copyLifted(moving.tris, fixed.tris);
        fixed.mats = moving.mats;
        fixed.textures = moving.textures;
        std::vector<char> used(fixed.mats.size(), 0);
        for (const Tri& t : fixed.tris) used.at(size_t(t.mat)) = 1;
        paint.clear();
        for (size_t i = 0; i < used.size(); i++) if (used[i]) paint.push_back(int(i));
        stale = true;
    }
    bool samePaint() const {
        for (int i : paint) {
            if (size_t(i) >= moving.mats.size()) return false;
            const Mat &a = moving.mats[size_t(i)], &b = fixed.mats[size_t(i)];
            if (std::memcmp(static_cast<const void*>(&a), static_cast<const void*>(&b), sizeof(Mat))) return false;
            if (a.tex >= 0 && (size_t(a.tex) >= moving.textures.size() || moving.textures[size_t(a.tex)] != fixed.textures.at(size_t(a.tex)))) return false;
        }
        return true;
    }
};

// Which wheel triangles turn: those that change when only the wheel angle does.
inline const Cut& wheelCut() {
    static const Cut c = [] {
        Pose p{}; p.speed = 60; p.spinF = p.spinR = .3f;
        Pose q = p; q.spinF = q.spinR = 1.4f;
        Scene a, b;
        wheels(a, p); wheels(b, q);
        std::vector<char> out(a.tris.size(), 0);
        if (b.tris.size() == a.tris.size()) for (size_t i = 0; i < out.size(); i++) out[i] = same(&a.tris[i], &b.tris[i]);
        return Cut(out);
    }();
    return c;
}

// True when keys 0, mid and last, blended linearly, reproduce every other key.
inline bool straight(const std::vector<Scene>& k) {
    const size_t last = k.size() - 1, mid = last / 2, n = k[0].tris.size();
    for (size_t j = 1; j <= last; j++) {
        if (k[j].tris.size() != n) return false;
        const bool early = j < mid;
        const float u = float(2 * j) / float(last), w = early ? u : u - 1;
        const Scene &a = early ? k[0] : k[mid], &b = early ? k[mid] : k[last];
        for (size_t i = 0; i < n; i++) {
            const Tri &x = a.tris[i], &y = b.tris[i], &z = k[j].tris[i], &o = k[0].tris[i];
            if (z.mat != o.mat) return false;
            for (Vert Tri::*c : {&Tri::a, &Tri::b, &Tri::c}) {
                const Vert &q = z.*c, &r = o.*c;
                if (q.uv.u != r.uv.u || q.uv.v != r.uv.v) return false;
                const V dp = mix((x.*c).p, (y.*c).p, w) - q.p, dn = mix((x.*c).n, (y.*c).n, w) - q.n;
                if (!(dot(dp, dp) <= LIMIT_P * LIMIT_P) || !(dot(dn, dn) <= LIMIT_N * LIMIT_N)) return false;
            }
        }
    }
    return true;
}

class Wheels {
public:
    std::vector<Scene> spin;       // every key; the complete wheels when they are not split
    std::vector<Scene> part, ends; // uprights and links: every key, or the three that replace them
    bool reduced = false;
    std::string note;

    void begin(std::vector<Pose> poses) {
        if (poses.size() < 3 || poses.size() % 2 == 0) throw std::invalid_argument("wheels need an odd number of keys, 3 or more");
        if (reduced) swapEnds();      // give the buffers back before reuse
        reduced = false;
        axle = std::move(poses);
        spin.resize(axle.size()); part.resize(axle.size());
        left.n = int(axle.size());
    }
    // One task per key, in any order and on any thread. The last one to finish checks the set.
    void key(int car, int j) {
        Scene &s = spin[size_t(j)], &p = part[size_t(j)];
        clear(s, 1040000);
        if (car == 44) wheels(s, axle[size_t(j)]); else rivalWheels(s, axle[size_t(j)], car);
        divide(j, p);
        if (--left.n == 0) finish();
    }
    void divide(int j, Scene& p) {
        Scene& s = spin[size_t(j)];
        clear(p, 0);
        const Cut* c = wheelsToo() ? &wheelCut() : nullptr;
        if (!c || !c->lifted || s.tris.size() != c->total || !s.lights.empty()) return;
        c->copyLifted(s.tris, p.tris);
        p.mats = s.mats; p.textures = s.textures;
        c->keepRest(s.tris);
    }
    void finish() {
        if (part[0].tris.empty()) { if (wheelsToo()) note = "wheel mesh not recognised, uploaded whole"; return; }
        if (!straight(part)) { note = "uprights and links keep all " + std::to_string(part.size()) + " keys"; return; }
        swapEnds();
        reduced = true;
    }
    void drop() { spin.clear(); part.clear(); ends.clear(); axle.clear(); reduced = false; }
    const std::vector<Scene>& slow() const { return reduced ? ends : part; }
    template <class R, class Mount> void install(R& r, const Mount& mount) {
        if (spinSlot < 0) spinSlot = r.addScene(spin); else r.updateScene(spinSlot, spin);
        mount(spinSlot);
        if (slow()[0].tris.empty()) return;
        if (slowSlot < 0) slowSlot = r.addScene(slow()); else r.updateScene(slowSlot, slow());
        mount(slowSlot);
    }

private:
    struct Count { std::atomic<int> n{0}; Count() {} Count(Count&& o) noexcept : n(o.n.load()) {} };
    int spinSlot = -1, slowSlot = -1;
    std::vector<Pose> axle;
    Count left;
    void swapEnds() {
        ends.resize(3);
        for (size_t i = 0; i < 3; i++) std::swap(ends[i], part[i * (part.size() - 1) / 2]);
    }
};

struct Entry {
    int number = -1, core = -1, controls = -1;
    float lastDRS = -1000;
    bool live = false;
    Pose open{}, close{}, mid{};
    Scene shell;                   // hero chassis only
    std::vector<Scene> cabin;      // hero only
    Core body_;
    Wheels gear;

    int keys() const { return int(gear.spin.size()); }
    void prepare(double t, double dt) {
        live = number == 44 || bh::active(number, t);
        if (!live) { gear.drop(); cabin.clear(); shell = Scene{}; body_.moving = Scene{}; return; }
        mid = bh::pose(number, t);
        open = bh::pose(number, t - .5 * dt);
        close = bh::pose(number, t + .5 * dt);
        if (!std::isfinite(mid.pos.x + mid.pos.y + mid.pos.z + mid.steer + mid.speed + mid.rpm + open.spinF + close.spinR))
            throw std::runtime_error("invalid sample for car " + std::to_string(number));
        const float sweep = std::max(std::abs(close.spinR - open.spinR), std::abs(close.spinF - open.spinF));
        if (sweep > 7.f) throw std::runtime_error("wheel rotation discontinuity");
        const int steps = wheelKeys(sweep);
        std::vector<Pose> axle;
        for (int j = 0; j < steps; ++j) axle.push_back(bh::pose(number, t + dt * (double(j) / (steps - 1) - .5)));
        gear.begin(std::move(axle));
        if (number == 44) cabin.resize(3);
    }
    void tasks(std::vector<std::function<void()>>& todo) {
        if (!live) return;
        if (number != 44) todo.push_back([this] { body_.make(number, mid); });
        else if (core < 0 || lastDRS != mid.drs) todo.push_back([this] { clear(shell, 3900000); body(shell, mid); aero(shell, mid); });
        for (int j = 0; j < int(cabin.size()); ++j) todo.push_back([this, j] {
            const Pose& q = j == 0 ? open : (j == 2 ? close : mid);
            Pose readout = mid; readout.steer = q.steer; readout.paddleUp = q.paddleUp; readout.paddleDown = q.paddleDown;
            Scene& c = cabin[size_t(j)]; clear(c, 1800000);
            cockpit(c, readout);
            {driver_head::HeroSeat mount;pilot(c, q);}
            stage::seat(c);
        });
        for (int j = 0; j < keys(); ++j) todo.push_back([this, j] { gear.key(number, j); });
    }
    // The hero's chassis is mounted first, as before, so a camera riding on it keeps its instance index.
    template <class R> void install(R& r, std::vector<Instance>& instances) {
        if (!live) return;
        const auto mount = [&](int id) { instances.emplace_back(id, bh::onRoad(open), bh::onRoad(close)); };
        const auto load = [&](int& slot, const auto& geom) { if (slot < 0) slot = r.addScene(geom); else r.updateScene(slot, geom); };
        if (number == 44) {
            if (core < 0 || lastDRS != mid.drs) { load(core, shell); lastDRS = mid.drs; shell = Scene{}; }
            mount(core);
            load(controls, cabin); mount(controls);
        } else body_.install(r, mount);
        gear.install(r, mount);
        for (std::string* n : {&body_.note, &gear.note}) if (!n->empty()) { std::cout << "SPLIT " << number << ' ' << *n << '\n'; n->clear(); }
    }
};

// Replaces the Director's GARAGE loop. One car after another; each car's test poses run side by side.
inline void warm(std::vector<Entry>& roster) {
    for (Entry& e : roster) if (e.number != 44) {
        e.body_.learn(e.number, bh::pose(e.number, 0));
        std::cout << "GARAGE " << e.number << " tris=" << e.body_.cut.total << " fixed=" << e.body_.cut.lifted << std::endl;
    }
    if (wheelsToo()) std::cout << "GARAGE wheels tris=" << wheelCut().total << " not spinning=" << wheelCut().lifted << std::endl;
}

}  // namespace bh::split
