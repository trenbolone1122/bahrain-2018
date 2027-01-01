// Binary stream of native kinematic data, not geometry. This reads only the
// original traffic splines and corner model. SI; little-endian doubles.
#include "parts.h"
#include "bh_motion.h"
#include "bh_track.h"
#include "wheels.cpp"

namespace {
void scalar(double x) {
    if (!std::isfinite(x)) throw std::runtime_error("Non-finite traffic sample");
    std::cout.write(reinterpret_cast<const char*>(&x), sizeof x);
}
void vector3(V p) { scalar(p.x); scalar(p.y); scalar(p.z); }
V apply(const Xform& m, V p) {
    V q;
    for (int i=0; i<3; ++i) {
        const double* r = m.m + 4*i;
        q[i] = float(r[0]*p.x + r[1]*p.y + r[2]*p.z + r[3]);
    }
    return q;
}

void sample(int n, double t) {
    const Pose p = bh::pose(n,t);
    const Xform m = bh::onRoad(p);
    scalar(t); scalar(bh::active(n,t)); vector3(p.pos);
    scalar(p.speed); scalar(p.steer); scalar(p.spinF); scalar(p.spinR);
    scalar(p.frontL); scalar(p.frontR); scalar(p.heave); scalar(p.pitch);
    scalar(p.roll); scalar(p.drs); scalar(p.yaw);
    for (double value : m.m) scalar(value);
    // Wheel frames cancel body pitch, roll and heave. Put their hubs on the
    // actual local tangent plane in author.py, NOT at a rotating flat spot.
    vector3(WHEELS::Corner(p,false,1).dirToCar({0,0,1}));
    for (bool rear : {false,true}) for (int side : {1,-1}) {
        WHEELS::Corner c(p,rear,side);
        const float shift = garage::LOADED[rear] - c.hub.o.z;
        c.hub.o.z += shift;
        c.lift += shift;
        const V hub = c.car(c.hub.o);
        vector3(hub);
        // The mesh was already mirrored for the right side by corners.cpp.
        // Undo that reflection on the local basis, not on wheel spin.
        vector3(c.car.dir(c.hub.x));
        vector3(c.car.dir(c.hub.y)*float(side));
        vector3(c.car.dir(c.hub.z));
        const V w = apply(m,hub);
        scalar(bh::ground(w.x,w.y));
        vector3(bh::groundNormal(w.x,w.y));
        // Same outer endpoints and steering rules as WHEELS::emitLinks.
        auto outer = [&](V g, bool turns) {
            if (turns) g = c.steered(g);
            g.z += c.lift;
            return c.toCar(g);
        };
        for (const auto& l : rear ? WHEELS::REAR_LINKS : WHEELS::FRONT_LINKS)
            vector3(outer(l.out,l.steers));
        if (rear) {
            vector3(outer({-3.725f,.6038f,.330f},false));
            const V exit = outer({-3.760f,.5588f,.440f},false);
            vector3(exit); vector3(exit);
        } else {
            const V exit = outer(WHEELS::FRONT_HOSE,true);
            vector3(exit); vector3(exit+V{-.010f,0,0}); vector3({});
        }
    }
}
}

int main(int argc,char** argv) {
    try {
        static_assert(sizeof(double) == 8);
        std::ios::sync_with_stdio(false);
        std::cin.tie(nullptr);
        garage::require(argc == 2, "Usage: pose NUMBER < seconds.f64 > poses.f64");
        const auto n = std::stoi(argv[1]);
        const auto& ids = bh::cars();
        garage::require(std::find(ids.begin()+4,ids.end(),n) != ids.end(), "Not traffic");
        const auto range = bh::motionRange();
        double t;
        while (std::cin.read(reinterpret_cast<char*>(&t),sizeof t)) {
            garage::require(t>=range.first && t<=range.second, "Traffic outside motion range");
            sample(n,t);
        }
        garage::require(std::cin.eof() && !std::cin.gcount() && bool(std::cout),
                        "Incomplete traffic stream");
    } catch (const std::exception& e) {
        std::cerr << "Traffic motion: " << e.what() << '\n';
        return 1;
    }
}
