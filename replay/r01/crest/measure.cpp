// Read the authored road and fitted traffic. No scene export, matrix
// replacement, surface deformation or image generation.
#include "bh_camera.h"
#include "bh_motion.h"
#include "bh_track.h"
#include <cstdio>

namespace {
void write(double d) { std::fwrite(&d, sizeof(double), 1, stdout); }
void point(V p, double lift=0) {
    write(p.x); write(p.y); write(bh::ground(p.x, p.y)+lift);
}
}

int main() {
    static_assert(bh::SHOT_START[bh::T3_LONG]==960 && bh::WIPE_COVER_FIRST==1094);
    static_assert(bh::STEP==.5);
    // S5 inner and outer white edges per bh_surface.cpp::surface().
    for (int i=900*8;i<=1360*8;i++) {
        double s=i/8.;
        const auto r=bh::road(s);
        write(s); point(r.p); write(r.left.x); write(r.left.y);
        write(r.wr); write(r.wl);
        for (float d : {-r.wr+.22f, -r.wr, r.wl-.13f, r.wl})
            point(r.p+r.left*d, .003);
    }
    for (int n=960;n<1094;n++) {
        const double t=bh::raceTime(n);
        for (int car:bh::carsAt(t)) {
            const auto spot=bh::place(car,t);
            write(n); write(t); write(car); write(spot.s); write(spot.d);
            point(bh::pose(car,t).pos);
        }
    }
    return std::ferror(stdout) ? 1 : 0;
}
