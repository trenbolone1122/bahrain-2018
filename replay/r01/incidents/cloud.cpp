// Reuse the native continuous puff field, NOT the original image operation.
// Separate translation unit: the two Apex sources have private Dice etc.
#include "capture.h"
#define pose smokePose
#include "bh_smoke.cpp"
#undef pose

namespace bh {
void captureCloud(double t, int key, std::vector<Sample>& out) {
    // The source's stratified birth times are strictly increasing; cloud()
    // always yields a prefix in birth order. IDs persist through the wake.
    int id = 0;
    for (const auto& p : cloud(t))
        out.push_back({key, id++, 31, 2, p.c.x, p.c.y, p.c.z, p.sigma, p.tau});
}
}
