// Export car 44 on the replay clock. The overlay uses right-positive degrees.
#include "../apex/bh_camera.h"
#include "../apex/bh_motion.h"
#include <cstdio>
int main() {
    for (int f=1170;f<=1545;++f) {
        const Pose p=bh::pose(44,bh::raceTime(f,true));
        std::printf("car44 %d %.3f %d %.3f\n",f,p.speed*3.6,p.gear,-p.steer*180/PI);
    }
}
