// Writes the picture's own car tracks and cameras for the sound: what is drawn is what is heard.
// Links apex/bh_motion.cpp, and apex/bh_camera.cpp with -DWITH_LENS. usage: bh_audio_state out_prefix
// live_s = race time + FINISH_FRAME / 50, one unbroken clock; clip frames reach it through raceTime() only.
#include "../apex/bh_motion.h"
#include "../apex/bh_camera.h"
#include <cstdio>
#include <iostream>
#include <string>
int main(int argc, char** argv) try {
    if (argc != 2) return 2;
    const std::string out = argv[1];
    std::FILE* f = std::fopen((out + "_cars.csv").c_str(), "w"); if (!f) return 3;
    std::fprintf(f, "car,live_s,active,s,d,x,y,yaw,speed,rpm,gear,throttle,brake,spark,lock,paddle_up,paddle_down\n");
    const auto range = bh::motionRange();
    for (int car : bh::cars()) for (int i = -330; i <= 4600; ++i) {     // 200 Hz on the live clock
        const double live = i / 200., t = live - bh::FINISH_FRAME / bh::CLIP_FPS;
        if (t < range.first || t > range.second) continue;
        const Pose p = bh::pose(car, t); const auto q = bh::place(car, t);
        std::fprintf(f, "%d,%.3f,%d,%.4f,%.4f,%.4f,%.4f,%.5f,%.4f,%.1f,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n", car, live, int(bh::active(car, t)), q.s, q.d,
            p.pos.x, p.pos.y, p.yaw, p.speed, p.rpm, p.gear, p.throttle, p.brake, bh::sparkLevel(car, t), bh::lockLevel(car, t), p.paddleUp, p.paddleDown);
    }
    std::fclose(f);
#ifdef WITH_LENS                                   // needs apex/bh_camera.cpp
    f = std::fopen((out + "_lens.csv").c_str(), "w"); if (!f) return 3;
    std::fprintf(f, "frame,ex,ey,ez,tx,ty,tz,vfov\n");
    for (int n = 0; n < 1096; ++n) {
        const Camera c = bh::lens(n, bh::raceTime(n, false), 0, false);
        std::fprintf(f, "%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.5f\n", n, c.eye.x, c.eye.y, c.eye.z, c.target.x, c.target.y, c.target.z, c.vfov);
    }
    std::fclose(f);
#endif
    std::printf("tracks for %zu cars, race time %.2f to %.2f s\n", bh::cars().size(), range.first, range.second);
} catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
