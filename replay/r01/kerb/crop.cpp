// CPU test fixture only. Capture the untouched native triangles near T1/T2
// through the same deduplicating bridge as replay/r01/track/capture.cpp.
#include "bh_track.h"
#include "bridge.h"
#include <algorithm>
#include <filesystem>
#include <iostream>

namespace bh {
void track(Scene&);
void surface(Scene&);
}

namespace fs = std::filesystem;
void capture(const fs::path& path, void (*builder)(Scene&), bool pavement) {
    Scene scene;
    builder(scene);
    auto skip = [&](const Tri& t) {
        const int kind = scene.mats[t.mat].finish;
        if (pavement && kind != ROADPAINT && kind != RUNOFF) return true;
        if (!pavement && kind != ASPHALT && kind != RUNOFF && kind != TURF) return true;
        auto near = [](V p) {
            return p.x > 669 && p.x < 726 && p.y < -31 && p.y > -96;
        };
        if (!near(t.a.p) && !near(t.b.p) && !near(t.c.p)) return true;
        if (kind != ASPHALT) return false;
        // Outer rows of the lane, not the whole 60-column sheet or apron.
        V p = t.a.p;
        if (std::abs(p.z-bh::ground(p.x,p.y)) > 1.e-5f) return true;
        float s = 780 - .63f*(p.x-695) - .78f*(p.y+58);
        for (int i=0; i<6; ++i) {
            const auto r = bh::road(s);
            s += dot(p-r.p,r.forward);
        }
        const auto r = bh::road(s);
        return dot(p-r.p,r.left) < r.wl-.52f;
    };
    auto& tri = scene.tris;
    tri.erase(std::remove_if(tri.begin(), tri.end(), skip), tri.end());
    if (tri.empty() || fs::exists(path)) throw std::runtime_error("empty or existing crop");
    std::cout << path.filename() << ": " << tri.size() << " triangles\n";
    bridge::write(scene,path.string());
}

int main(int argc, char** argv) {
    if (argc != 2) return 1;
    const fs::path folder(argv[1]);
    capture(folder/"Pavement.bhs", bh::surface, true);
    capture(folder/"Circuit.bhs", bh::track, false);
}
