// CPU geometry only. Compile with scene.cpp, bh_barrier.cpp and bh_sign.cpp.
// Call the original displayKey/display builders, never an image renderer.
#include "bridge.h"
#include "bh_barrier.h"
#include "bh_sign.h"
#include <iostream>
#include <stdexcept>
#include <string>

int main(int argc, char** argv) try {
    // One invocation evaluates the complete clock from the camera CSV.
    if (argc == 2 && std::string(argv[1]) == "keys") {
        double t;
        while (std::cin >> t) std::cout << bh::displayKey(t) << '\n';
        if (!std::cin.eof()) throw std::runtime_error("Invalid race seconds");
        return 0;
    }
    if (argc != 4) throw std::runtime_error("capture keys | capture Pit|Edition|Both SECONDS OUT.bhs");
    const std::string panel = argv[1];
    const double t = std::stod(argv[2]);
    if (!std::isfinite(t) || (panel!="Pit" && panel!="Edition" && panel!="Both"))
        throw std::runtime_error("Invalid capture request");
    if (bh::barrierLine("T1_SIDE").size()<2)
        throw std::runtime_error("Missing Turn 1 rail; do not use the synthetic fallback");
    Scene s;
    bh::display(s,t);
    if (!s.lights.empty() || !s.textures.empty()) throw std::runtime_error("Unexpected display sources");
    // Both drawings have already been lifted onto the original ground. Split
    // whole triangles, preserving order, vertex data and world coordinates.
    std::size_t pit=0, edition=0;
    for (const Tri& tri : s.tris) {
        const auto x = {tri.a.p.x, tri.b.p.x, tri.c.p.x};
        if (std::max(x) < 0) ++pit;
        else if (std::min(x) > 720) ++edition;
        else throw std::runtime_error("Unclassified display triangle");
    }
    if (!pit || !edition) throw std::runtime_error("Missing panel");
    if (panel!="Both") {
        auto remove = [&](const Tri& tri) { return (tri.a.p.x < 0) != (panel=="Pit"); };
        s.tris.erase(std::remove_if(s.tris.begin(),s.tris.end(),remove),s.tris.end());
    }
    bridge::write(s,argv[3],bridge::Options{262144,0});
    std::cout << bh::displayKey(t) << ' ' << pit << ' ' << edition << '\n';
    return 0;
} catch (const std::exception& error) {
    std::cerr << "Display: " << error.what() << '\n';
    return 1;
}
