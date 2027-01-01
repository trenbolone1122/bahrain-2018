// Full numbered rival body, anonymous helmet/opaque visor, physical wheel
// sets and the authored part ranges.  Never enter the four-car CLI or rig.
#include "parts.h"
#include "bh_tyre.h"
#include "rival_cars.h"
#include <cstdlib>

int main(int argc, char** argv) {
    try {
        if (argc == 2 && std::string(argv[1]) == "--paint") {
            garage::bake();
            return 0;
        }
        garage::require(argc == 4, "Usage: emit NUMBER COMPOUND OUTPUT_DIR|--audit");
        const auto n = std::stoi(argv[1]);
        constexpr int field[] = {10,20,28,55,9,18,8,2,35,11};
        garage::require(std::find(std::begin(field),std::end(field),n) != std::end(field)
                        && rivalReady(n), "No full numbered traffic model");
        const char* ink = compoundFor(n) == Compound::Soft ? "Soft" : "Supersoft";
        garage::require(ink == std::string(argv[2]), "Dry tire disagrees with bh_tyre.h");
        if (const auto* z = std::getenv("WHEEL_Z"))
            garage::require(std::atof(z) == 0, "WHEEL_Z must be unset or zero");
        garage::Output out(argv[3]);
        garage::core(out, n);             // rivalCore, neutral insert, exact parts
        garage::corners(out, n);          // rivalWheels, loaded envelopes, wet carving
        garage::require(out.fixed > 1000000 && out.dry > 300000 && out.wet > 300000,
                        "Incomplete traffic geometry");
        std::cout << "Traffic " << n << " (" << ink << "): model " << out.fixed
                  << ", dry " << out.dry << ", wet " << out.wet << " triangles\n";
    } catch (const std::exception& e) {
        std::cerr << "Traffic geometry: " << e.what() << '\n';
        return 1;
    }
}
