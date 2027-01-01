#include "parts.h"
#include "bh_tyre.h"
#include <cstdlib>

int main(int argc, char** argv) {
    try {
        if (argc == 2 && std::string(argv[1]) == "--paint") {
            garage::bake();
            return 0;
        }
        garage::require(argc == 4, "Usage: emit ENTRY COMPOUND OUTPUT_DIR|--audit");
        const int car = std::stoi(argv[1]);
        garage::require(car == 44 || car == 14 || car == 31 || car == 27, "Not one of the four entries");
        const char* name = compoundFor(car) == Compound::Soft ? "Soft" : "Supersoft";
        garage::require(std::string(argv[2]) == name, "Compound disagrees with apex/bh_tyre.h");
        // The cockpit mount and the CAD pickup constants are a single contract.
        if (const char* z = std::getenv("WHEEL_Z"))
            garage::require(std::atof(z) == 0, "Unset WHEEL_Z before building cars");
        garage::Output out(argv[3]);
        std::cout << "Entry " << car << " | " << name << " | assembling all-detail source" << std::endl;
        garage::core(out, car);
        garage::corners(out, car);
        garage::require(out.fixed > 1000000 && out.dry > 300000 && out.wet > 200000,
                        "Incomplete car: unexpected triangle counts");
        std::cout << "Entry " << car << " | " << out.next << " assemblies | triangles common="
                  << out.fixed << " dry=" << out.dry << " wet=" << out.wet
                  << (out.audit ? " | no-file encoding audit" : " | indexed") << std::endl;
    } catch (const std::exception& e) {
        std::cerr << "Car export: " << e.what() << '\n';
        return 1;
    }
}
