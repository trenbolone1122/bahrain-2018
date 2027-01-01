// The same paint functions as analysis/bh_body_bake.cpp, but in a private
// build directory; neither the legacy maps nor the legacy renderer are touched.
#include "parts.h"
#include "body.cpp"

Scene garage::tailProbe() {
    Scene s;
    vehicle::buildTail(s,vehicle::materials(s));
    return s;
}

void garage::bake() {
    using namespace vehicle;
    fs::create_directories("assets");
    bakeTub();
    bakeCover();
    bakeAirbox();
    for (const char* f : {TUBMAP, COVERMAP, AIRMAP}) {
        const int side = f == AIRMAP ? AIRTEX : TEX;
        const size_t wanted = 3ull * side * side +
                              std::snprintf(nullptr, 0, "P6\n%d %d\n255\n", side, side);
        require(fs::file_size(f) == wanted, std::string("Incomplete paint texture: ") + f);
        std::cout << "Artwork " << f << " " << wanted << " bytes" << std::endl;
    }
}
