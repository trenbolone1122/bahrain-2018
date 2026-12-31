// Tyre compounds for the 2018 Bahrain Grand Prix, and the tagged entry point to wheels().
//
// The compound changes one material colour, the sidewall markings. Triangles, their order and
// the material count are the same for every compound. Nothing here is global state, so cars can
// be built in parallel.
#pragma once
#include "scene.h"
#include <stdexcept>
#include <string>

enum class Compound { Medium, Soft, Supersoft };        // white, yellow, red

// Indices into the mats of the Scene that was passed in.
struct WheelMats { int rim, rimEdge, accent, marking, axleEnd; };

// The two-argument wheels(Scene&, const Pose&) in scene.h is the hero car, on Soft.
WheelMats wheels(Scene&, const Pose&, Compound);

// Compound fitted as lap 5 begins, by race number, from the RaceFans stint table:
// https://www.racefans.net/2018/04/08/2018-bahrain-grand-prix-interactive-data-lap-charts-times-and-tyres/
// Cars 3 and 33 had already retired; they carry the last set they ran.
inline Compound compoundFor(int car) {
    switch (car) {
    case 9: case 11: case 14: case 18: case 35: case 44: return Compound::Soft;
    case 16: return Compound::Medium;                   // stopped early; sources differ on lap 3 or 4
    case 2: case 3: case 5: case 7: case 8: case 10: case 20: case 27: case 28: case 31: case 33: case 55: case 77:
        return Compound::Supersoft;
    }
    throw std::invalid_argument("no 2018 Bahrain compound for car " + std::to_string(car));
}
