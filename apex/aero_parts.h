#pragma once
// Named parts of aero(), so other modules never have to find them by position.
// Indices count from the first triangle aero() adds to the scene and are the same for every pose.
#include "scene.h"

namespace aero_parts {
enum Part : unsigned char {
    OTHER,            // cascades, canards, strakes under the front wing, nose cape, gurneys, separators, screws
    FRONT_MAIN,       // two-piece outboard main plane
    FRONT_FLAP,       // the five elements behind it
    FRONT_NEUTRAL,    // centre section
    FRONT_PLATE,      // endplate and the tube along its foot
    FRONT_PYLON,
    REAR_MAIN,
    REAR_FLAP,        // flap skin only; moves with DRS
    REAR_PLATE,       // endplate and the strakes hanging where it narrows
    REAR_MOUNT,       // mast, legs, actuator pod with its strut and rod, flap brackets
    T_WING,           // blade and its fin
    FLOOR,            // floor, plank, splitter and its stay, edge fences
    DIFFUSER,
    BARGEBOARD,       // boards, footplates, boomerang, shelf on the tub, sidepod vanes
    OVERLAY,          // lettering, stripes, paint films and ply patches lying over a panel
};
Part of(size_t i);

// Rear flap section on the centre line with the DRS closed, and its half span. n leaves the painted face,
// ahead and up; a surface normal with dot(normal, n) > 0 is on that face, otherwise on the bare back.
// The trailing edge is notched by 24 mm at y = 0. The notch fades out by |y| = .095, and outboard of that the
// skin runs 24 mm past te along the same chord line, to x -4.2225, z .8860.
struct Panel { V le, te, n; float half; };
Panel rearFlap();
}
