#pragma once
// Named parts of cockpit(), so other modules never have to find them by position.
// Everything here is in the unshifted cabin coordinates that cockpit() writes.
//
// cockpit() writes, in this order: fixed parts, steering wheel, shift paddles, display and lamps.
// Fixed parts and their tags do not depend on the pose. Tags are indexed from the first triangle
// cockpit() adds to the scene. Triangles past fixed().size() belong to the wheel group.
#include "scene.h"

namespace cockpit_parts {
enum Part : unsigned char {
    OTHER,            // coaming, tub liner, seat, headrest
    COLUMN_COWL,      // cover over the steering column with its sockets and gaiter
    HALO_HOOP,        // tube from one rear leg round the front to the other
    HALO_POST,        // front post
    HALO_REAR_LEG,    // both ends of the same tube, behind LEG_X
    HALO_FITTING,     // joints, screws, foot plates, flow fence, accent line
    MIRROR_SHELL, MIRROR_GLASS,
    MIRROR_TRIM,      // rim, bezel, backing and accent band
    MIRROR_MOUNT,     // inboard mounts
    OWN_PRINT,        // lettering that belongs to this car only
};
constexpr float LEG_X = -1.98f;   // the hoop turns into the rear leg behind this station

const std::vector<unsigned char>& fixed();                 // one Part per fixed triangle
inline Part of(size_t i) { return i < fixed().size() ? Part(fixed()[i]) : OTHER; }

// Halo tube, left rear foot round the front to the right rear foot. out and up are unit axes of the
// section: a surface normal with dot(n, up) > dot(n, out) is on the top band, otherwise on the face.
struct HaloPoint { V centre, out, up; float halfWidth, halfHeight; };
const std::vector<HaloPoint>& haloLine();

// Mirror shell. side is +1 for the driver's left (+y) and -1 for the right. half is along the shell's
// own axes: forward, sideways, up. strut lies on the shell surface, low on the outboard end.
struct MirrorPlace { V centre, forward, sideways, half, strut; };
MirrorPlace mirror(float side);
}
