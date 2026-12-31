#pragma once
// Resolved water thrown by the tyres in the wet version of the onboard shot. Fine aerosol is bh::mist().
#include "optix_api.h"
namespace bh {
// Adds the jets, sheets and beads to film.hdr, before exposure. t is scene time at mid-shutter, shutter in scene seconds.
// Needs keepHdr (hdr and depth). wetness 0 returns at once and leaves the film untouched; 1 is a fully wet track.
void ejecta(Film& film, const Camera& lens, double t, double shutter, float wetness);
}
