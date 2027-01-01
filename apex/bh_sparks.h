#pragma once
// Titanium skid-block sparks for the run to Turn 1. Burst times, sides and strengths were read from the clip (live frames
// 236-292 and 312-526, and the onboard replay of the same moments). Speeds, burn times and particle counts are authored to match it.
// The replay also has five one-frame splashes at car 44's own front wheels (replay 1204, 1205, 1208, 1219, 1220). Their frames and
// directions were read from the clip; their source, height and speed are authored. Only sparksRiding draws them.
//
// Each spark is one or more solid streaks: the stretches of its path where it flares while the shutter is open. Streaks
// already hold the motion blur, so the scene needs one key, never several. Triangle count changes every frame: use addScene once, then updateScene.
// The scene is empty when nothing burns, and addScene refuses an empty scene, so skip the instance on those frames.
// No area lights, and neighbouring triangles never start at the same corner, so the renderer never promotes a spark to a
// sampled light.
//
//   Trackside shots:  bh::sparks(s, t, shutter);                 Instance(id)
//   Onboard replay:   bh::sparksRiding(s, t, shutter, open, close);  Instance(id, open, close)
//                     with the same open and close as the car the camera rides on. The world version would be blurred a
//                     second time by the camera's own movement, about 0.85 m per 1/100 s.
#include "scene.h"
#include "optix_api.h"

namespace bh {
void sparks(Scene& s, double t, double shutter);      // world axes
void sparksRiding(Scene& s, double t, double shutter, const Xform& open, const Xform& close);   // axes of the carrying car
int sparkCount(double t);                             // sparks alight at t, for checks and logs

// Tyre smoke from car 31's front left lock-up into Turn 1 (bh_smoke.cpp), added to film.hdr after the render and before the
// lens and tone pass. Needs keepHdr. Trackside cameras only; returns at once when there is no smoke at t.
void smoke(Film& film, const Camera& lens, double t, double shutter);
float smokeDensity(V p, double t);                    // extinction per metre at a world point, for checks; leaves out the billow noise
}
