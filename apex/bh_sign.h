#pragma once
// Trackside signage. sign() is fixed for the whole film. display() is the lit picture on the big screen by the pit
// entry and on the Turn 1 screen, a small scene of its own; rebuild it when displayKey(t) changes, which is on many frames
// while the Turn 1 picture moves. t is race time as in bh_camera.h.
#include "scene.h"
namespace bh {
void sign(Scene&);
void display(Scene&, double t);
int displayKey(double t);   // pit screen (0 Pirelli, 1 white advert that cannot be read in the clip, 2 DHL) + 3 * step of the Turn 1 loop
}
