#pragma once
#include "../apex/sound/sound.h"
namespace apexsound {
// shut: strength of the pulses with the throttle closed, 1 = normal. near: 0 by the track, 1 for the microphone on the car.
Stereo renderFiredEngine(const Timeline&, uint64_t seed, int car, double shut, double near);
}
