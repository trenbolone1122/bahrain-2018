#pragma once
// Native authoring bridge only. No renderer, USD runtime or CUDA dependencies.
#include "bh_camera.h"
#include "bh_motion.h"
#include "bh_sparks.h"
#include "bh_track.h"
#include <cstdint>

namespace bh {
Pose incidentPose(int car, double t);
bool incidentActive(int car, double t);
Pose smokePose(int car, double t);

// In process, and then on stdout to author.py: little-endian x86-64.
// kind=0/1: warm/hot skid chip, width is radius; kind=2: #31 tyre
// smoke, width is sigma and tau is the optical depth through its centre.
struct Sample {
    int32_t key, id, car, kind;
    float x, y, z, width, tau;
};
static_assert(sizeof(Sample) == 36);
void captureCloud(double t, int key, std::vector<Sample>& out);
}
