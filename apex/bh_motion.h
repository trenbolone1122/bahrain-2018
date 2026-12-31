#pragma once
// Bahrain 2018, end of lap 4 into lap 5: where every car is, on one shared clock.
//
// t = seconds since car 44's front axle crossed the finish line. Clip frames are turned into t by
// bh::raceTime(frame) in bh_camera.h and nowhere else; the onboard replay maps to the same t.
// World: finish line at the origin, +X travel, +Y driver's left, +Z up, metres. Angles in radians.
//
// This is an authored reconstruction. Official: the finish-line gaps and finish-line speeds. Everything
// else is read from the footage or modelled, because the archives hold no race telemetry for this lap.
#include "optix_api.h"
#include <utility>
#include <vector>

namespace bh{

// Pose::pos is the front axle centre projected on the road. heave, pitch and roll are motion of the
// sprung body only (pitch > 0 nose up, roll > 0 left side up); a car built as one mesh should zero them
// so the tyres stay on the road. spinF and spinR keep growing with t. frontL and frontR are the road
// wheel angles, steer is the steering wheel, left positive. Out of range, t is clamped to motionRange().
// Throws std::invalid_argument for a number that is not in cars().
Pose pose(int number,double t);

// True when this car's position at t is backed by the footage, or lies on a short continuation of it.
// It says nothing about whether the car is in frame or whether a model exists: check rivalReady(number)
// too. False means do not draw the car, even though pose() still answers.
bool active(int number,double t);

const std::vector<int>& cars();                 // every car with a path, focal four first: 44 31 27 14 10 20 28 55 9 18 8 2 35 11
std::vector<int> carsAt(double t);              // the ones with active(number,t), same order
std::vector<int> carsBetween(double t0,double t1);      // active at any time in a shot: what to load for it
std::pair<double,double> motionRange();         // first and last t with a path

// Underbody sparks, 0 = none, 1 = the fullest plume seen in the clip. Read from the footage.
float sparkLevel(int number,double t);

// Locked-tyre smoke at the front wheels, 0 to 1. Read from the footage.
float lockLevel(int number,double t);

// Road coordinates of the front axle: s along the centre line from the finish line, d to the driver's left.
struct Place{double s,d;};
Place place(int number,double t);

// Use this for every car and everything riding on one, in place of Xform::car(pose). It is Xform::car with the
// whole car, wheels included, first laid on the road slope at pose.pos. On flat ground, up to turn 3, the two are
// identical. The slope is deliberately not in Pose::pitch, because the wheel rig cancels pitch to keep the tyres
// flat on the car's own ground plane.
Xform onRoad(const Pose& p);
}
