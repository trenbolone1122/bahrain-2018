#pragma once
// Traffic cars. Geometry is car-local (same axes as body()) and already reseated with stage::seat.
// Every function throws std::invalid_argument for a car that rivalReady() rejects; none of them draws a stand-in.
struct Scene; struct Pose;
bool rivalReady(int car);                                 // true once that car's body, livery and number have passed rival_test/gate.cpp
void rivalCore(Scene& s, const Pose& p, int car);         // everything except wheels, tyres, brakes and suspension
void rivalWheels(Scene& s, const Pose& p, int car);       // the wheels() assembly in this car's rim colour; same triangle and material count for every pose
void rival(Scene& s, const Pose& p, int car);             // both, in that order
