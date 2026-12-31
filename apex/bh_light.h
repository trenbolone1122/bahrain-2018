// Floodlighting of the main straight and Turns 1 to 4. Metres, linear RGB. Owner: lighting_artist (bh_light.cpp).
#pragma once
#include "scene.h"
#include "bh_track.h"
#include <vector>
namespace bh{
// One floodlight mast. (x, y) is its foot, head the height of the middle of the lamp block above the ground there.
struct Mast{const char* id;float x,y,head;int rows,cols,extra;float gain;};
// Bent lamp arm on a pit roof. foot is on the roof, tip carries the lamps.
struct RoofArm{V foot,tip;int rows,cols;float gain;};
const std::vector<Mast>& masts();
const std::vector<RoofArm>& roofArms();
constexpr V LAMP_COLOR{.97f,1.f,1.04f};     // near neutral, as the clip shows it. Lamp type and kelvin are not published
constexpr float LAMP_RADIANCE=1400,LAMP_HALF=.25f;
void light(Scene&);
}
