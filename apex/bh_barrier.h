// Barriers, debris fences, pit wall and gates of the main straight and Turns 1 to 3. All lengths in metres.
#pragma once
#include "scene.h"
#include "bh_track.h"
namespace bh{
// Offsets run sideways from the centreline of road(s), positive to the driver's left. side is +1 for left, -1 for right.
struct Face{bool wall=false;float off=0,base=0,top=0;bool fence=false;float mesh=0,fenceTop=0,pitch=4;};
// Left fence on the straight, 1.22 m behind the rail face. Up to s 63: straight to 2.95 m, tip at 3.38 m. After that: straight to 5.50 m, tip at 5.95 m, .68 m
// nearer the track. Pit wall 1.45 m high and .40 m thick, front face at PIT_WALL_Y; its fence stands .35 m behind the face, top at 3.28 m. fenceTop is the top of
// the straight part. In an opening fence is false, also where the fence carries on overhead; see pitOpenings().
Face barrierFace(float s,int side);                          // straight only; wall is false in a gate or gap and beyond the straight
// Points along the track-side face of a named line, outside of the circuit on the left of its direction. Empty if there is no such line.
// STRAIGHT_L0 to _L4, PIT_WALL, PIT_ENTRY _E, PIT_EXIT, T1_SIDE, T1_OUTER_0 _1, T2_OUTER_0 to _2, T2_OUTER_N, T3_EXIT, T1_INNER_0 _1, T2_INNER, LINK_BEND_0, LINK_WEST _STUB _EAST, T3_INNER_0, T3_INNER_E.
// Outside Turn 2, from the service road opening on: T2_OUTER_N (grey belting), T2_OUTER_2 (yellow boards), orange block, T2_OUTER_1 (yellow boards). Boards are 1.13 m high.
const std::vector<V>& barrierLine(const std::string&name);
struct Opening{float s0,s1,top=99;};                         // openings in the fence on the pit wall. top: the fence carries on above this height; left out, it is open all the way up
void barrierOpenings(std::vector<Opening> list);             // call before barrier() to replace the list
const std::vector<Opening>& pitOpenings();                   // the list in use
float pitWallEnd();                                          // s of the wall's far end
void barrier(Scene&);
}
