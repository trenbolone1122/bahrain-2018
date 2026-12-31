#pragma once
// Spectators as full-mesh instances. No LOD, no cards. Placements are fixed along the lap; only heads and, slightly, torsos move with t.
//   std::vector<int> id(crowdKinds(),-1);
//   for(auto& q:crowdNear(path,t)){ if(id[q.kind]<0) id[q.kind]=r.addScene(crowdScene(q.kind));
//       inst.push_back({id[q.kind], Xform::rigid(q.pos.x,q.pos.y,q.pos.z,q.yaw,q.pitch,q.roll)}); }
// A person is three instances: legs, upper body, head. For one `middle` the list keeps its length and order.
#include "scene.h"
#include <algorithm>

// ---- Seats: filled in by the stand builders ----
struct CrowdSeat{
    V pos;          // seated: centre of the pan's top surface, under the hips. standing: tread surface under the feet
    float yaw;      // direction the person faces, radians about +Z, 0 = +X
    int block;      // stand number, unique within the function that adds it
    int row,col;    // stable integers inside the block; neighbours differ by 1
    int stand=0;    // 1 = standing place
};
constexpr float CROWD_PAN=.44f;     // pan top above the tread where the feet rest; every seat uses this
// Append every seat along the whole lap, independent of t, always in the same order. t is only a hint for logging.
// Leave seats out where a post, stair or rail is in the way. Do not thin them out: crowd.cpp leaves a fixed 3% empty.
void standsSeats(const Path&,double t,std::vector<CrowdSeat>&);     // stands_artist
void baySeats(const Path&,double t,std::vector<CrowdSeat>&);        // bay_artist

// The one rule for what is drawn, for people and for chairs: a block is there whole or not at all.
// lo and hi bound the seat positions of every seat in the block. Chair builders call this with the same box, so nobody sits on air
// and no stand stops half way. The horizon takes in the whole circuit; lower it here only, and both follow.
constexpr float SEAT_HORIZON=1500.f;    // metres from the car's path within 10 s of `middle`
inline bool seatBlockShown(const Path& path,double middle,V lo,V hi){
    if(path.frames.empty())return false;
    const double a=path.frames.front().t,b=path.frames.back().t;
    for(int i=-20;i<=20;i++){
        V q=path.at(std::min(std::max(middle+.5*i,a),b)).pos;
        float x=std::max({lo.x-q.x,0.f,q.x-hi.x}),y=std::max({lo.y-q.y,0.f,q.y-hi.y});
        if(x*x+y*y<SEAT_HORIZON*SEAT_HORIZON)return true;
    }
    return false;
}

// ---- People: crowd.cpp ----
struct CrowdAt{int kind;V pos;float yaw,pitch=0,roll=0;};            // unit scale, Xform::rigid(x,y,z,yaw,pitch,roll)
int crowdKinds();
const Scene& crowdScene(int kind);                                  // built on first use, then cached
void crowdWarm(int threads=0);                                      // optional: builds all kinds in parallel, 0 = all cores
std::vector<CrowdAt> crowdNear(const Path&,double middle,double t); // middle picks who is present, t turns the heads
inline std::vector<CrowdAt> crowdNear(const Path& p,double t){return crowdNear(p,t,t);}
