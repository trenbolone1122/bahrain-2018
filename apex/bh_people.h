#pragma once
// Spectators and pit people for Bahrain, as full-mesh instances. No LOD, no cards.
//   std::vector<int> id(bh::fanModels(),-1);
//   for(auto& f:bh::fans(t,car)){ if(id[f.model]<0){id[f.model]=r.addScene(bh::fanModel(f.model));bh::dropFanModel(f.model);} inst.push_back({id[f.model],f.transform}); }
// Add models as they turn up in the list: some of the prepared ones may not be used.
// A person is three instances: legs, upper body, head. The list keeps its length and order for every t.
// World: finish line at the origin, +X travel, +Y driver's left, +Z up, metres.
#include "crowd.h"
#include "optix_api.h"
#include <functional>
namespace bh{
enum PitRole{PIT_CREW=0,PIT_WALL=1,PIT_MARSHAL=2,PIT_FIRE=3,PIT_GUEST=4};
struct PitSpot{
    V pos;          // floor under the feet; with sit=1 the centre of the seat's top surface, .44 m above where the feet rest
    float yaw;      // direction the person faces, radians about +Z, 0 = +X
    int role;       // PitRole
    int team;       // 0-9, see the colour table in bh_people.cpp; -1 = none
    int sit;
};
void standSeats(std::vector<CrowdSeat>&);       // bh_stands.cpp: every usable seat, always in the same order
void pitSpots(std::vector<PitSpot>&);           // pit lane builder: one entry per person, nobody is left out

struct Fan{int model;Xform transform;};
int fanModels();
const Scene& fanModel(int model);               // built on first use, then kept
void dropFanModel(int model);                   // frees the host copy once it is on the GPU; the next fanModel builds it again
void warmFanModels(const std::vector<Fan>&,int threads=0);      // optional: builds the models in this list in parallel
// car = position of the car people watch at a given time. Without it heads stay near the direction of the seat.
std::vector<Fan> fans(double t=0,const std::function<V(double)>& car={});
}
