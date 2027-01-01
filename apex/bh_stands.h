#pragma once
// Bahrain grandstands: main stand with its fabric roof and wind towers, Turn 1 stand, three University stands.
// Full meshes as instances. No LOD, no cards, nothing moves.
//   bh::standPartsInstanced=true;                    // before bh::stands() is called
//   std::vector<int> id(bh::standModels(),-1);
//   for(auto& p:bh::standParts()){ if(id[p.model]<0) id[p.model]=r.addScene(bh::standModel(p.model)); inst.push_back({id[p.model],p.transform}); }
// bh::stands(world) always adds the lamps. With the flag left false it also bakes the structure into the world, without the chairs.
// Spectator seats: bh::standSeats(), declared in bh_people.h.
#include "scene.h"
#include "optix_api.h"
namespace bh{
struct StandPart{int model;Xform transform;};
inline bool standPartsInstanced=false;
int standModels();
const Scene& standModel(int model);              // built on first use, then cached
std::vector<StandPart> standParts();             // fixed list, same order every time
struct StandOutline{const char* name;V corner[4];float top;};   // what stands on the ground; the main roof also overhangs, from y 17.1 and west to x 19, some 20 m up
std::vector<StandOutline> standOutlines();
void stands(Scene&);
}
