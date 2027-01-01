#pragma once
// Surroundings of the Bahrain circuit. Owner: city_artist (bh_env.cpp, bh_env_data.h). Static; build once.
//   bh::environment(world);                                   // everything except palms, trees and shrubs
//   auto green=bh::plants(gpu);                               // those, as placed copies of full meshes
//   inst.insert(inst.end(),green.begin(),green.end());
// Plants have one detail level at every distance: no cards, no simplified versions, nothing moves.
#include "scene.h"
#include "optix_api.h"
namespace bh{
void environment(Scene&);
struct PlantPart{int model;Xform transform;};
int plantModels();
const Scene& plantModel(int model);              // built on first use, then cached
const std::vector<PlantPart>& plantParts();      // fixed list, same order every time
inline std::vector<Instance> plants(OptixRenderer& gpu){
    std::vector<int> id;std::vector<Instance> out;for(int i=0;i<plantModels();i++)id.push_back(gpu.addScene(plantModel(i)));
    for(const auto& p:plantParts())out.emplace_back(id[p.model],p.transform);return out;}
}
