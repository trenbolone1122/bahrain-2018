#pragma once
#include "bh_stands.h"
#include "bh_people.h"
#include <iostream>
namespace bh {
inline std::vector<Instance> architecture(OptixRenderer& gpu){
    std::vector<Instance> result;
    std::vector<int> ids(standModels(),-1);
    for(const auto& p:standParts()){
        int& slot=ids.at(p.model);
        if(slot<0)slot=gpu.addScene(standModel(p.model));
        result.emplace_back(slot,p.transform);
    }
    std::cout<<"SET stand instances="<<result.size()<<" variants="<<ids.size()<<std::endl;
    return result;
}
inline void spectators(OptixRenderer& gpu,std::vector<int>& ids,std::vector<Instance>& result,
                       const std::vector<Fan>& seated,bool first){
    if(first)warmFanModels(seated,8);
    for(const auto& p:seated){
        int& slot=ids.at(p.model);
        if(slot<0){slot=gpu.addScene(fanModel(p.model));dropFanModel(p.model);}
        result.emplace_back(slot,p.transform);
    }
    if(first)std::cout<<"SET spectator pieces="<<seated.size()<<" mesh variants="<<ids.size()<<std::endl;
}
}
