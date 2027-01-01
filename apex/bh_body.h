#pragma once
// Bahrain exterior: race number artwork and the hooks other cars need when they reuse body().
// Geometry-only red paint. Baked artwork (nose number, cover, flanks) lives in assets/bh_*_v1.ppm; see analysis/bh_body_bake.cpp.
#include "scene.h"
namespace bh {
constexpr float NUMBER_RED[3]={.62f,.010f,.022f},LETTER_WHITE[3]={.801f,.821f,.823f};
inline bool samePaint(const Mat& q,const float* c){return q.tex<0&&q.finish==PAINT&&std::abs(q.color.x-c[0])<1e-4f&&std::abs(q.color.y-c[1])<1e-4f&&std::abs(q.color.z-c[2])<1e-4f;}
// Raised paint on the cover and fin: the race number, and the number together with the large sidepod lettering.
// A car in another livery should drop every triangle whose material passes raisedPaint().
inline bool numberPaint(const Mat& q){return samePaint(q,NUMBER_RED);}
inline bool raisedPaint(const Mat& q){return numberPaint(q)||samePaint(q,LETTER_WHITE);}
// Outline of one "4", height 1, y up. The counter runs the other way round so a non-zero fill leaves it open.
struct Four {float w;std::array<std::array<float,2>,11> outer;std::array<std::array<float,2>,3> counter;};
constexpr Four TALL{.500f,{{{.255f,1},{.425f,1},{.425f,.335f},{.500f,.335f},{.500f,.205f},{.425f,.205f},{.425f,0},{.285f,0},{.285f,.205f},{0,.205f},{0,.345f}}},{{{.285f,.335f},{.128f,.335f},{.285f,.745f}}}};
constexpr Four WIDE{.640f,{{{.330f,1},{.545f,1},{.545f,.350f},{.640f,.350f},{.640f,.185f},{.545f,.185f},{.545f,0},{.350f,0},{.350f,.185f},{0,.185f},{0,.365f}}},{{{.350f,.350f},{.185f,.350f},{.350f,.660f}}}};
constexpr float GAP=.075f;
inline float numberWidth(const Four& f){return 2*f.w+GAP;}
// Signed distance to the pair of digits in height units, negative inside. s from the left edge, t up from the foot.
inline float number(const Four& f,float s,float t){
    float best=1e9f;
    for(int k=0;k<2;k++){
        float x=s-k*(f.w+GAP),d=1e9f;bool in=false;
        auto ring=[&](const auto& r){for(size_t i=0;i<r.size();i++){
            float ax=r[i][0],ay=r[i][1],bx=r[(i+1)%r.size()][0],by=r[(i+1)%r.size()][1],ex=bx-ax,ey=by-ay,q=std::clamp(((x-ax)*ex+(t-ay)*ey)/(ex*ex+ey*ey),0.f,1.f);
            d=std::min(d,std::hypot(x-ax-ex*q,t-ay-ey*q));if((ay>t)!=(by>t)&&x<ax+(t-ay)*ex/ey)in=!in;}};
        ring(f.outer);ring(f.counter);best=std::min(best,in?-d:d);
    }
    return best;
}
}
