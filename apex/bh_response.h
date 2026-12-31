#pragma once
// Display rendering for the long lenses and the small on-car sensor. Curves are
// continuous within a shot. No image lookup, encoded footage, per-pixel matching or noise.
#include "scene.h"
namespace broadcast {
struct Response {
    V gain;
    float chroma;
    std::array<float,1025> levels{};
    Response(int shot,int frame){
        constexpr float x[]={0,18,30,48,68,90,114,135,157,185,209,234,255};
        constexpr float crane[]={0,10,23,44,66,87,117,143,173,214,238,250,255};
        constexpr float headOn[]={10,21,30,42,56,73,96,121,151,205,240,250,255};
        constexpr float wideEnd[]={6,15,24,34,47,60,81,104,134,185,224,244,254};
        constexpr float tape[]={0,16,29,46,63,82,111,137,166,204,232,246,255};
        // Telephoto iris closes on the bright approach to T1. The road plane changes
        // from near-grazing to front-lit, while the white paint retains its upper stop.
        constexpr float arrive[]={2,12,22,36,53,71,95,119,149,195,232,248,255};
        constexpr float slowing[]={2,12,21,34,46,63,82,105,133,185,230,247,255};
        constexpr float apex[]={2,10,19,32,50,66,87,106,130,189,233,248,255};
        // The pan crosses a brightly lit bend, then the shaded bank beneath the stands.
        // Retain luminous signage while letting the tarmac fall away at a grazing angle.
        constexpr float exitWide[]={18,26,32,42,56,74,97,119,154,203,230,245,254};
        constexpr float exitTight[]={16,23,28,38,52,70,94,119,155,201,232,247,254};
        constexpr float exitStand[]={14,24,33,49,77,110,151,184,215,235,246,251,254};
        constexpr float pod[]={18,32,42,52,69,87,109,140,177,221,239,248,252};
        constexpr float brake[]={9,20,29,43,64,84,103,134,175,217,239,250,253};
        constexpr float turn[]={28,40,50,61,77,90,107,138,174,218,240,249,253};
        auto blend=[&](float a,float b){float t=std::clamp((frame-a)/(b-a),0.f,1.f);return t*t*(3-2*t);};
        float enter=blend(1195,1278),exit=blend(1364,1439);
        float braking=blend(488,534),corner=blend(552,635),pan=blend(238,270);
        float widening=blend(639,701);
        float sweep=blend(171,236),widen=blend(397,491);
        float bank=blend(796,868),stands=blend(869,930);
        // Exposure settles as the onboard camera leaves the pit boxes and
        // the first burst of sparks crosses the lens. Keep the blacks anchored.
        float pitBox=1.f-blend(1154,1204),swing=blend(187,234)*(1.f-blend(267,303));
        for(int j=0;j<=1024;++j){
            float c=j*(255/1024.f);int i=0;while(i<11&&x[i+1]<c)++i;
            auto f=[&](int p){
                if(shot==0)return crane[p]+(7.f*(1-sweep)+5.f*pan-8.f*swing)*std::max(0.f,1-std::abs(x[p]-114.f)/98.f);
                if(shot==1)return headOn[p]*(1-widen)+wideEnd[p]*widen;
                if(shot==2)return arrive[p]*(1-braking)+slowing[p]*(braking-corner)+apex[p]*corner+
                    (3.f+widening*2.5f)*std::max(0.f,1-std::abs(x[p]-122.f)/78.f);
                if(shot==3)return exitWide[p]*(1-bank)+exitTight[p]*(bank-stands)+exitStand[p]*stands;
                if(shot!=5)return tape[p];
                return pod[p]*(1-enter)+brake[p]*(enter-exit)+turn[p]*exit+
                    pitBox*14.f*std::max(0.f,1.f-std::abs(x[p]-154.f)/99.f)+
                    (5.5f*blend(1350,1398)*(1.f-blend(1406,1455))+5.f*blend(1507,1566))*
                        std::max(0.f,1.f-std::abs(x[p]-115.f)/87.f);
            };
            float t=(c-x[i])/(x[i+1]-x[i]);
            levels[j]=((1-t)*f(i)+t*f(i+1))/255.f;
        }
        gain=shot==5?mix(V{.985f,1.005f,1.032f},V{1.008f,1.006f,1.018f},enter-exit):
             shot==2?V{1.f,1.f,.993f}:shot==1?V{.991f,1.015f,1.001f}:
             shot==0?V{.996f,1.f,1.042f}:shot==3?mix(V{1.f,1.f,1.032f},V{1.015f,1.01f,.965f},bank):V{.995f,1.005f,.976f};
        chroma=shot==5?.96f:shot==2?.79f:shot==3?.89f:shot==4?1.17f:1.045f;
    }
    V apply(V c)const{
        float k=std::clamp(dot(c,{.2126f,.7152f,.0722f}),0.f,1.f);
        float u=k*1024.f;int j=std::min(1023,int(u));float a=u-j;
        float y=levels[j]+(levels[j+1]-levels[j])*a;
        V z=V{y,y,y}+(c-V{k,k,k})*chroma;
        return z*gain;
    }
};
}
