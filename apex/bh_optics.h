#pragma once
// Lens flare from the filmed luminaires, not an overlaid texture. Diffusion is computed on
// the denoised, unclipped sensor values, in three focal scales. The main raster is untouched
// by image resizing, temporal filtering, grain or chromatic offsets.
#include "optix_api.h"
#include "shading.cuh"
#include "bh_response.h"
#include <thread>
#include <stdexcept>
namespace glass {
struct Layer {
    int w,h;
    std::vector<V> p,tmp;
    Layer(int W,int H):w(W),h(H),p(w*h),tmp(w*h){}
    V get(int x,int y)const{return p[std::clamp(y,0,h-1)*w+std::clamp(x,0,w-1)];}
    V at(float u,float v)const{
        int x=(int)std::floor(u),y=(int)std::floor(v);
        return mix(mix(get(x,y),get(x+1,y),u-x),mix(get(x,y+1),get(x+1,y+1),u-x),v-y);
    }
    void accumulate(const Layer& src,int step){
        for(int y=0;y<h;++y)for(int x=0;x<w;++x){
            V v;for(int j=0;j<step;j++)for(int i=0;i<step;i++)v+=src.get(x*step+i,y*step+j);
            p[y*w+x]=v/float(step*step);
        }
    }
    void blur(int r){
        for(int k=0;k<3;++k){
            float a=1.f/(r*2+1);
            for(int y=0;y<h;++y){
                V v;for(int i=-r;i<=r;++i)v+=get(i,y);
                for(int x=0;x<w;++x){tmp[y*w+x]=v*a;v+=get(x+r+1,y)-get(x-r,y);}
            }
            p.swap(tmp);
            for(int x=0;x<w;++x){
                V v;for(int i=-r;i<=r;++i)v+=get(x,i);
                for(int y=0;y<h;++y){tmp[y*w+x]=v*a;v+=get(x,y+r+1)-get(x,y-r);}
            }
            p.swap(tmp);
        }
    }
};
inline V max0(V a){return {std::max(0.f,a.x),std::max(0.f,a.y),std::max(0.f,a.z)};}
inline void expose(Film& film,int shot,int f=0){
    int w=film.width,h=film.height;
    if(film.hdr.size()!=3UL*w*h||film.depth.size()!=1UL*w*h)throw std::runtime_error("missing optical passes");
    const bool onboard=shot==5;
    const broadcast::Response tone(shot,f);
    const float s=w/1920.f;
    Layer close((w+1)/2,(h+1)/2),middle((w+7)/8,(h+7)/8),wide((w+31)/32,(h+31)/32);
    for(int j=0;j<h;++j)for(int i=0;i<w;++i){
        int p=(j*w+i)*3;
        V v=V(film.hdr[p],film.hdr[p+1],film.hdr[p+2])*film.exposure;
        float l=dot(v,{.2126f,.7152f,.0722f});
        if(!std::isfinite(l))throw std::runtime_error("invalid sensor sample");
        close.p[(j/2)*close.w+i/2]+=max0(v)*.25f;
    }
    // The on-car cover glass redirects a small fraction of the light into
    // a narrow core. Evaluate it on linear irradiance, before saturation.
    Layer core(onboard?close.w:1,onboard?close.h:1);
    if(onboard){core.p=close.p;core.blur(1);}
    middle.accumulate(close,4);wide.accumulate(middle,4);
    // A three-pass box spline has sigma sqrt(r*(r+1)). Radii below are calibrated
    // to a 10 / 25 / 60 px spread on the exterior long-lens cameras at 1920.
    close.blur(std::max(1,int(4.65f*s+.5f)));middle.blur(std::max(1,int(2.75f*s+.5f)));
    wide.blur(std::max(1,int((onboard?3.f:1.6f)*s+.5f)));
    constexpr float pedestal[]={.004f,.021f,.016f,.017f,.023f,.044f};
    auto develop=[&](int begin,int end){
        for(int y=begin;y<end;++y)for(int x=0;x<w;++x){
            int p=y*w+x;
            const float u=x+.5f,v=y+.5f;
            V a=close.at(u/2-.5f,v/2-.5f),b=middle.at(u/8-.5f,v/8-.5f),c=wide.at(u/32-.5f,v/32-.5f);
            V spread=onboard?V{.0025f,.0021f,.0045f}:V{.00070f,.00052f,.00091f};
            V flare=max0(a*spread.x+b*spread.y+c*spread.z);
            const float coreEnergy=onboard?.016f:0.f;
            if(onboard)flare=(flare+core.at(u/2-.5f,v/2-.5f)*coreEnergy)*V{.83f,1.045f,1.26f};
            float vx=2*u/w-1,vy=2*v/h-1;
            float transmission=1.f-(onboard?.033f:.014f)*(vx*vx+vy*vy);
            if(onboard){
                transmission=1.f-.089f*vx*vx-.042f*vy*vy;
            }
            auto px=film.rgb.data()+3*p;
            auto* sensor=film.hdr.data()+3*p;
            V response=max0(V(sensor[0],sensor[1],sensor[2]))*(film.exposure*(1.f-spread.x-spread.y-spread.z-coreEnergy))+flare;
            auto mapped=sh::tonemap({response.x,response.y,response.z},1.f);
            V q=V{mapped.x,mapped.y,mapped.z}*transmission;
            float floor=pedestal[shot];
            q=tone.apply(V{floor,floor,floor}+q*(1.f-floor));
            if(onboard){
                // Measured colour shading of the small camera: slightly warmer in the
                // neutral midtones under the lamps, with a cool specular shoulder.
                // The entire RGB triplet is always integrated at the same location.
                float k=std::clamp(dot(q,{.2126f,.7152f,.0722f}),0.f,1.f);
                float mid=4.f*k*(1.f-k);
                float axis=std::max(0.f,1.f-.86f*vx*vx-.48f*vy*vy);
                float tint=mid*axis;
                q=q+V{.014f,.017f,-.011f}*tint+V{.008f,-.007f,.012f}*(mid*(1.f-axis));
                q=q+V{-.052f,-.006f,.032f}*std::clamp((k-.50f)*2.f,0.f,1.f);
            }
            for(int k=0;k<3;k++){
                px[k]=uint8_t(std::clamp(255.f*q[k]+.5f,0.f,255.f));
            }
        }
    };
    std::thread a(develop,0,h/3),b(develop,h/3,2*h/3);
    develop(2*h/3,h);a.join();b.join();
}
}
