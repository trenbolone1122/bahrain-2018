// A material baker, no lights, scene traversal, rendered frames or camera plates.
#include "shading.cuh"
#include <cmath>
#include <algorithm>
#include <cstdint>
using namespace sh;
struct Tex {
    const float* pixels;
    int n;
    F3 at(int x,int y) const {
        auto p=pixels+3*((n-1-(y&(n-1)))*n+(x&(n-1)));
        return F3(p[0],p[1],p[2]);
    }
    F3 texture(int,F2 v,float) const {
        float a=v.x*n-.5f,b=v.y*n-.5f;
        int x=int(floorf(a)),y=int(floorf(b));a-=x;b-=y;
        return mix(mix(at(x,y),at(x+1,y),a),mix(at(x,y+1),at(x+1,y+1),a),b);
    }
    float lapTime()const{return 0.f;}
};
// Evaluate the production ROADPAINT_ material, independently from the binder.
// This is a surface bake, not a light/shadow or camera-pixel calculation.
extern "C" void enamel(int w,int h,float foot,unsigned char* data) {
    Tex tex{nullptr,0};
    auto srgb=[](float v){return v<.0031308f?v*12.92f:1.055f*powf(v,1/2.4f)-.055f;};
    auto byte=[](float v){return uint8_t(255.f*sat(v)+.5f);};
    #pragma omp parallel for schedule(dynamic,4)
    for(int j=0;j<h;j++) for(int i=0;i<w;i++){
        float x=400.f+(i+.5f)*272.f/w,y=10.f-(j+.5f)*28.f/h;
        Hit hit{};hit.P=hit.Po=F3(x,y,0);
        hit.Ns=hit.Ng=hit.Oz=F3(0,0,1);hit.Ox=F3(1,0,0);hit.Oy=F3(0,1,0);
        hit.dPdu=F3(8,0,0);hit.uv=F2(x*.125f,y*.125f);hit.uvPerMetre=.125f;
        Material m{};m.finish=ROADPAINT_;m.tex=-1;m.color=F3(.455f,.452f,.472f);m.rough=.68f;
        Sampler samp(i,j,0,0);
        auto q=prepare(m,hit,F3(0,0,1),foot,0,tex,samp);
        auto p=data+7*(j*w+i);
        p[0]=byte(srgb(q.diff.x));p[1]=byte(srgb(q.diff.y));p[2]=byte(srgb(q.diff.z));
        p[3]=byte(q.rough);
        p[4]=byte(.5f+.5f*q.N.x);p[5]=byte(.5f+.5f*q.N.y);p[6]=byte(.5f+.5f*q.N.z);
    }
}
extern "C" void bake(const float* texture,int n,int w,int h,float foot,unsigned char* data) {
    Tex tex{texture,n};
    auto srgb=[](float v){return v<.0031308f?v*12.92f:1.055f*powf(v,1/2.4f)-.055f;};
    auto byte=[](float v){return uint8_t(255.f*sat(v)+.5f);};
    #pragma omp parallel for schedule(dynamic,4)
    for(int j=0;j<h;j++) for(int i=0;i<w;i++){
        const float x=-128.f+(i+.5f)*896.f/w,y=16.f-(j+.5f)*32.f/h;
        Hit hit{};hit.P=hit.Po=F3(x,y,0);
        hit.Ns=hit.Ng=hit.Oz=F3(0,0,1);hit.Ox=F3(1,0,0);hit.Oy=F3(0,1,0);
        hit.dPdu=F3(8,0,0);hit.uv=F2(x*.125f,y*.125f);hit.uvPerMetre=.125f;
        Material m{};m.finish=ASPHALT_;m.tex=0;m.color=F3(.92f,.905f,.88f);m.rough=.90f;
        Sampler samp(i,j,0,0);
        auto q=prepare(m,hit,F3(0,0,1),foot,0,tex,samp);
        auto p=data+8*(j*w+i);
        p[0]=byte(srgb(q.diff.x/m.color.x));p[1]=byte(srgb(q.diff.y/m.color.y));p[2]=byte(srgb(q.diff.z/m.color.z));
        p[3]=byte(q.rough);
        p[4]=byte(.5f+.5f*q.N.x);p[5]=byte(.5f+.5f*q.N.y);p[6]=byte(.5f+.5f*q.N.z);
        p[7]=byte(q.f0.x/.05f);
    }
}
