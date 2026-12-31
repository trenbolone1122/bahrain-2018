// Split the two synchronized, native renders on the exact same sensor columns.
// Never mix the scene colours across the wipe or interpolate two times.
#include <cmath>
#include <cstdint>
#include <iostream>
#include <fstream>
#include <algorithm>
#include <stdexcept>
#include <vector>
#include <cstring>
#ifdef RAIN_GLASS
#include "cover.h"
#endif
using namespace std;
using Frame=vector<unsigned char>;
constexpr int W=1920,H=1080,N=W*H*3;
static float ease(float v){v=clamp(v,0.f,1.f);return v*v*(3-2*v);}
static float hermite(float t,float a,float b,float x,float y,float da,float db){
    float z=(t-a)/(b-a);
    return x+(y-x)*ease(z)+(b-a)*z*(1-z)*((1-z)*da-z*db);
}
static double divider(int f){
    const float speed=70.f/24.f;
    if(f<=55)return -125;
    if(f<110)return hermite(f,55,110,-125,925,0,speed);
    if(f<=134)return 960+speed*(f-122);
    if(f<188)return hermite(f,134,188,995,2045,speed,0);
    return 2045;
}
static Frame load(const char* file,int size){
    Frame bytes(size);ifstream s(file,ios::binary);
    if(!s.read((char*)bytes.data(),size)||s.peek()!=EOF)throw runtime_error(file);
    return bytes;
}
static void mixpixel(unsigned char* p,const unsigned char* c,float a){
    for(int k=0;k<3;k++)p[k]=uint8_t(float(p[k])+a*(float(c[k])-p[k])+.5f);
}
static void overlay(Frame& rgb,const Frame& layer,int x0,int y0,int w,int h,float op){
    for(int y=0;y<h;y++)for(int x=max(0,-x0);x<min(w,W-x0);x++){
        const unsigned char* c=layer.data()+4*(y*w+x);
        if(c[3])mixpixel(&rgb[3*((y+y0)*W+x+x0)],c,c[3]*op/255.f);
    }
}
int main(int argc,char** argv)try{
    ios::sync_with_stdio(false);
    Frame title=load("title.rgba",1200*124*4),grip=load("grip.rgba",248*88*4);
    Frame dry(N),wet(N),rgb(N);
    const bool paired=argc==4&&string(argv[3])=="paired";
    ifstream scene("scene.rgb",ios::binary);
    auto get=[&](int idx,Frame& buf){
        if(paired){
            if(!cin.read((char*)buf.data(),N))throw runtime_error("missing comparison input");
            return;
        }
        scene.seekg(int64_t(idx)*N);
        if(!scene.read((char*)buf.data(),N))throw runtime_error("no plate "+to_string(idx));
    };
    const int start=argc>=3?stoi(argv[1]):0,end=argc>=3?stoi(argv[2]):320;
    if(start<0||end>320||end<=start)throw runtime_error("bad output range");
    for(int f=start;f<end;f++){
        const double cx=divider(f);
        int split=clamp(int(round(cx)),0,W);
        if(split<W)get(f,dry);
        if(split>0){
            get(f+160,wet);
#ifdef RAIN_GLASS
            cover::apply(wet.data(),f);
#endif
        }
        for(int y=0;y<H;y++){
            const int o=y*W*3;
            memcpy(rgb.data()+o,wet.data()+o,split*3);
            memcpy(rgb.data()+o+split*3,dry.data()+o+split*3,(W-split)*3);
        }
        if(f>=6&&f<103){
            float opacity=ease((f-6)/12.f)*ease((103-f)/15.f);
            // A broad falloff beneath the title, not a UI panel.
            for(int y=764;y<H;y++){
                float k=1-.56f*ease((y-764)/269.f)*opacity;
                for(int j=3*W*y;j<3*W*(y+1);j++)rgb[j]=uint8_t(rgb[j]*k+.5f);
            }
            overlay(rgb,title,360,863,1200,124,opacity);
        }
        if(cx>-124&&cx<W+124){
            const unsigned char white[]={255,255,255},shadow[]={8,13,16};
            for(int y=0;y<H;y++)for(int x=max(0,int(cx)-6);x<min(W,int(cx)+7);x++){
                float d=abs(x+.5-cx);
                auto* px=&rgb[3*(W*y+x)];
                mixpixel(px,shadow,.5f*ease((6.f-d)/4.f));
                mixpixel(px,white,clamp(2.5f-d,0.f,1.f));
            }
            float op=ease((cx-48.)/110.)*ease((W-48.-cx)/110.);
            if(op>0)overlay(rgb,grip,int(round(cx))-124,496,248,88,op);
        }
        if(!cout.write((char*)rgb.data(),N))throw runtime_error("truncated output");
    }
}catch(const exception& e){cerr<<e.what()<<endl;return 2;}
