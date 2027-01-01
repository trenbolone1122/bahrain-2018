#pragma once
#include <vector>
#include <string>
#include <cmath>
#include <cstdint>
#include <algorithm>
#include <array>
#include <utility>
constexpr float PI=3.14159265358979323846f, TAU=2*PI;
struct V {
    float x,y,z;
    constexpr V(float x=0,float y=0,float z=0):x(x),y(y),z(z){}
    V operator+(V a) const{return {x+a.x,y+a.y,z+a.z};}
    V operator-(V a) const{return {x-a.x,y-a.y,z-a.z};}
    V operator-() const{return {-x,-y,-z};}
    V operator*(V a)const{return {x*a.x,y*a.y,z*a.z};}
    V operator*(float a)const{return {x*a,y*a,z*a};}
    V operator/(float a)const{return *this*(1.f/a);}
    V& operator+=(V a){return *this=*this+a;}
    V& operator-=(V a){return *this=*this-a;}
    V& operator*=(float a){return *this=*this*a;}
    float& operator[](int i){return i==0?x:i==1?y:z;}
    float operator[](int i)const{return i==0?x:i==1?y:z;}
};
inline V operator*(float a,V v){return v*a;}
inline float dot(V a,V b){return a.x*b.x+a.y*b.y+a.z*b.z;}
inline V cross(V a,V b){return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x};}
inline float len(V v){return std::sqrt(dot(v,v));}
inline V unit(V v){float l=len(v);return l>1.e-15f?v/l:V{};}
inline V mix(V a,V b,float t){return a+(b-a)*t;}
inline V rot(V v,V k,float a){float c=std::cos(a),s=std::sin(a);return v*c+cross(k,v)*s+k*(dot(k,v)*(1.f-c));}
inline float sRGBtoLin(float a){return a<=.04045f?a/12.92f:std::pow((a+.055f)/1.055f,2.4f);}
inline V rgb(unsigned h){return {sRGBtoLin(((h>>16)&255)/255.f),sRGBtoLin(((h>>8)&255)/255.f),sRGBtoLin((h&255)/255.f)};}
struct UV {float u=0,v=0;};
enum Finish {PLAIN=0,CARBON=1,RUBBER=2,ASPHALT=3,PAINT=4,CONCRETE=5,FABRIC=6,STEEL=7,GLASS=8,SKIN=9,LEAF=10,ROADPAINT=11,WATER=12,TURF=13,RUNOFF=14,BLADE=15};
struct Mat {V color;float rough,metal;V emit;int finish,tex;float coat;};
struct Vert{V p,n;UV uv;};
struct Tri {Vert a,b,c;int mat;};
struct Light {V p,u,v,emission;int mat=-1;};
struct Scene {
    std::vector<Tri> tris;std::vector<Mat> mats;std::vector<Light> lights;std::vector<std::string> textures;
    int mat(V color,float rough=.5f,float metal=0,int finish=PLAIN,float coat=0,V emission={},int tex=-1);
    int texture(std::string relativeName);
    void tri(V a,V b,V c,int m);
    void smooth(Vert a,Vert b,Vert c,int m);
    void quad(V a,V b,V c,V d,int m,float uScale=1,float vScale=1);
    void box(V center,V halfExtents,int m,float bevel=0);
    void obox(V center,V halfX,V halfY,V halfZ,int m);
    void cyl(V a,V b,float radius,int m,int sides=24,bool caps=true);
    void tube(const std::vector<V>& pts,float radius,int m,int sides=16);
    void sphere(V center,V radii,int m,int slices=40,int stacks=20);
    void rectLight(V center,V halfU,V halfV,V radiance);
    void label(std::string text,V center,V right,V up,float height,int m);
};
struct Pose{double t;float speed,rpm,throttle,brake,steer,frontL,frontR,spinF,spinR,heave,pitch,roll,yaw,ax,ay,drs;int gear;V pos;float paddleUp=0,paddleDown=0;};
struct Path{std::vector<Pose> frames;Pose at(double t)const;};
void body(Scene&,const Pose&);
void wheels(Scene&,const Pose&);
void aero(Scene&,const Pose&);
void cockpit(Scene&,const Pose&);
void pilot(Scene&,const Pose&);
void circuit(Scene&,const Path&,double t);
void city(Scene&,const Path&,double t);
void lighting(Scene&,const Path&,double t);
void greenery(Scene&,const Path&,double t);
Path simulate(const std::string& csvDir);
