#pragma once
#include "optix_api.h"
#include "wheel_mount.h"
#include "driver_head.h"
#include <iostream>
#include <stdexcept>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <sstream>

void branding(Scene&,const Path&,double);

namespace stage{
inline constexpr float CABIN_SHIFT=.32f;
inline void seat(Scene& scene,size_t first=0){
    if(CABIN_SHIFT==0.f)return;
    for(size_t i=first;i<scene.tris.size();i++){
        auto& t=scene.tris[i];
        for(auto v:{&t.a,&t.b,&t.c})v->p.x+=CABIN_SHIFT;
    }
}
struct Shoot {
    std::string take="studio",view="front",csv="",out="look",modules="bawcpfslgt";
    double at=56.5,shutter=1./120.,anchorTime=-1.;
    std::vector<double> poses;
    std::vector<int> rivals{11};
    std::string hud="off";
    int width=1920,height=1080,spp=64,n=1,gpu=0,depth=7,aa=1,mode=0,frame=0,stride=1;
    int pipeline=0;
    float exposure=1;
    bool denoise=true, hdr=false,locked=false;
    bool has(char key)const{return modules.find(key)!=std::string::npos;}
    Shoot(int argc,char** argv){
        for(int i=1;i<argc;i++){
            std::string k=argv[i];
            if(++i==argc)throw std::runtime_error("Missing value for "+k);
            std::string v=argv[i];
            if(k=="--take")take=v;
            else if(k=="--view")view=v;
            else if(k=="--source")csv=v;
            else if(k=="--out")out=v;
            else if(k=="--modules")modules=v;
            else if(k=="--time")at=std::stod(v);
            else if(k=="--hud")hud=v;
            else if(k=="--anchor")anchorTime=std::stod(v);
            else if(k=="--rivals"){
                rivals.clear();
                std::istringstream ls(v);std::string x;
                while(std::getline(ls,x,',')){
                    int id=std::stoi(x);
                    const std::vector<int> valid{3,5,7,11,27,31,33,77};
                    if(std::find(valid.begin(),valid.end(),id)==valid.end()||
                       std::find(rivals.begin(),rivals.end(),id)!=rivals.end())
                        throw std::invalid_argument("invalid or duplicate moving rival");
                    rivals.push_back(id);
                }
                if(rivals.empty())throw std::invalid_argument("empty rival selection");
            }
            else if(k=="--poses"){
                std::istringstream ls(v);std::string x;
                while(std::getline(ls,x,','))poses.push_back(std::stod(x));
            }
            else if(k=="--width")width=std::stoi(v);
            else if(k=="--height")height=std::stoi(v);
            else if(k=="--spp")spp=std::stoi(v);
            else if(k=="--aa")aa=std::stoi(v);
            else if(k=="--mode")mode=std::stoi(v);
            else if(k=="--frames")n=std::stoi(v);
            else if(k=="--gpu")gpu=std::stoi(v);
            else if(k=="--exposure")exposure=std::stof(v);
            else if(k=="--depth")depth=std::stoi(v);
            else if(k=="--hdr")hdr=std::stoi(v)!=0;
            else if(k=="--denoise")denoise=std::stoi(v)!=0;
            else if(k=="--shutter")shutter=std::stod(v);
            else if(k=="--frame")frame=std::stoi(v);
            else if(k=="--stride")stride=std::stoi(v);
            else if(k=="--pipeline")pipeline=std::stoi(v);
            else if(k=="--fixed")locked=std::stoi(v)!=0;
            else throw std::runtime_error("unknown option "+k);
        }
        if(frame<0||stride<1||stride>2||pipeline<0||pipeline>2||(!poses.empty()&&stride!=1))
            throw std::runtime_error("invalid frame stride");
        if(!poses.empty()){
            if(poses.size()!=size_t(n)||frame!=0||!std::is_sorted(poses.begin(),poses.end())||
               poses.front()<0||poses.back()>96.015||poses.back()-poses.front()>6.0)throw std::runtime_error("invalid pose sweep");
            at=poses.front();
        }
        if(width<1 || height<1 || n<=0 || spp<=0 || shutter<0)throw std::runtime_error("invalid render settings");
        if(take!="track"&&take!="studio"&&take!="lab")throw std::runtime_error("invalid stage");
        if(take!="track")shutter=0;
    }
};
inline V vec(V a,const Pose& p){
    return rot(rot(rot(a,{1,0,0},p.roll),{0,1,0},-p.pitch),{0,0,1},p.yaw);
}
inline V loc(V a,const Pose& p){return vec(a,p)+p.pos+V{0,0,p.heave};}
inline Pose bench(){
    Pose p{};p.gear=3;p.rpm=9100;p.throttle=.37f;
    return p;
}
inline void softbox(Scene& s,V center,V target,V axis,float w,float h,V intensity){
    V n=unit(target-center),v=unit(cross(n,axis)),u=cross(v,n);
    s.rectLight(center,u*(w/2),v*(h/2),intensity);
}
inline void studio(Scene& s){
    // Form a dark seamless photographic sweep around the floor, not an HDR backdrop.
    int floor=s.mat(rgb(0x272b30),.32f,.16f,PLAIN,.115f);
    int sweep=s.mat(rgb(0x2f353d),.78f);
    constexpr int arcs=448,bands=52;
    V base{-1.65f,0,-.00025f};
    auto curve=[&](int i,int j){
        float t=TAU*(i%arcs)/arcs, a=.5f*PI*std::min(j,bands)/bands;
        V d{std::cos(t),std::sin(t),0}, z{0,0,1};
        V p=base+d*(10.8f+3.5f*std::sin(a))+z*(3.5f*(1-std::cos(a))+(j>bands?11:0));
        return Vert{p,z*std::cos(a)-d*std::sin(a),{float(i)/arcs,float(j)/bands}};
    };
    for(int i=0;i<arcs;i++){
        s.tri(base,curve(i,0).p,curve(i+1,0).p,floor);
        for(int j=0;j<=bands;j++){
            Vert a=curve(i,j),b=curve(i+1,j),c=curve(i+1,j+1),d=curve(i,j+1);
            s.smooth(a,d,c,sweep);s.smooth(a,c,b,sweep);
        }
    }
    V target{-1.6f,0,.45f};
    softbox(s,{-1.2f,1.9f,4.5f},target,{1,0,0},7.1f,1.48f,{7.3f,7.7f,8.3f});
    softbox(s,{-1.9f,-2.2f,3.f},target,{1,0,0},6.5f,.56f,{14.f,16.f,19.f});
    softbox(s,{2.9f,-.75f,2.65f},{-.35f,0,.3f},{0,1,0},3.2f,1.f,{5.9f,5.35f,4.9f});
    softbox(s,{-5.7f,2.5f,3.9f},target,{0,1,0},1.65f,2.25f,{4.f,5.8f,6.7f});
    softbox(s,{-1.f,-6.1f,4.4f},{-1.f,-9.5f,1.3f},{1,0,0},8.f,.64f,{3.45f,4.0f,5.45f});
    softbox(s,{-1.5f,4.6f,3.18f},{-1.85f,0,.45f},{1,0,0},5.35f,.84f,{4.2f,4.2f,4.f});
    softbox(s,{-6.f,-3.2f,3.95f},{-7.6f,-6.f,1.4f},{1,-.7f,0},4.f,1.4f,{2.6f,3.1f,4.1f});
}
inline void swatches(Scene& s){
    int m[]={s.mat(rgb(0x8f989f),.23f,.85f,PAINT,.83f),s.mat(rgb(0x00a399),.25f,.56f,PAINT,.93f),
        s.mat(rgb(0x313336),.25f,.18f,CARBON,.68f),s.mat(rgb(0x272529),.71f,0,RUBBER),s.mat(rgb(0xebecec),.5f,0,FABRIC)};
    for(int i=0;i<5;i++){
        V p{-1.65f+(i-2)*.71f,0,.333f};
        s.sphere(p,{.33f,.33f,.33f},m[i],180,120);
        s.cyl(p-V{0,0,.33f},p-V{0,0,.27f},.207f,m[2],140);
    }
}
inline std::string tag(int i){
    std::ostringstream v;v<<std::setfill('0')<<std::setw(5)<<i;return v.str();
}
inline Camera camera(const std::string& view,const Pose& open,const Pose& close,const Pose& anchor){
    Camera q; q.parent=1;
    auto lens=[&](V a,V b,float f,float radius=0.f){
        q.eye=a;q.target=b;q.vfov=f*PI/180.f;q.focus=len(b-a);q.lensRadius=radius;q.blades=9;
    };
    if(view=="front")lens({3.75f,4.85f,1.32f},{-1.32f,0,.49f},26.5f,.009f);
    else if(view=="rear")lens({-7.75f,-5.45f,1.52f},{-2.02f,0,.51f},24.5f,.012f);
    else if(view=="side")lens({-1.68f,9.45f,.89f},{-1.68f,0,.495f},22.6f,.009f);
    else if(view=="hero")lens({5.6f,6.70f,1.46f},{-1.43f,0,.475f},19.45f,.014f);
    else if(view=="wing")lens({2.65f,-1.75f,.453f},{.55f,-.22f,.244f},28.f,.008f);
    else if(view=="visor")lens({-.21f,1.60f,1.29f},{-1.85f,.03f,.847f},22.f,.0045f);
    else if(view=="silhouette")lens({-1.69f,0,8.35f},{-1.69f,0,.42f},25.f),q.up={0,1,0};
    else if(view=="swatches")lens({-1.62f,3.5f,.97f},{-1.62f,0,.34f},34.5f,.01f);
    else if(view=="oldtcam"){lens({-2.237f,.103f,1.258f},{.864f,.074f,.411f},43.2f);q.k1=-.012f;q.k2=.0013f;}
    else if(view=="mounted"){lens({-2.255f,.103f,1.177f},{.845f,.06837f,.21145f},43.5f);q.k1=-.012f;q.k2=.0013f;}
    else if(view=="hoopfit"){lens({-2.177f,.100f,1.128f},{.923f,.03939f,.16229f},44.6f);}
    // Measured in final car coordinates, unlike the legacy cockpit-space mounts.
    else if(view=="podfit"){lens({-1.7833f,.1005f,1.1330f},{1.0517f,.0670f,.1525f},48.63f);q.k1=-.0395f;q.k2=.0005f;}
    else if(view=="visorfit"||view=="tcam"){
        // Locked tyre-and-display fit in car coordinates. A positive k2
        // keeps the wide corners of the image invertible.
        V e{-1.779f,.096f,1.087f};
        lens(e,e+V{std::cos(.308f)*std::cos(.013f),-std::cos(.308f)*std::sin(.013f),-std::sin(.308f)},46.2f);
        q.k1=-.0558f;q.k2=.00185f;
    }
    else if(view=="hoopwide"){lens({-2.198f,.095f,1.244f},{.81f,.066f,.433f},44.1f);q.k1=-.020f;q.k2=.0016f;}
    else if(view=="onboard"){lens({-2.184f,.064f,1.246f},{.82f,.03f,.386f},44.25f);q.k1=-.035f;q.k2=.0026f;}
    else if(view=="rollhoop"){lens({-2.206f,.075f,1.324f},{.834f,.055f,.263f},44.f);q.k1=-.033f;q.k2=.0024f;}
    else if(view=="broadcast"){lens({-2.157f,.064f,1.296f},{.865f,.047f,.247f},41.7f);q.k1=-.045f;q.k2=.0035f;}
    else if(view=="eye"){lens({-1.786f,.014f,.891f},{1.85f,.04f,.69f},61.f);q.k1=-.007f;}
    else if(view=="cockpit"){
        // Shared mesh pose at both shutter endpoints. driver_head::pose
        // already accounts for the seat height. No arm or helmet masks.
        const auto a=driver_head::pose(open), b=driver_head::pose(close);
        lens(driver_head::lens(a),driver_head::aim(a),69.5f);
        q.up=unit(a.z+b.z);q.k1=-.0095f;q.k2=.00086f;
        q.moving=true;q.eyeClose=driver_head::lens(b);q.targetClose=driver_head::aim(b);
    }
    else if(view=="pod"){lens({-2.209f,.069f,1.195f},{1.1f,.005f,.54f},58.f);q.k1=-.0105f;q.k2=.0006f;}
    else if(view=="hands"){lens({-1.775f,.018f,.913f},{-1.375f,0,.682f},45.f,.00045f);}
    else if(view=="axle"){lens({-.48f,.625f,.411f},{.43f,.823f,.24f},57.f,.00055f);}
    else if(view=="nose"){lens({.833f,-.055f,.563f},{-1.45f,0,.76f},53.f);q.k1=-.012f;}
    else if(view=="chase"){lens({-8.12f,-1.2f,1.61f},{-.43f,0,.55f},36.5f,.0025f);}
    else if(view=="gloves"){lens({-1.68f,.21f,1.04f},{-1.4f,0,.731f},35.5f,.0018f);}
    else if(view=="detail"){lens({.92f,1.79f,.785f},{-.35f,.6f,.43f},31.f,.004f);}
    else if(view=="overhead"){lens({-1.65f,1.52f,4.42f},{-1.6f,.08f,.36f},48,.002f);}
    else if(view=="trackside"||view=="fixed"||view=="longlens"){
        V f{std::cos(anchor.yaw),std::sin(anchor.yaw),0},l{-f.y,f.x,0};
        q.parent=-1;
        bool far=view=="longlens";
        V eye=anchor.pos+l*((anchor.steer>=0?-1:1)*(far?9.6f:5.8f))+f*(far?8.75f:4.5f)+V{0,0,far?1.8f:1.05f};
        V follow{far?-1.46f:-1.18f,0,.5f};
        lens(eye,loc(follow,open),far?14.9f:24.5f,far?.019f:.007f);
        q.eyeClose=eye;q.targetClose=loc(follow,close);q.moving=view!="fixed";
    }else throw std::runtime_error("unknown camera "+view);
    if(view=="oldtcam"||view=="mounted"||view=="hoopfit"||view=="hoopwide"||view=="eye"||view=="rollhoop"||view=="broadcast"||view=="pod"||
       view=="onboard"||view=="cockpit"||view=="hands"||view=="gloves"||view=="visor"){
        q.eye.x+=CABIN_SHIFT;q.target.x+=CABIN_SHIFT;
        if(q.moving){q.eyeClose.x+=CABIN_SHIFT;q.targetClose.x+=CABIN_SHIFT;}
    }
    if(view=="eye"||view=="hands"||view=="gloves"||view=="visor"){
        const float seatZ=wheel_mount::lift();
        if(view!="visor")q.eye.z+=seatZ;
        q.target.z+=seatZ;
        if(q.moving){q.eyeClose.z+=seatZ;q.targetClose.z+=seatZ;}
    }
    return q;
}
}
