// Independent CPU inspection pass. Link against the unmodified race car builders.
#include "bh_camera.h"
#include "bh_motion.h"
#include "stage.h"
#include "cockpit_parts.h"
#include "pilot.cpp"
#include <algorithm>
#include <cstdio>
#include <cstdlib>
using namespace std;
static const int W=3840,H=2160;
struct P {float z=-100; V color{};};
using Layer=vector<P>;
static Layer base(W*H), focus(W*H);
static V center,eye,side,up;
static float scale;
static bool closeup;
static float clamp01(float x){return min(1.f,max(0.f,x));}
static V project(V p){
    p-=center;
    return {W*.5f+dot(p,side)*scale, H*.5f-dot(p,up)*scale,dot(p,eye)};
}
static float cross2(V a,V b){return a.x*b.y-b.x*a.y;}
static float length2(V a){return sqrtf(a.x*a.x+a.y*a.y);}
static void draw(const Tri& t, int k,Layer& layer){
    V a=project(t.a.p),b=project(t.b.p),c=project(t.c.p);
    int x0=max(0,(int)floor(min({a.x,b.x,c.x}))),x1=min(W-1,(int)ceil(max({a.x,b.x,c.x})));
    int y0=max(0,(int)floor(min({a.y,b.y,c.y}))),y1=min(H-1,(int)ceil(max({a.y,b.y,c.y})));
    if(x1<x0||y1<y0)return;
    V u=b-a,v=c-a;
    float det=cross2(u,v),area=abs(det);
    if(area<1e-6f)return;
    float d1=area/max(.0001f,length2(c-b)),d2=area/max(.0001f,length2(v)),d3=area/max(.0001f,length2(u));
    float i=1/det;
    V nb=t.b.n-t.a.n,nc=t.c.n-t.a.n;
    V strong=k==4?V{58,255,214}:k==3?V{85,214,212}:k==2?V{116,161,186}:k==5?V{169,216,230}:V{166,196,219};
    float bright=k==3?1.2f:k==4?1.55f:k==2?.78f:1.f;
    float fill=clamp01(sqrt(area)*.23f);
    float intensity=(.22f+.78f*fill)*bright;
    V sun=unit(V{.32f,-.47f,1.f});
    for(int y=y0;y<=y1;y++)for(int x=x0;x<=x1;x++){
        V z{x+.5f-a.x,y+.5f-a.y,0};
        float s=cross2(z,v)*i,g=cross2(u,z)*i,r=1-s-g;
        if(min({r,s,g})<0)continue;
        P& p=layer[y*W+x];float depth=a.z+u.z*s+v.z*g;
        if(depth<=p.z)continue;
        V n=unit(t.a.n+nb*s+nc*g);
        float rim=1-clamp01(abs(dot(n,eye)));rim*=rim;
        float l=clamp01(dot(n,sun)*.72f+.35f);
        float e=min({r*d1,s*d2,g*d3});
        float wire=clamp01(1.05f-e);
        float m=bright*(.024f+.10f*l+.25f*rim)+wire*intensity*(.20f+.30f*l+.25f*rim);
        p={depth,strong*m+V{2,5,8}};
    }
}
static void module(void(*f)(Scene&,const Pose&),const Pose& q,int kind,bool shift=false){
    Scene s;f(s,q);if(shift)stage::seat(s);
    cerr<<kind<<" triangles "<<s.tris.size()<<endl;
    size_t first=kind==3?cockpit_parts::fixed().size():0;
    for(size_t i=0;i<s.tris.size();++i){
        int k=kind;
        if(kind==3&&i>=first)k=4;
        if(kind==3&&i<first&&cockpit_parts::of(i)<cockpit_parts::HALO_HOOP)k=1;
        draw(s.tris[i],k,closeup&&k>=4?focus:base);
    }
}
static V shade(const Layer& l,int x,int y){
    const auto& p=l[y*W+x];float z=p.z;
    if(z<-99)return {};
    float occ=0;float edge=0;
    for(int d:{1,3,9,24}){
        int dx=min({d,x,W-1-x}),dy=min({d,y,H-1-y});
        for(int j:{-dx,dx,-dy*W,dy*W}){
            float diff=(l[y*W+x+j].z-z)*scale;
            if(d==1&&diff<-10)edge=1;
            if(diff>d*.8f)occ+=clamp01(diff/d-.8f);
        }
    }
    return p.color*max(.27f,1-.045f*occ)+V{72,104,111}*edge;
}
static void stroke(V a,V b,float width,V color,float alpha=1.f){
    V d=b-a;d.z=0;
    float den=max(.0001f,dot(d,d));
    for(int y=max(0,int(min(a.y,b.y)-width-2));y<=min(H-1,int(max(a.y,b.y)+width+2));y++)
    for(int x=max(0,int(min(a.x,b.x)-width-2));x<=min(W-1,int(max(a.x,b.x)+width+2));x++){
        V v{x+.5f-a.x,y+.5f-a.y,0}; float dist=length2(v-d*clamp01(dot(v,d)/den));
        V& c=base[y*W+x].color;c=mix(c,color,alpha*clamp01(width+.5f-dist));
    }
}
static void joint(V a,float r){
    stroke(a,a,r+3,{6,16,20});stroke(a,a,r,{255,180,72});stroke(a,a,r*.72f,{36,32,27});stroke(a,a,r*.33f,{255,245,190});
}
static void bone(V a,V b,float r){
    stroke(a,b,r+2,{10,19,22},.92f);stroke(a,b,r,{253,166,50});stroke(a,b,r*.44f,{255,227,159});
}
static void arm(const Pose& q,int c){
    auto h=pilotrig::solve(q,c,std::clamp(c>0?q.paddleDown:q.paddleUp,0.f,1.f));
    auto cv=[](V v){return project(v+V{stage::CABIN_SHIFT,0,0});};
    V s=cv(h.arm.S),e=cv(h.arm.E),w=cv(h.arm.W);
    bone(s,e,5);bone(e,w,5);
    for(int j=0;j<5;j++){
        V old=w;
        for(int i=0;i<4;i++){
            V p=cv(h.pt(h.k.j[j][i]));bone(old,p,i?3.f:1.7f);
            if(i)joint(old,6);
            old=p;
        }
        joint(old,4);
    }
    joint(s,15);joint(e,15);joint(w,13);
}
int main(int argc,char** argv){
    closeup=atoi(argv[1]);
    float frame=atof(argv[2]);
    const Pose q=bh::pose(44,bh::raceTime(frame,true));
    cerr<<"frame "<<frame<<" steer "<<q.steer*180/PI<<" degrees, "<<q.speed*3.6<<" km/h"<<endl;
    center=closeup?V{-1.275f,0,.546f}:V{-1.73f,0,.346f};
    eye=unit(closeup?V{-.55f,-1,1.25f}:V{.80f,-1,.63f});
    scale=closeup?3450:613;
    if(argc>=10){
        eye=unit(V{float(atof(argv[3])),float(atof(argv[4])),float(atof(argv[5]))});
        center={float(atof(argv[6])),float(atof(argv[7])),float(atof(argv[8]))};scale=atof(argv[9]);
    }
    side=unit(cross(V{0,0,1},eye));up=cross(eye,side);
    module(body,q,1); module(aero,q,1);
    if(!closeup)module(wheels,q,2);
    module(cockpit,q,3,true);
    {driver_head::HeroSeat mount;module(pilot,q,5,true);}
    for(int y=0;y<H;y++)for(int x=0;x<W;x++){
        int idx=y*W+x;
        float dx=(x-W*.5f)/W,dy=(y-H*.48f)/H;
        V bg=V{7,13,19}*(1.25f-1.55f*(dx*dx+dy*dy));
        V c=base[idx].z<-99?bg:shade(base,x,y);
        if(closeup){
            c=c*.45f+bg*.38f;
            if(focus[idx].z>-99)c=shade(focus,x,y)*1.28f+(focus[idx].z<base[idx].z?c*.42f:V{});
        }
        base[idx].color=c;
    }
    if(closeup){arm(q,1);arm(q,-1);}
    printf("P6\n%d %d\n255\n",W,H);
    vector<unsigned char> out;out.reserve(W*H*3);
    for(auto& p:base)for(int i=0;i<3;i++)out.push_back(clamp(int(p.color[i]+.5f),0,255));
    fwrite(out.data(),1,out.size(),stdout);
    return 0;
}
