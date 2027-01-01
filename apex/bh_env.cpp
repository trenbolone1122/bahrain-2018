// Bahrain surroundings: tent village and service road beside the straight, Sakhir Tower, support buildings, car parks,
// roads, outer walls, trees, scrub, desert and the lamps on the night horizon. Owner: city_artist.
//
// Measured: tent tips, cabins, hoarding and marquee from the clip at 0.10 s (3 px rms camera fit); plans of buildings, roads,
// walls and tree rows from OpenStreetMap. Authored: building heights and faces, tree species and sizes, which windows are lit,
// lamp positions along mapped roads, tower details (from an undated daytime photo), and the desert relief.
#include "scene.h"
#include "bh_track.h"
#include "bh_camera_data.h"
#include "bh_env.h"
#include "bh_grass.h"
#include "bh_env_data.h"
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <algorithm>
namespace bh{namespace{
using namespace envdata;using std::vector;using std::min;using std::max;using std::clamp;
struct Rng{uint32_t s;float operator()(){s^=s<<13;s^=s>>17;s^=s<<5;return (s>>8)*(1.f/16777216.f);}float operator()(float a,float b){return a+(b-a)*(*this)();}};
Rng seed(float x,float y,int k=0){uint32_t h=uint32_t(int(x*10)*73856093)^uint32_t(int(y*10)*19349663)^uint32_t(k*83492791)^0x9e3779b9u;h^=h>>16;h*=0x45d9f3bu;h^=h>>16;Rng r{h?h:1u};r();r();return r;}
float hash2(int x,int y){return seed(float(x),float(y),7)();}
float noise(float x,float y){int i=int(std::floor(x)),j=int(std::floor(y));float u=x-i,v=y-j;u=u*u*(3-2*u);v=v*v*(3-2*v);
    return (hash2(i,j)*(1-u)+hash2(i+1,j)*u)*(1-v)+(hash2(i,j+1)*(1-u)+hash2(i+1,j+1)*u)*v;}
float cloud(float x,float y,float size){float r=0,a=.55f;for(int k=0;k<4;k++){r+=a*(2*noise(x/size+17.3f*k,y/size-9.1f*k)-1);a*=.5f;size*=.47f;}return r;}
float smooth(float a,float b,float x){x=clamp((x-a)/(b-a),0.f,1.f);return x*x*(3-2*x);}
constexpr float RX0=-640,RX1=860,RY0=-900,RY1=70;                       // track_artist's ground
float outside(float x,float y){return std::hypot(max(max(RX0-x,x-RX1),0.f),max(max(RY0-y,y-RY1),0.f));}
// One height for everything here. Level near the circuit; low swells and the spoil mounds only in open desert.
float Z(float x,float y){
    const float d=outside(x,y);float z=ground(x,y);if(d<=0)return z;z-=.03f;
    const float open=smooth(420,1100,d);z+=open*(noise(x/170,y/170)*2.6f+noise(x/47,y/47)*.7f);
    const float mound=smooth(20,140,RY0-y)*smooth(120,-160,x)*smooth(-760,-520,x)*smooth(-1500,-1250,y);   // quarry spoil south-east, from the 2017 photo
    return z+mound*std::pow(noise(x/62+9,y/62),2.f)*11;}
V at(float x,float y,float h=0){return {x,y,Z(x,y)+h};}

struct Near{vector<V> p;Near(){for(float s=S0;s<=S1;s+=8)p.push_back(road(s).p);}
    float operator()(float x,float y)const{float d=1e9f;for(V v:p)d=min(d,(v.x-x)*(v.x-x)+(v.y-y)*(v.y-y));return std::sqrt(d);}};
const Near& roadDist(){static Near n;return n;}
bool pitFloor(float x,float y,float m=0){return x>-62-m&&x<428+m&&y<-10+m&&y>-60-m;}
struct Rect{float x0,x1,y0,y1;};
constexpr Rect STANDS[]={{15,379,17,58},{522,735,27,46},{744,778,-338,-95},{123,371,-152,-118},{-530,-395,-275,-62}};
bool stand(float x,float y,float m){for(auto&r:STANDS)if(x>r.x0-m&&x<r.x1+m&&y>r.y0-m&&y<r.y1+m)return true;return false;}
bool blocked(float x,float y,float roadM,float m=1.5f){return pitFloor(x,y,m)||stand(x,y,m)||roadDist()(x,y)<roadM;}

struct Green{int bark,palmBark,leafA,leafB,palmA,palmB,scrub;
Green(Scene&S){bark=S.mat(rgb(0x6d5b48),.9f);palmBark=S.mat(rgb(0x7b654a),.93f);leafA=S.mat(rgb(0x456032),.62f,0,LEAF);leafB=S.mat(rgb(0x5b7440),.6f,0,LEAF);palmA=S.mat(rgb(0x5d7446),.55f,0,LEAF);palmB=S.mat(rgb(0x758457),.58f,0,LEAF);scrub=S.mat(rgb(0x6f7348),.88f,0,LEAF);}};
struct Mats:Green{int cream,creamDark,plinth,coping,frame,glass,dark,steel,white,red,tentIn,asphalt,paveLight,paint,conc,sand[17],grass,wood,farLamp,mastLamp,bulb,sodium,tube,tubeDim,warm,room,floorIn,counter,tyre,car[3],carGlass,tail;
Mats(Scene&S):Green(S){
    cream=S.mat(rgb(0xcdb892),.78f,0,CONCRETE);creamDark=S.mat(rgb(0xa9946f),.82f,0,CONCRETE);plinth=S.mat(rgb(0x7d6e58),.86f,0,CONCRETE);coping=S.mat(rgb(0xd9cdb4),.7f,0,CONCRETE);
    frame=S.mat(rgb(0x4b4e50),.38f,.7f,STEEL);glass=S.mat(rgb(0x1b262c),.05f,0,GLASS);dark=S.mat(rgb(0x1b1c1d),.7f);steel=S.mat(rgb(0xa8acae),.36f,.8f,STEEL);
    white=S.mat(rgb(0xe9e7e0),.6f,0,FABRIC);red=S.mat(rgb(0xa8152a),.64f,0,FABRIC);tentIn=S.mat(rgb(0xb9b6ad),.8f,0,FABRIC);
    asphalt=S.mat({.118f,.111f,.1f},.88f,0,ASPHALT);paveLight=S.mat({.165f,.155f,.138f},.88f,0,CONCRETE);paint=S.mat(rgb(0xcfcdc4),.62f,0,ROADPAINT);conc=S.mat({.27f,.255f,.23f},.85f,0,CONCRETE);
    const int grain=S.texture("assets/road.ppm");for(int i=0;i<17;i++){const float k=.83f+.02125f*i;sand[i]=S.mat(V{2.60f,1.95f,1.08f}*k,.955f,0,CONCRETE,0,{},grain);}   // track_artist's sand, read from the clip
    grass=S.mat(rgb(0x4d6b2c),.95f,0,LEAF);
    wood=S.mat(rgb(0x9a744c),.6f);bulb=S.mat({.8f,.8f,.8f},.4f,0,PLAIN,0,{34,36,38});sodium=S.mat({.8f,.5f,.3f},.4f,0,PLAIN,0,{46,18,3.6f});tube=S.mat({.9f,.9f,.9f},.4f,0,PLAIN,0,{45,46.8f,49.2f});tubeDim=S.mat({.9f,.9f,.9f},.4f,0,PLAIN,0,{15,15.6f,16.4f});farLamp=S.mat({.8f,.8f,.8f},.4f,0,PLAIN,0,{150,158,168});mastLamp=S.mat({.8f,.8f,.8f},.4f,0,PLAIN,0,{600,632,672});warm=S.mat({.9f,.8f,.6f},.4f,0,PLAIN,0,{13,8.4f,4.4f});
    room=S.mat(rgb(0xd2cbbd),.85f);floorIn=S.mat(rgb(0x77706a),.6f);counter=S.mat(rgb(0xe4e1d9),.35f);
    tyre=S.mat(rgb(0x18181a),.85f,0,RUBBER);car[0]=S.mat(rgb(0xb4b8bb),.24f,.55f,PAINT,.8f);car[1]=S.mat(rgb(0xe6e6e2),.28f,0,PAINT,.8f);car[2]=S.mat(rgb(0x3a3d42),.25f,.4f,PAINT,.8f);carGlass=S.mat(rgb(0x0d1215),.04f,0,GLASS);tail=S.mat(rgb(0x7d0b10),.2f,0,PAINT,.7f);
}};
// Quad facing `out`, whichever way its corners were given.
void face(Scene&S,V a,V b,V c,V d,V out,int m,float u=1,float v=1){if(dot(cross(b-a,c-a),out)<0)S.quad(a,d,c,b,m,u,v);else S.quad(a,b,c,d,m,u,v);}
Vert vert(V p,V n,float u=0,float v=0){return {p,unit(n),{u,v}};}
// Smooth grid from points; closed joins the last column to the first. Triangles wind to agree with `flip`.
void grid(Scene&S,const vector<V>&p,int nu,int nv,int m,bool closed,bool flip,bool both=false){
    auto P=[&](int i,int j){i=closed?(i+nu)%nu:clamp(i,0,nu-1);return p[clamp(j,0,nv-1)*nu+i];};vector<V> n(p.size());
    for(int j=0;j<nv;j++)for(int i=0;i<nu;i++){V a=cross(P(i+1,j)-P(i-1,j),P(i,j+1)-P(i,j-1));n[j*nu+i]=unit(flip?a*-1.f:a);}
    for(int j=0;j+1<nv;j++)for(int i=0;i<nu-(closed?0:1);i++){int k=(i+1)%nu;int a=j*nu+i,b=j*nu+k,c=b+nu,d=a+nu;
        auto T=[&](int x,int y,int z){V g=cross(p[y]-p[x],p[z]-p[x]);if(dot(g,g)<1e-14f)return;auto q=[&](int w){return Vert{p[w],len(n[w])>.5f?n[w]:unit(flip?g*-1.f:g),{p[w].x,p[w].y}};};
            if(flip)S.smooth(q(x),q(z),q(y),m);else S.smooth(q(x),q(y),q(z),m);
            if(both){auto r=q;auto o=[&](int w){Vert v=r(w);v.n=v.n*-1.f;v.p=v.p+v.n*.004f;return v;};if(flip)S.smooth(o(x),o(y),o(z),m);else S.smooth(o(x),o(z),o(y),m);}};
        T(a,b,c);T(a,c,d);}}

// ---------- ground outside the track mesh ----------
void desert(Scene&S,const Mats&M){
    auto axis=[](float a,float b){vector<float> v;for(float x=a+2;x<b-2;x+=20)v.push_back(x);v.push_back(b-2);float st=12;for(float x=b+6;x<b+3400;x+=st,st=min(st*1.11f,150.f))v.push_back(x);st=12;vector<float> l;for(float x=a-6;x>a-3400;x-=st,st=min(st*1.11f,150.f))l.push_back(x);std::reverse(l.begin(),l.end());l.insert(l.end(),v.begin(),v.end());return l;};
    const auto X=axis(RX0,RX1),Y=axis(RY0,RY1);auto N=[&](float x,float y){const float e=3;return V{Z(x-e,y)-Z(x+e,y),Z(x,y-e)-Z(x,y+e),2*e};};
    auto P=[&](float x,float y){V p=at(x,y);if(outside(x,y)<=0)p.z-=.05f;return p;};
    for(size_t j=0;j+1<Y.size();j++)for(size_t i=0;i+1<X.size();i++){float x0=X[i],x1=X[i+1],y0=Y[j],y1=Y[j+1];if(x0>RX0&&x1<RX1&&y0>RY0&&y1<RY1)continue;
        auto q=[&](float x,float y){return vert(P(x,y),outside(x,y)<=0?V{0,0,1}:N(x,y),x/8,y/8);};const float mx=(x0+x1)/2,my=(y0+y1)/2;const int m=M.sand[clamp(int(8.5f+(.10f*cloud(mx,my,70)+.05f*cloud(mx,my,190))/.02125f),0,16)];S.smooth(q(x0,y0),q(x1,y0),q(x1,y1),m);S.smooth(q(x0,y0),q(x1,y1),q(x0,y1),m);}}
// Ribbon along a polyline, laid on the ground and left out where `skip` says so.
template<class F> void ribbon(Scene&S,const P2*p,int n,float off,float w,float lift,int m,float step,F skip){
    V a{},b{};bool have=false;
    for(int i=0;i+1<n;i++){V d{p[i+1].x-p[i].x,p[i+1].y-p[i].y,0};float L=len(d);if(L<.05f)continue;
        auto nrm=[&](int k){V e{};if(k>0)e=e+unit(V{p[k].x-p[k-1].x,p[k].y-p[k-1].y,0});if(k+1<n)e=e+unit(V{p[k+1].x-p[k].x,p[k+1].y-p[k].y,0});e=len(e)>.3f?unit(e):unit(d);return V{-e.y,e.x,0};};
        V n0=nrm(i),n1=nrm(i+1);int c=max(1,int(std::ceil(L/step)));
        for(int k=i?1:0;k<=c;k++){float t=float(k)/c;V x=V{p[i].x,p[i].y,0}+d*t,q=unit(mix(n0,n1,t));V l=x+q*(off+w/2),r=x+q*(off-w/2);l.z=Z(l.x,l.y)+lift;r.z=Z(r.x,r.y)+lift;
            bool bad=skip(x.x,x.y);if(have&&!bad)face(S,b,r,l,a,{0,0,1},m,1,1);a=l;b=r;have=!bad;}}}
vector<V> triFan(const P2*p,int n,vector<int>&out){   // ear clipping, anticlockwise outline without the repeated last point
    vector<int> id;for(int i=0;i<n;i++)id.push_back(i);vector<V> v;for(int i=0;i<n;i++)v.push_back({p[i].x,p[i].y,0});auto cr=[&](int a,int b,int c){return cross(v[b]-v[a],v[c]-v[a]).z;};
    int guard=0;while(id.size()>2&&guard++<4000){bool cut=false;const int m=int(id.size());for(int i=0;i<m;i++){int a=id[(i+m-1)%m],b=id[i],c=id[(i+1)%m];float k=cr(a,b,c);if(k<=1e-5f){if(k>-1e-5f){id.erase(id.begin()+i);cut=true;break;}continue;}
            bool in=false;for(int j:id)if(j!=a&&j!=b&&j!=c&&cr(a,b,j)>=0&&cr(b,c,j)>=0&&cr(c,a,j)>=0){in=true;break;}if(in)continue;out.insert(out.end(),{a,b,c});id.erase(id.begin()+i);cut=true;break;}if(!cut)break;}return v;}
float area(const P2*p,int n){float a=0;for(int i=0;i<n;i++){P2 q=p[i],r=p[(i+1)%n];a+=q.x*r.y-r.x*q.y;}return a/2;}
void roads(Scene&S,const Mats&M){
    for(auto&r:ROADS){const P2*p=ROADS_P+r.first;auto skip=[&](float x,float y){return blocked(x,y,r.kind?17.f:14.5f,r.kind?2.f:3.f);};
        ribbon(S,p,r.count,0,r.v,.045f+.006f*r.kind,r.kind?M.asphalt:r.v<4.5f?M.paveLight:M.asphalt,8,skip);
        if(r.kind==2)for(int s:{-1,1})ribbon(S,p,r.count,s*(r.v/2-.35f),.12f,.057f,M.paint,8,skip);
        if(r.kind)for(int s:{-1,1})ribbon(S,p,r.count,s*(r.v/2+.12f),.18f,.14f,M.conc,8,skip);}
    for(auto&r:REST_OF_LAP){const P2*p=REST_OF_LAP_P+r.first;auto skip=[&](float x,float y){return blocked(x,y,30,3);};ribbon(S,p,r.count,0,r.v,.03f,M.asphalt,8,skip);for(int s:{-1,1})ribbon(S,p,r.count,s*(r.v/2-.2f),.15f,.036f,M.paint,8,skip);}
    for(auto&r:GRASS){const P2*p=GRASS_P+r.first;int n=r.count-1;if(n<3)continue;vector<P2> q(p,p+n);if(area(p,n)<0)std::reverse(q.begin(),q.end());bool ok=true;for(auto&a:q)if(outside(a.x,a.y)<=0){ok=false;break;}if(!ok)continue;   // track_artist has the grass inside the rectangle
        vector<int> t;auto v=triFan(q.data(),n,t);for(size_t i=0;i+2<t.size();i+=3)S.tri(at(v[t[i]].x,v[t[i]].y,.03f),at(v[t[i+1]].x,v[t[i+1]].y,.03f),at(v[t[i+2]].x,v[t[i+2]].y,.03f),M.grass);}}

// ---------- planting ----------
// One detail level only. Every palm, tree and shrub is a copy of a full mesh; copies differ by model, yaw and size.
void leaf(Scene&S,V p,V dir,V side,float l,float w,int m){V up=unit(cross(side,dir));V a=p+dir*(l*.45f)+side*w+up*(w*.35f),b=p+dir*(l*.45f)-side*w+up*(w*.35f),t=p+dir*l;S.tri(p,b,t,m);S.tri(p,t,a,m);}
void palm(Scene&S,const Green&M,V b,float h,Rng r){const float lean=r(-.04f,.04f),lean2=r(-.04f,.04f);auto axis=[&](float t){return b+V{lean*h*t*t,lean2*h*t*t,h*t};};
    const int nr=64,ns=20;vector<V> g;for(int j=0;j<=nr;j++){float t=float(j)/nr;V c=axis(t);float R=.25f-.05f*t+.16f*std::exp(-t*14)+(t>.9f?.09f*(t-.9f)*10:0);for(int i=0;i<ns;i++){float a=TAU*(i+.5f*(j&1))/ns;float k=R*(1+.13f*((i+j)&1));g.push_back(c+V{std::cos(a)*k,std::sin(a)*k,0});}}grid(S,g,ns,nr+1,M.palmBark,true,false);
    const V top=axis(1);const int nf=62+int(r()*14),nl=84;
    for(int f=0;f<nf;f++){const float u=(f+.5f)/nf,az=f*2.399963f+r(-.15f,.15f),el=1.35f-2.05f*std::pow(u,.8f)+r(-.08f,.08f),L=h*.12f+r(2.3f,3.f),tw=r(-.12f,.12f);V out{std::cos(az),std::sin(az),0},side{-out.y,out.x,0};const int m=u>.76f?M.palmB:M.palmA;
        auto C=[&](float t){const float a=el-t*(.75f+.35f*u);const float s=L*t;return top+out*(s*std::cos((el+a)/2))+side*(tw*s*t)+V{0,0,s*std::sin((el+a)/2)};};
        const int sg=14;for(int i=0;i<sg;i++){float t0=float(i)/sg,t1=float(i+1)/sg;V p0=C(t0),p1=C(t1),d=unit(p1-p0),up=unit(cross(side,d));float w0=.035f*(1-t0)+.006f,w1=.035f*(1-t1)+.006f;S.quad(p0+side*w0,p0-up*w0*.8f,p1-up*w1*.8f,p1+side*w1,m);S.quad(p0-up*w0*.8f,p0-side*w0,p1-side*w1,p1-up*w1*.8f,m);S.quad(p0-side*w0,p0+side*w0,p1+side*w1,p1-side*w1,m);}
        for(int i=0;i<nl;i++){float t=.12f+.87f*(i+.5f)/nl;V p=C(t),d=unit(C(min(1.f,t+.03f))-C(t-.03f)),up=unit(cross(d,side));if(up.z<0)up=up*-1.f;float ll=(.62f*std::sin(PI*(.12f+.82f*t))+.08f)*r(.86f,1.1f);
            for(int s:{-1,1}){V dir=unit(side*float(s)*r(.74f,.9f)+d*r(.44f,.6f)+up*(.24f-.4f*u+r(-.1f,.1f)));leaf(S,p,dir,unit(cross(dir,up)),ll,.0115f,m);}}}}
void tree(Scene&S,const Green&M,V b,float h,Rng r){const float R=h*r(.3f,.42f),zc=h*.64f,tr=.05f*h*.55f,ph=r(0,TAU);
    vector<V> t;for(int i=0;i<=10;i++){float k=i/10.f;t.push_back(b+V{std::sin(k*2+ph)*.12f*k,std::cos(k*2.3f+ph)*.12f*k,zc*.8f*k});}S.tube(t,tr,M.bark,18);
    const int nb=34;for(int i=0;i<nb;i++){float a=i*2.4f+r(),e=std::acos(clamp(1-1.6f*(i+.5f)/nb,-1.f,1.f));V d{std::sin(e)*std::cos(a),std::sin(e)*std::sin(a),std::cos(e)*.85f};const V c=b+V{0,0,zc}+d*(R*r(.52f,.8f)),root=t[4+i%6],knee=mix(root,c,.55f)+V{0,0,-.1f*R};const float rad=R*r(.26f,.38f);S.tube({root,knee,c},tr*.26f,M.bark,9);
        const int nt=9,nl=74;for(int j=0;j<nt;j++){float z=1-2*(j+.5f)/nt,s=std::sqrt(1-z*z),q=j*2.4f+a;V w{s*std::cos(q),s*std::sin(q),z*.9f};const V p0=mix(knee,c,.55f+.05f*j),p2=c+w*rad,p1=mix(p0,p2,.5f)+V{0,0,.12f*rad};S.tube({p0,p1,p2},.011f,M.bark,5);
            for(int k=0;k<nl;k++){float v=.25f+.8f*(k+r())/nl;V o=v<.5f?mix(p0,p1,v*2):mix(p1,p2,v*2-1),x=unit(V{r(-1,1),r(-1,1),r(-.9f,.9f)}+w*.35f);const V p=o+x*(rad*.42f*r()*r());leaf(S,p,x,unit(cross(x,V{r(-1,1),r(-1,1),.6f})),r(.065f,.12f),r(.017f,.025f),(k+j)%3?M.leafA:M.leafB);}}}}
void shrub(Scene&S,const Green&M,V b,float s,Rng r){for(int j=0;j<26;j++){const float a=j*2.4f+r(-.3f,.3f),e=r(.3f,1.45f);const V d{std::cos(a)*std::cos(e),std::sin(a)*std::cos(e),std::sin(e)};const float L=s*r(.55f,.95f);const V p1=b+d*(L*.5f)+V{0,0,.04f*s},p2=b+d*L+V{r(-.1f,.1f)*s,r(-.1f,.1f)*s,-.05f*s};S.tube({b,p1,p2},.0075f*s,M.bark,5);
        for(int k=0;k<22;k++){const float v=.2f+.8f*(k+r())/22;const V o=v<.5f?mix(b,p1,v*2):mix(p1,p2,v*2-1),x=unit(d+V{r(-.9f,.9f),r(-.9f,.9f),r(-.4f,.6f)});leaf(S,o,x,unit(cross(x,V{r(-1,1),r(-1,1),1})),s*r(.09f,.17f),s*.018f,M.scrub);}}}
constexpr int PALMS=10,ROUND=10,SHRUBS=8;constexpr float PALM_H=6,TREE_H=5.8f;
void hedge(Scene&S,const Mats&M,float x0,float x1,float y0,float y1,float h,int n){Rng r=seed(x0,y0,3);for(float x=x0+.6f;x<x1;x+=1.4f)S.tube({at(x,(y0+y1)/2,-.1f),at(x+.1f,(y0+y1)/2,h*.5f),at(x,(y0+y1)/2+.2f,h*.85f)},.05f,M.bark,8);
    for(int i=0;i<n;i++){V p{r(x0,x1),r(y0,y1),r(.15f,h)};int f=int(r()*7);float in=.35f*r()*r();if(f==0)p.x=x0+in;if(f==1)p.x=x1-in;if(f==2)p.y=y0+in;if(f==3||f>4)p.y=y1-in;if(f==4)p.z=h-in;
        {const float u=(p.x-(x0+x1)/2)/(x1-x0)*2,sh=1-.1f*u*u*u*u-.1f*noise(p.x*.9f,p.y*.9f+4);p.z*=sh;const float g=.78f+.42f*noise(p.x*.8f,p.z*.8f)-.2f*std::pow(p.z/h,3.f);p.y=(y0+y1)/2+(p.y-(y0+y1)/2)*g;}
        p.z+=Z(p.x,p.y);V o=unit(V{(p.x-(x0+x1)/2)/(x1-x0),(p.y-(y0+y1)/2)/(y1-y0),p.z/h-.4f});V d=unit(o+V{r(-.8f,.8f),r(-.8f,.8f),r(-.5f,.9f)});leaf(S,p,d,unit(cross(d,V{r(-1,1),r(-1,1),.5f})),r(.09f,.15f),.029f,i%3?M.leafA:M.leafB);}}
struct Spot{float x,y,size;};
struct Spots{vector<Spot> palms,trees,shrubs;Spots(){
    for(auto&t:TREES){const P2*p=TREES_P+t.first;float carry=2;for(int i=0;i+1<t.count;i++){V a{p[i].x,p[i].y,0},b{p[i+1].x,p[i+1].y,0};float L=len(b-a);for(;carry<L;){V c=mix(a,b,carry/L);Rng r=seed(c.x,c.y,4);carry+=r(6.2f,8.2f);c.x+=r(-.5f,.5f);c.y+=r(-.5f,.5f);
            if(blocked(c.x,c.y,17,3)||std::hypot(c.x-570,c.y+90.6f)<27)continue;const bool dates=std::hypot(c.x-570,c.y+90)<130||(hash2(int(p[0].x),int(p[0].y))<.45f);if(dates)palms.push_back({c.x,c.y,r(4.6f,7.4f)});else trees.push_back({c.x,c.y,r(4.4f,7.2f)});}carry-=L;}}
    palms.push_back({-163.4f,54.5f,4.5f});palms.push_back({-129.6f,62.5f,5.9f});palms.push_back({-103.8f,62.5f,6.4f});     // three crowns behind the tents in the clip at 0.40 s; bearing measured, distance assumed
    Rng r=seed(3,5,9);for(int i=0;i<9000&&shrubs.size()<2600;i++){float x=r(-600,850),y=r(-890,60);if(y>-190&&x<560)continue;if(roadDist()(x,y)<34||stand(x,y,8)||noise(x/40,y/40)<.42f)continue;bool near=false;for(auto&l:REST_OF_LAP)for(int k=0;k<l.count&&!near;k++)near=std::hypot(REST_OF_LAP_P[l.first+k].x-x,REST_OF_LAP_P[l.first+k].y-y)<24;if(!near)shrubs.push_back({x,y,r(.35f,.95f)});}}};
void planting(Scene&S,const Mats&M){hedge(S,M,-39.5f,-19.5f,-28.8f,-26.9f,8.5f,120000);     // green mass past the end of the pit building, placed with pitlane_artist
    for(int i=0;i<10;i++){const V a=mix(V{-44,-26.75f,0},V{-19.4f,-25.95f,0},i/10.f),b=mix(V{-44,-26.75f,0},V{-19.4f,-25.95f,0},(i+1)/10.f),c=(a+b)/2,d=(b-a)/2,n=unit(V{-d.y,d.x,0});S.obox({c.x,c.y,Z(c.x,c.y)+.5f},d*.997f,n*.09f,{0,0,.55f},M.coping);}}   // low pale wall in front of it

// ---------- walls, fences, buildings ----------
void walls(Scene&S,const Mats&M){
    for(auto&w:WALLS){const P2*p=WALLS_P+w.first;for(int i=0;i+1<w.count;i++){V a{p[i].x,p[i].y,0},b{p[i+1].x,p[i+1].y,0};float L=len(b-a);if(L<.3f)continue;V d=(b-a)/L,n{-d.y,d.x,0};const float pitch=w.kind?3.f:4.f;int c=max(1,int(std::round(L/pitch)));
            for(int k=0;k<c;k++){V q=mix(a,b,(k+.5f)/c),e=mix(a,b,float(k)/c);if(blocked(q.x,q.y,24,4))continue;const float hl=L/c/2,z=Z(q.x,q.y);
                if(!w.kind){S.obox({q.x,q.y,z+w.v/2-.1f},d*hl,n*.1f,{0,0,w.v/2+.1f},M.cream);S.obox({q.x,q.y,z+w.v+.05f},d*hl,n*.15f,{0,0,.05f},M.coping);S.obox({e.x,e.y,z+w.v/2+.02f},d*.2f,n*.2f,{0,0,w.v/2+.14f},M.creamDark);}
                else{V f{e.x,e.y,z};S.cyl(f+V{0,0,-.1f},f+V{0,0,w.v},.03f,M.steel,8);for(int j=0;j<7;j++){V g{q.x,q.y,z+.12f+j*(w.v-.16f)/6};const float t=j==6?.021f:.004f;S.obox(g,d*hl,n*t,{0,0,t},M.steel);}}}}}}
// Window or door set back in a wall. o: bottom centre on the wall face, r: along the wall, n: outward.
void opening(Scene&S,const Mats&M,V o,V r,V n,float w,float h,bool door,bool lit){const V u{0,0,1};const float d=.16f;const V i=n*-d;V a=o-r*(w/2),b=o+r*(w/2),c=b+u*h,e=a+u*h;
    face(S,a,b,b+i,a+i,u,M.creamDark);face(S,e,c,c+i,e+i,u*-1.f,M.creamDark);face(S,a,e,e+i,a+i,r,M.creamDark);face(S,b,c,c+i,b+i,r*-1.f,M.creamDark);
    auto bar=[&](V p,V hx,V hz){S.obox(p+i+n*.03f,hx,n*.03f,hz,M.frame);};bar(o+u*.03f,r*(w/2),u*.03f);bar(o+u*(h-.03f),r*(w/2),u*.03f);bar(a+r*.03f+u*(h/2),r*.03f,u*(h/2));bar(b-r*.03f+u*(h/2),r*.03f,u*(h/2));
    if(door){S.obox(o+i+n*.02f+u*(h/2),r*(w/2-.06f),n*.02f,u*(h/2-.05f),M.frame);S.obox(o+i+n*.08f+r*(w*.36f)+u*1.02f,r*.012f,n*.02f,u*.12f,M.steel);return;}
    if(w>1.3f)bar(o+u*(h/2),r*.025f,u*(h/2));face(S,a+i+n*.01f,b+i+n*.01f,c+i+n*.01f,e+i+n*.01f,n,M.glass);S.obox(o+n*.05f-u*.04f,r*(w/2+.08f),n*.09f,u*.04f,M.coping);
    const V bk=n*-2.4f;const float x=w/2+.8f;const V fl=o-u*.75f;V A=fl-r*x+i,B=fl+r*x+i;const float H=2.55f;face(S,A+bk,B+bk,B+bk+u*H,A+bk+u*H,n,M.room);face(S,A,B,B+bk,A+bk,u,M.floorIn);face(S,A+u*H,B+u*H,B+bk+u*H,A+bk+u*H,u*-1.f,M.room);face(S,A,A+bk,A+bk+u*H,A+u*H,r,M.room);face(S,B,B+bk,B+bk+u*H,B+u*H,r*-1.f,M.room);
    if(lit){V p=fl+n*-1.3f+u*(H-.03f);face(S,p-r*.55f-n*.08f,p+r*.55f-n*.08f,p+r*.55f+n*.08f,p-r*.55f+n*.08f,u*-1.f,M.tubeDim);}}
void wallPanel(Scene&S,V a,V b,float z0,float z1,V n,int m){if(z1-z0<.01f||len(b-a)<.01f)return;V lo{0,0,z0},hi{0,0,z1};face(S,a+lo,b+lo,b+hi,a+hi,n,m,len(b-a),z1-z0);}
void building(Scene&S,const Mats&M,const P2*pp,int cnt,float h,int id){
    int n=cnt-1;vector<P2> p(pp,pp+n);float cx=0,cy=0;for(auto&a:p){cx+=a.x/n;cy+=a.y/n;}if(blocked(cx,cy,20,1))return;const float base=Z(cx,cy);Rng r=seed(cx,cy,5);
    float longest=0;int li=0;for(int i=0;i<n;i++){float L=std::hypot(p[(i+1)%n].x-p[i].x,p[(i+1)%n].y-p[i].y);if(L>longest)longest=L,li=i;}
    const int floors=h>5.5f?2:1;const float fh=h/floors;
    for(int i=0;i<n;i++){V a{p[i].x,p[i].y,0},b{p[(i+1)%n].x,p[(i+1)%n].y,0};float L=len(b-a);if(L<.05f)continue;V d=(b-a)/L,o{d.y,-d.x,0};
        wallPanel(S,a,b,base-.6f,base+.35f,o,M.plinth);const int bays=L<3?0:max(1,int(L/3.4f));
        if(!bays)wallPanel(S,a,b,base+.35f,base+h,o,M.cream);
        else for(int f=0;f<floors;f++){const float z0=f?base+f*fh:base+.35f,z1=base+(f+1)*fh,bw=L/bays;for(int k=0;k<bays;k++){V q0=a+d*(k*bw),q1=q0+d*bw,qc=q0+d*(bw/2);bool door=!f&&i==li&&k==bays/2;const float w=door?1.1f:min(1.7f,bw*.55f),wh=door?2.15f:1.25f,s=door?base+.35f:base+f*fh+1.15f;
                if(!door&&r()<.22f){wallPanel(S,q0,q1,z0,z1,o,M.cream);continue;}
                wallPanel(S,q0,q1,z0,s,o,M.cream);wallPanel(S,q0,q1,s+wh,z1,o,M.cream);wallPanel(S,q0,qc-d*(w/2),s,s+wh,o,M.cream);wallPanel(S,qc+d*(w/2),q1,s,s+wh,o,M.cream);opening(S,M,V{qc.x,qc.y,s},d,o,w,wh,door,r()<.16f);
                if(door){V l=qc+o*.09f+V{0,0,s+wh+.32f};S.box(l,{.13f,.13f,.05f},M.frame,.01f);V g=l+V{0,0,-.055f};face(S,g+V{-.09f,-.09f,0},g+V{.09f,-.09f,0},g+V{.09f,.09f,0},g+V{-.09f,.09f,0},{0,0,-1},M.warm);}}
            if(f)S.obox((a+b)/2+o*.02f+V{0,0,base+f*fh},d*(L/2),o*.03f,{0,0,.09f},M.coping);}
        wallPanel(S,a,b,base+h,base+h+.55f,o,M.cream);V ia=a-o*.2f,ib=b-o*.2f;wallPanel(S,ia,ib,base+h,base+h+.55f,o*-1.f,M.cream);S.obox((a+b)/2-o*.1f+V{0,0,base+h+.59f},d*(L/2+.05f),o*.16f,{0,0,.045f},M.coping);}
    vector<int> t;auto v=triFan(p.data(),n,t);for(size_t i=0;i+2<t.size();i+=3)S.tri(v[t[i]]+V{0,0,base+h},v[t[i+1]]+V{0,0,base+h},v[t[i+2]]+V{0,0,base+h},M.conc);
    if(!t.empty())for(int k=0;k<min(5,1+int(longest/14));k++){size_t i=size_t(r()*(t.size()/3))*3;V c=(v[t[i]]+v[t[i+1]]+v[t[i+2]])/3+V{0,0,base+h};S.box(c+V{0,0,.55f},{.62f,.42f,.4f},M.steel,.02f);S.cyl(c+V{0,0,.95f},c+V{0,0,.99f},.3f,M.dark,20);for(int s:{-1,1})S.box(c+V{.45f*s,0,.08f},{.05f,.42f,.08f},M.frame);}
    (void)id;}
void carport(Scene&S,const Mats&M,const P2*p,int cnt,float h){if(cnt!=5)return;V a{p[0].x,p[0].y,0},b{p[1].x,p[1].y,0},c{p[2].x,p[2].y,0};V l=b-a,w=c-b;if(len(l)<len(w)){a=V{p[1].x,p[1].y,0};l=w;w=V{p[0].x,p[0].y,0}-V{p[1].x,p[1].y,0};}const float L=len(l),W=len(w);const int n=max(1,int(L/5.4f));const V d=l/L,e=w/W;if(blocked(a.x+l.x/2+w.x/2,a.y+l.y/2+w.y/2,18,1))return;
    for(int k=0;k<n;k++){vector<V> g;for(int j=0;j<=4;j++)for(int i=0;i<=8;i++){float u=i/8.f,v=(k+j/4.f)/n;V q=a+l*v+w*u;g.push_back(at(q.x,q.y,h-.25f+.75f*4*u*(1-u)-.16f*std::sin(PI*j/4.f)));}grid(S,g,9,5,M.tentIn,false,cross(e,d).z<0,true);}
    for(int k=0;k<=n;k++){V q=a+l*(float(k)/n);vector<V> arc;for(int i=0;i<=8;i++){float u=i/8.f;V s=q+w*u;arc.push_back(at(s.x,s.y,h-.31f+.75f*4*u*(1-u)));}S.tube(arc,.045f,M.steel,8);for(float u:{.03f,.97f}){V s=q+w*u;S.cyl(at(s.x,s.y),at(s.x,s.y,h-.2f),.06f,M.steel,12);S.cyl(at(s.x,s.y),at(s.x,s.y,.25f),.16f,M.conc,12);}}}

// ---------- tent village ----------
void pagoda(Scene&S,const Mats&M,float x,float y,int kind,float tip,int k){const bool red=kind==1,small=kind==2;const float H=small?2.3f:2.55f,h=small?1.35f:2.2f;const V b=at(x,y,.05f);const float T=tip-.2f-b.z;const int nu=48,nv=20;Rng r=seed(x,y,6);
    auto sq=[](float a){float c=std::cos(a),s=std::sin(a);return 1/max(std::fabs(c),std::fabs(s));};
    for(int in=0;in<2;in++){vector<V> g;for(int j=0;j<nv;j++){float t=float(j)/(nv-1),R=h*(1-t)+.07f*t;R=h*std::pow(1-t,1.55f)+.07f;if(j==0)R=h;const float z=H+(T-H)*t;for(int i=0;i<nu;i++){float a=TAU*(i+.5f)/nu,round=smooth(.1f,.8f,t);float q=R*((1-round)*sq(a)+round);const float crease=1+.012f*std::cos(4*a+PI)*(1-t);g.push_back(b+V{std::cos(a)*q*crease,std::sin(a)*q*crease,z-in*.012f});}}grid(S,g,nu,nv,in?M.tentIn:red?M.red:M.white,true,in);}
    for(int s=0;s<4;s++){V d=rot({1,0,0},{0,0,1},s*PI/2),n=rot({0,-1,0},{0,0,1},s*PI/2);vector<V> g;for(int j=0;j<=2;j++)for(int i=0;i<=20;i++){float u=i/10.f-1;g.push_back(b+n*(h+.012f+.012f*std::sin(i*1.3f+k)*j)+d*(u*h)+V{0,0,H-(.17f+.035f*std::cos(i*PI/2))*j});}grid(S,g,21,3,red?M.red:M.white,false,true,true);
        S.obox(b+n*(h-.04f)+V{0,0,H-.05f},d*h,n*.03f,{0,0,.05f},M.steel);V c=b+d*(h-.05f)+n*(h-.05f);S.box(c+V{0,0,H/2},{.032f,.032f,H/2},M.steel,.004f);S.box(c+V{0,0,.012f},{.12f,.12f,.012f},M.steel);}
    S.cyl(b+V{0,0,T-.05f},b+V{0,0,T+.16f},.075f,M.steel,16);S.sphere(b+V{0,0,T+.2f},{.06f,.06f,.06f},M.steel,16,10);
    const int kit=int(r()*3);if(kit<2){for(int i=0;i<2;i++){V c=b+V{r(-.8f,.8f),r(-.8f,.8f),0};S.cyl(c,c+V{0,0,.02f},.24f,M.steel,24);S.cyl(c,c+V{0,0,1.04f},.025f,M.steel,12);S.cyl(c+V{0,0,1.04f},c+V{0,0,1.07f},.33f,M.counter,32);}}else S.box(b+V{0,h*.6f,.5f},{h*.68f,.32f,.5f},M.counter,.02f);
    if(r()<.45f){V c=b+V{0,0,H-.16f};S.box(c,{.62f,.05f,.03f},M.frame,.008f);face(S,c+V{-.6f,-.04f,-.032f},c+V{.6f,-.04f,-.032f},c+V{.6f,.04f,-.032f},c+V{-.6f,.04f,-.032f},{0,0,-1},M.tube);}}
// Flat-roofed cabin, open towards the straight, with a counter and lit ceiling.
void cabin(Scene&S,const Mats&M,float x0,float x1,float y0,float y1,bool lit,int k){const float h=2.95f,xc=(x0+x1)/2,yc=(y0+y1)/2,hx=(x1-x0)/2,hy=(y1-y0)/2,z=.09f;Rng r=seed(x0,y0,7);
    S.box({xc,yc,z-.02f},{hx,hy,.06f},M.conc,.01f);S.box({xc,y1-.05f,z+h/2},{hx,.05f,h/2},M.white,.006f);for(int s:{-1,1})S.box({xc+s*(hx-.05f),yc,z+h/2},{.05f,hy-.02f,h/2},k%3?M.white:M.creamDark,.006f);
    S.box({xc,yc-.35f,z+h+.09f},{hx+.22f,hy+.55f,.09f},M.steel,.02f);S.box({xc,y0-.92f,z+h+.06f},{hx+.24f,.03f,.17f},M.counter,.008f);for(float px:{x0+.09f,x1-.09f})S.box({px,y0-.8f,z+h/2},{.04f,.04f,h/2},M.steel,.005f);
    S.box({xc,y0+.32f,z+.53f},{hx-.75f,.28f,.53f},k%2?M.counter:M.wood,.02f);S.box({xc,y0+.3f,z+1.08f},{hx-.68f,.36f,.022f},M.counter,.006f);
    for(int j=0;j<3;j++)S.box({xc,y1-.28f,z+.9f+j*.48f},{hx-.5f,.17f,.016f},M.wood,.004f);for(int j=0;j<3;j++)for(float bx=x0+.7f;bx<x1-.6f;bx+=r(.13f,.34f)){float bh=r(.1f,.2f);S.cyl({bx,y1-.3f+r(-.05f,.05f),z+.916f+j*.48f},{bx,y1-.3f,z+.916f+j*.48f+bh},r(.025f,.045f),r()<.3f?M.red:r()<.5f?M.leafA:M.counter,12);}
    S.box({x0+.45f,y1-.42f,z+1.f},{.33f,.33f,1.f},M.counter,.03f);
    if(lit)for(int j=0;j<max(1,int(hx));j++){V c{x0+(j+.5f)*2*hx/max(1,int(hx)),yc-.2f,z+h-.05f};S.box(c,{.63f,.06f,.03f},M.frame,.006f);face(S,c+V{-.6f,-.045f,-.032f},c+V{.6f,-.045f,-.032f},c+V{.6f,.045f,-.032f},c+V{-.6f,.045f,-.032f},{0,0,-1},M.tube);}}
void carBody(Scene&S,const Mats&M,V o,float yaw,int paint,bool van){   // lofted saloon or van, wheels, glass and lamps; no maker's marks
    const V f{std::cos(yaw),std::sin(yaw),0},l{-f.y,f.x,0},u{0,0,1};struct K{float x,w,z0,z1;};const float L=van?5.1f:4.75f;
    const vector<K> k=van?vector<K>{{-.5f,.86f,.38f,.62f},{-.495f,.93f,.3f,.95f},{-.44f,.95f,.27f,1.02f},{.18f,.95f,.27f,1.04f},{.36f,.94f,.27f,1.02f},{.455f,.9f,.27f,.86f},{.49f,.84f,.31f,.7f},{.5f,.74f,.38f,.58f}}
        :vector<K>{{-.5f,.7f,.42f,.66f},{-.485f,.82f,.33f,.86f},{-.4f,.89f,.26f,.97f},{-.1f,.91f,.24f,.95f},{.16f,.91f,.24f,.93f},{.33f,.89f,.24f,.84f},{.44f,.84f,.26f,.72f},{.485f,.74f,.31f,.62f},{.5f,.6f,.38f,.54f}};
    auto loft=[&](const vector<K>&q,int m,float e){const int nu=36,ns=5;vector<V> g;int rows=0;for(size_t i=0;i+1<q.size();i++)for(int s=0;s<ns;s++,rows++){float t=float(s)/ns,a=1-t;auto G=[&](float K::*c){float p0=q[i?i-1:0].*c,p1=q[i].*c,p2=q[i+1].*c,p3=q[min(i+2,q.size()-1)].*c;return p1+.5f*t*(p2-p0+t*(2*p0-5*p1+4*p2-p3+t*(3*(p1-p2)+p3-p0)));};(void)a;float X=(q[i].x+(q[i+1].x-q[i].x)*t)*L,w=G(&K::w),z0=G(&K::z0),z1=G(&K::z1);for(int j=0;j<nu;j++){float A=TAU*j/nu,c=std::cos(A),d=std::sin(A);auto se=[&](float v){return std::copysign(std::pow(std::fabs(v),e),v);};g.push_back(o+f*X+l*(se(c)*w)+u*((z0+z1)/2+se(d)*(z1-z0)/2));}}
        grid(S,g,nu,rows,m,true,true);for(int end:{0,rows-1}){V c{};for(int j=0;j<nu;j++)c=c+g[end*nu+j]/float(nu);for(int j=0;j<nu;j++){V a=g[end*nu+j],b=g[end*nu+(j+1)%nu];if(dot(cross(a-c,b-c),f)*(end?1:-1)<0)std::swap(a,b);S.tri(c,a,b,m);}}};
    loft(k,paint,.42f);
    if(van){loft({{-.488f,.82f,.9f,1.75f},{-.45f,.88f,.9f,1.93f},{.1f,.88f,.9f,1.95f},{.2f,.84f,.9f,1.9f},{.3f,.78f,.9f,1.5f},{.385f,.72f,.9f,1.08f}},paint,.36f);loft({{.2f,.86f,1.12f,1.7f},{.24f,.835f,1.1f,1.66f},{.33f,.76f,1.05f,1.38f},{.375f,.7f,1.02f,1.13f}},M.carGlass,.38f);}
    else{loft({{-.36f,.66f,.85f,.99f},{-.27f,.72f,.85f,1.3f},{-.1f,.72f,.85f,1.44f},{.03f,.71f,.85f,1.41f},{.14f,.69f,.85f,1.2f},{.24f,.66f,.85f,.93f}},M.carGlass,.5f);loft({{-.25f,.6f,1.33f,1.375f},{-.1f,.65f,1.42f,1.462f},{.03f,.62f,1.39f,1.43f}},paint,.4f);}
    for(float wx:{-.3f,.3f})for(int s:{-1,1}){V c=o+f*(wx*L)+l*(s*(van?.86f:.81f))+u*.33f;S.cyl(c-l*(s*.1f),c+l*(s*.1f),.33f,M.tyre,36);S.cyl(c+l*(s*.09f),c+l*(s*.106f),.225f,M.steel,28);for(int i=0;i<5;i++){V d=f*std::cos(i*TAU/5)+u*std::sin(i*TAU/5);S.obox(c+l*(s*.112f)+d*.12f,d*.1f,cross(l,d)*.02f,l*.008f,M.frame);}}
    for(int s:{-1,1}){S.sphere(o-f*(L*.482f)+l*(s*.66f)+u*.78f,{.09f,.13f,.075f},M.tail,16,10);S.sphere(o+f*(L*.468f)+l*(s*.64f)+u*.63f,{.1f,.13f,.06f},M.counter,16,10);S.obox(o+f*(L*.17f)+l*(s*(van?1.02f:.98f))+u*1.f,f*.05f,l*.09f,u*.06f,paint);}}
void village(Scene&S,const Mats&M){
    auto patch=[&](float x0,float x1,float y0,float y1,float h,int m){for(float x=x0;x<x1-.1f;x+=12){float e=min(x+12,x1);S.quad(at(x,y0,h),at(e,y0,h),at(e,y1,h),at(x,y1,h),m,1,1);}};
    patch(-215,34.7f,13.6f,20.2f,.02f,M.paveLight);patch(-248,34.7f,20.2f,26.35f,.02f,M.paveLight);patch(-190,34.7f,26.35f,70,.025f,M.paveLight);patch(-240,14,70.01f,132,.055f,M.paveLight);
    vector<V> h{{-222.f,25.2f,0},{-180,24.6f,0},{-105,25.f,0},{-45,24.6f,0},{-25,25.f,0},{-8,26.1f,0},{8,27.2f,0},{15.2f,27.1f,0},{34.7f,27.1f,0}};   // red hoarding, from the clip at 0.40 s
    for(size_t i=0;i+1<h.size();i++){V a=h[i],b=h[i+1],d=unit(b-a),n{d.y,-d.x,0};float L=len(b-a);int c=int(std::round(L/2.4f));for(int k=0;k<c;k++){V q=mix(a,b,(k+.5f)/c),e=mix(a,b,float(k)/c);const float hl=L/c/2;Rng r=seed(q.x,q.y,8);vector<V> g;for(int j=0;j<=5;j++)for(int s=0;s<=10;s++){float u=s/5.f-1,v=j/5.f;g.push_back(q+d*(u*(hl-.012f))+n*(.035f+.012f*std::sin(u*5+k*1.7f)*std::sin(v*PI)+.006f*r())+V{0,0,.1f+1.62f*v});}grid(S,g,11,6,M.red,false,false,true);
            S.box(e+V{0,0,.9f}-n*.03f,{.025f,.025f,.9f},M.steel,.004f);for(float z:{.14f,.9f,1.7f})S.obox(q-n*.02f+V{0,0,z},d*hl,n*.02f,{0,0,.02f},M.steel);S.tube({e-n*.03f+V{0,0,1.3f},e-n*.95f+V{0,0,.05f}},.018f,M.steel,8);S.obox(e-n*.95f+V{0,0,.09f},d*.24f,n*.16f,{0,0,.07f},M.conc);}}
    int k=0;auto cabins=[&](float x,float end){for(;x<end-3;k++){float w=min((k%4==2)?8.4f:6.1f,end-x);cabin(S,M,x,x+w,30.1f+.25f*(k%2),35.7f,k%5!=3,k);x+=w+((k%4==3)?2.2f:.35f);}};
    cabins(-118,-54);cabins(-38.5f,-19);
    auto kiosk=[&](float x0,float x1,float y0,float y1,float h,int wall){V c{(x0+x1)/2,(y0+y1)/2,.1f},e{(x1-x0)/2,(y1-y0)/2,h/2};S.box(c+V{0,0,h/2},e,wall,.02f);S.box(c+V{0,0,h+.05f},{e.x+.12f,e.y+.12f,.05f},M.steel,.012f);for(int g=1;g<4;g++)S.box({x0+(x1-x0)*g/4.f,y0-.006f,.1f+h/2},{.012f,.008f,h/2-.05f},M.frame);
        S.box({c.x,y0-.32f,1.08f},{e.x*.8f,.3f,.022f},M.counter,.006f);for(int g:{-1,1})S.box({c.x+g*e.x*.7f,y0-.3f,.59f},{.03f,.24f,.47f},M.steel,.004f);S.box({c.x,y0-.05f,h-.12f},{e.x*.7f,.05f,.03f},M.frame,.006f);face(S,{c.x-e.x*.68f,y0-.085f,h-.152f},{c.x+e.x*.68f,y0-.085f,h-.152f},{c.x+e.x*.68f,y0-.015f,h-.152f},{c.x-e.x*.68f,y0-.015f,h-.152f},{0,0,-1},M.tube);};
    kiosk(-18.2f,-15.2f,31.2f,33.6f,2.9f,M.white);kiosk(-14.6f,-10.4f,32.f,35.f,3.f,M.cream);kiosk(-3.4f,1.6f,30.8f,33.8f,2.75f,M.cream);
    k=0;for(auto&t:TENTS)pagoda(S,M,t.x,t.y,t.kind,t.tip,k++);
    {   // marquee: polygon roof, end towards the straight; near outline follows the clip silhouette
        const float x0=-300,x1=-235,y0=54,y1=110,yc=78;const int bays=13;const vector<P2> cut{{54,8.9f},{56.5f,9.7f},{64,12.6f},{75,13.f},{85,12.8f},{95.6f,9.8f},{110,6.1f}};
        auto prof=[&](float y){for(size_t i=0;i+1<cut.size();i++)if(y<=cut[i+1].x)return cut[i].y+(cut[i+1].y-cut[i].y)*max(0.f,(y-cut[i].x)/(cut[i+1].x-cut[i].x));return cut.back().y;};
        auto roof=[&](float x,float y){return min(prof(y),9.2f+(x-x0)*.2f);};
        vector<V> g;const int nx=bays*8+1,ny=113;for(int j=0;j<ny;j++)for(int i=0;i<nx;i++){float x=x0+(x1-x0)*i/(nx-1),y=y0+(y1-y0)*j/(ny-1);float sag=std::fabs(std::sin(PI*bays*float(i)/(nx-1)));g.push_back(at(x,y,roof(x,y)-.11f*sag));}grid(S,g,nx,ny,M.white,false,false,true);
        for(int s=0;s<2;s++){float x=s?x1:x0;V n{s?1.f:-1.f,0,0};const int m=56;for(int j=0;j<m;j++){float a=y0+(y1-y0)*j/m,b=y0+(y1-y0)*(j+1)/m;face(S,at(x,a),at(x,b),at(x,b,roof(x,b)),at(x,a,roof(x,a)),n,M.white);if(j%8==0){V c=at(x,a);S.box(c+n*.06f+V{0,0,roof(x,a)/2},{.06f,.09f,roof(x,a)/2},M.steel);}
            S.tube({at(x,a,roof(x,a)-.05f)+n*.05f,at(x,b,roof(x,b)-.05f)+n*.05f},.07f,M.steel,8);}}
        for(float y:{y0,y1})for(int i=0;i<bays*2;i++){float a=x0+2.5f*i,b=a+2.5f;V n{0,y<yc?-1.f:1.f,0};face(S,at(a,y),at(b,y),at(b,y,roof(b,y)),at(a,y,roof(a,y)),n,M.white);if(i%2==0)S.box(at(a,y,roof(a,y)/2)+n*.05f,{.09f,.05f,roof(a,y)/2},M.steel);}
        for(float dy:{-6.f,6.f}){V c=at(x1+.12f,yc+dy,1.3f);S.box(c,{.05f,1.6f,1.3f},M.frame);for(int s:{-1,1})S.box(c+V{.06f,s*.78f,0},{.012f,.7f,1.18f},M.glass);}}
    for(P2 p:{P2{-1.3f,21.2f},P2{27.7f,19.5f}})carBody(S,M,at(p.x,p.y,.02f),0,M.car[0],false);   // two silver cars on the service road, from the clip
    for(int i=0;i<5;i++)carBody(S,M,at(-250-i*3.1f,43+(i%2)*.4f),PI/2+.03f*i,M.car[i%3],i==1);  // parked beyond the hoarding
    for(int i=0;i<4;i++)carBody(S,M,at(-108-i*6.6f,-39.5f),.02f*i,M.car[1],true);          // white vans behind the pit entry
}

// ---------- Sakhir Tower ----------
void ring(Scene&S,V c,const vector<UV>&prof,int m,int nu){vector<V> g;for(auto&q:prof)for(int i=0;i<nu;i++){float a=TAU*i/nu;g.push_back(c+V{std::cos(a)*q.u,std::sin(a)*q.u,q.v});}
    for(size_t j=0;j+1<prof.size();j++){V d{prof[j+1].u-prof[j].u,0,prof[j+1].v-prof[j].v};float nr=d.z,nz=-d.x;for(int i=0;i<nu;i++){int k=(i+1)%nu;auto N=[&](int t){float a=TAU*t/nu;return unit(V{std::cos(a)*nr,std::sin(a)*nr,nz});};V a=g[j*nu+i],b=g[j*nu+k],e=g[(j+1)*nu+k],f=g[(j+1)*nu+i];S.smooth({a,N(i),{}},{b,N(k),{}},{e,N(k),{}},m);S.smooth({a,N(i),{}},{e,N(k),{}},{f,N(i),{}},m);}}}
void tower(Scene&S,const Mats&M){const V c=at(570,-90.6f);const int nu=144;const float fh=4.05f,lob=5.6f;auto R=[](int f){return 16.6f+.42f*f;};   // widens upwards, as in the photo
    ring(S,c,{{19.6f,-.3f},{19.6f,.18f},{0.01f,.18f}},M.conc,nu);
    auto drum=[&](float z0,float z1,float r,int fl){const int n=72;for(int i=0;i<n;i++){float a=TAU*i/n,b=TAU*(i+1)/n;V p{std::cos(a)*r,std::sin(a)*r,0},q{std::cos(b)*r,std::sin(b)*r,0},o=unit(p+q),d=unit(q-p);Rng rr=seed(float(i/4),float(fl),11);
                face(S,c+p+V{0,0,z0},c+q+V{0,0,z0},c+q+V{0,0,z1},c+p+V{0,0,z1},o,M.glass);S.obox(c+p*1.004f+V{0,0,(z0+z1)/2},unit(p)*.06f,V{-p.y,p.x,0}*(.028f/r),{0,0,(z1-z0)/2},M.frame);for(float z:{z0+.05f,z0+.95f,z1-.05f})S.obox(c+(p+q)*.5f+o*.05f+V{0,0,z},d*(len(q-p)/2),o*.05f,{0,0,.03f},M.frame);
                if(i%4==0){V u=unit(p),s{-u.y,u.x,0};V w0=c+u*(r-.15f),w1=c+u*(r-5.2f);for(int g:{-1,1})face(S,w0+s*(.05f*g)+V{0,0,z0},w1+s*(.05f*g)+V{0,0,z0},w1+s*(.05f*g)+V{0,0,z1},w0+s*(.05f*g)+V{0,0,z1},s*float(g),M.room);}
                if(rr()<(fl<0?.75f:.2f)&&i%2==0){V l=c+o*(r-2.4f)+V{0,0,z1-.06f};S.obox(l,d*.62f,o*.1f,{0,0,.04f},M.frame);face(S,l-d*.58f-o*.07f-V{0,0,.045f},l+d*.58f-o*.07f-V{0,0,.045f},l+d*.58f+o*.07f-V{0,0,.045f},l-d*.58f+o*.07f-V{0,0,.045f},{0,0,-1},fl<0?M.warm:M.tubeDim);}}
        ring(S,c,{{r-5.2f,z0},{r-5.2f,z1}},M.room,72);};
    auto rail=[&](float z,float r){for(float h:{.35f,.6f,.85f})ring(S,c+V{0,0,z+h},{{r-.012f,-.012f},{r+.012f,-.012f},{r+.012f,.012f},{r-.012f,.012f},{r-.012f,-.012f}},M.steel,nu);ring(S,c+V{0,0,z+1.1f},{{r-.03f,-.025f},{r+.03f,-.025f},{r+.03f,.025f},{r-.03f,.025f},{r-.03f,-.025f}},M.steel,nu);for(int i=0;i<nu/2;i++){float a=TAU*i/(nu/2);V p=c+V{std::cos(a)*r,std::sin(a)*r,z};S.cyl(p,p+V{0,0,1.1f},.02f,M.steel,8);}};
    drum(.2f,lob,R(0)-1.2f,-1);for(int i=0;i<24;i++){float a=TAU*i/24;V p=c+V{std::cos(a),std::sin(a),0}*(R(0)+.2f);S.cyl(p,p+V{0,0,lob},.28f,M.cream,28);}
    for(int f=0;f<9;f++){const float z=lob+f*fh,r=R(f)+1.5f;ring(S,c+V{0,0,z},{{R(f)-6,.2f},{r-1.7f,.2f},{r-.05f,.42f},{r,.46f},{r,.79f},{r-.05f,.84f},{R(f)-6,.84f}},M.cream,nu);rail(z+.84f,r-.12f);if(f<8)drum(z+.84f,z+fh+.2f,R(f)-1.0f,f);}
    const float zt=lob+8*fh+.84f;drum(zt,zt+3.5f,10.6f,20);ring(S,c+V{0,0,zt+3.5f},{{5,-.02f},{11.6f,-.02f},{11.6f,.4f},{.01f,.4f}},M.cream,nu);ring(S,c+V{0,0,zt+3.9f},{{6.4f,0},{6.4f,2.6f},{.01f,2.6f}},M.creamDark,72);
    // white tensile crown: a ring of peaks with scalloped edges
    const int peaks=12;for(int in=0;in<2;in++){vector<V> g;const int a=288,rn=30;for(int j=0;j<rn;j++)for(int i=0;i<a;i++){float th=TAU*i/a,ph=std::cos(th*peaks),t=float(j)/(rn-1);float rr=9.2f+(11.2f-.62f*(1-ph))*t;float ds=std::hypot(rr-15.2f,(std::acos(clamp(ph,-1.f,1.f))/peaks)*15.2f);float z=4.35f+4.2f*std::exp(-ds*.95f)+.7f*std::exp(-ds*ds*.08f)-1.05f*t*t;g.push_back(c+V{std::cos(th)*rr,std::sin(th)*rr,zt+z-in*.012f});}grid(S,g,a,rn,in?M.tentIn:M.white,true,!in);}
    for(int i=0;i<peaks;i++){float th=TAU*i/peaks;V d{std::cos(th),std::sin(th),0},p=c+d*15.2f+V{0,0,zt};S.cyl(p,p+V{0,0,12.2f},.09f,M.white,16);S.cyl(p+V{0,0,8.6f},p+V{0,0,9.3f},.2f,M.white,20);V e=c+d*20.2f+V{0,0,zt+3.55f};S.tube({e,c+d*(R(8)+1.3f)+V{0,0,zt+.1f}},.05f,M.steel,8);}
    S.cyl(c+V{0,0,zt+6.5f},c+V{0,0,zt+19},.11f,M.steel,16);
    // two-peak entrance canopy on the mapped roof outline, west of the drum
    const V q=at(548.8f,-85.4f);for(int in=0;in<2;in++){vector<V> g;const int a=65,b=29;for(int j=0;j<b;j++)for(int i=0;i<a;i++){float u=i/32.f-1,v=j/14.f-1;float yy=u*13.4f,xx=v*5.4f*(1-.18f*(1-u*u));float d0=std::hypot(xx,yy-6.4f),d1=std::hypot(xx,yy+6.4f);float z=4.5f+5.2f*std::exp(-min(d0,d1)*.5f)+.5f*(u*u+v*v)-.4f;g.push_back(q+V{xx,yy,z-in*.012f});}grid(S,g,a,b,in?M.tentIn:M.white,false,!in);}
    for(int s:{-1,1}){V p=q+V{0,6.4f*s,0};S.cyl(p,p+V{0,0,11.4f},.11f,M.white,20);for(int t:{-1,1}){V e=q+V{5.3f*t,13.3f*s,5.1f};S.tube({e,q+V{4.4f*t,12.f*s,0}},.09f,M.white,14);}}}

// ---------- lamps ----------
void lampHead(Scene&S,const Mats&M,V p,V out,int bulb,float w){V s=unit(cross(out,{0,0,1}));S.obox(p,out*.34f,s*w,{0,0,.05f},M.frame);V g=p-V{0,0,.054f};V q[4]={g-out*.26f-s*(w*.8f),g+out*.26f-s*(w*.8f),g+out*.26f+s*(w*.8f),g-out*.26f+s*(w*.8f)},b=g-V{0,0,.09f};for(int i=0;i<4;i++){V x=q[i],y=q[(i+1)%4],X=b+(x-g)*.6f,Y=b+(y-g)*.6f;face(S,x,y,Y,X,(x+y)/2-g,bulb);}face(S,b+(q[0]-g)*.6f,b+(q[1]-g)*.6f,b+(q[2]-g)*.6f,b+(q[3]-g)*.6f,{0,0,-1},bulb);}
void lamps(Scene&S,const Mats&M){
    for(auto&r:ROADS){if(!r.kind)continue;const P2*p=ROADS_P+r.first;float carry=14;for(int i=0;i+1<r.count;i++){V a{p[i].x,p[i].y,0},b{p[i+1].x,p[i+1].y,0};float L=len(b-a);if(L<.1f)continue;V d=(b-a)/L,n{-d.y,d.x,0};for(;carry<L;carry+=38){V q=a+d*carry+n*(r.v/2+.9f);if(blocked(q.x,q.y,45,6)||outside(q.x,q.y)>1500||hash2(int(q.x),int(q.y))<.3f)continue;V g=at(q.x,q.y);S.cyl(g,g+V{0,0,.5f},.13f,M.conc,14);S.cyl(g,g+V{0,0,8.6f},.07f,M.steel,12);V e=g+V{0,0,9.2f}-n*1.5f;S.tube({g+V{0,0,8.6f},g+V{0,0,9.f}-n*.4f,e},.04f,M.steel,8);lampHead(S,M,e,n*-1.f,r.kind==2?M.bulb:hash2(int(q.x)+5,int(q.y))<.35f?M.sodium:M.bulb,.16f);}carry-=L;}}
    // Horizon lamps from the clip. Below the 700 radiance at which the renderer narrows a floodlight's beam.
    auto mast=[&](const Lamp&l,V look){const V g=at(l.x,l.y),t{l.x,l.y,l.z};if(t.z-g.z<1.5f)return;const bool big=l.kind==1;V o=look-t;o.z=0;o=unit(o);const V w=unit(cross({0,0,1},o)),n=unit(o-V{0,0,.12f}),v=cross(n,w);const int heads=big?3:l.kind==2?2:1;
        S.cyl(g,g+V{0,0,.5f},.3f,M.conc,20);S.cyl(g,t,big?.13f:.09f,M.steel,20);S.obox(t+V{0,0,.03f},w*(big?1.05f:.3f),o*.05f,{0,0,.05f},M.steel);
        for(int i=0;i<heads;i++){const V p=t+w*(.7f*(i-(heads-1)/2.f))+o*.14f+V{0,0,-.02f};const float a=big?.3f:.2f,b=big?.22f:.15f;S.obox(p,w*a,v*b,n*.09f,M.frame);for(int f=-3;f<=3;f++)S.obox(p-n*.13f+w*(f*a*.28f),w*.006f,v*(b*.85f),n*.045f,M.steel);for(int e:{-1,1})S.obox(p+w*(e*(a+.02f))-n*.02f,w*.008f,v*.03f,n*.15f,M.steel);
            const V c=p+n*.094f,x=w*(a-.025f),y=v*(b-.025f);S.quad(c-x-y,c+x-y,c+x+y,c-x+y,big?M.mastLamp:M.farLamp);}};
    for(auto&l:FAR_LAMPS)mast(l,{116,-11.5f,0});for(auto&l:EAST_LAMPS)mast(l,{400,-2,0});
    {   // orange sodium mast beyond Turn 1; seen in the clip at 14-17 s, position approximate
        const V g=at(790,62);S.cyl(g,g+V{0,0,15},.15f,M.steel,20);S.cyl(g,g+V{0,0,.6f},.3f,M.conc,20);S.obox(g+V{0,0,15},V{1.8f,0,0},{0,.05f,0},{0,0,.05f},M.steel);for(int i=0;i<4;i++){V p=g+V{-1.65f+1.1f*i,0,14.86f};V n=unit(V{-.35f,-.75f,-.45f}),u=unit(cross({0,0,1},n)),v=cross(n,u);S.obox(p,n*.08f,u*.2f,v*.16f,M.frame);V f=p+n*.085f;S.quad(f-u*.17f-v*.13f,f+u*.17f-v*.13f,f+u*.17f+v*.13f,f-u*.17f+v*.13f,M.sodium);}}}
}
constexpr int GREENS=PALMS+ROUND+SHRUBS;   // palms, trees and shrubs come first, then the lawn patches of bh_grass.h
int plantModels(){return GREENS+int(grass::lawn().models.size());}
const Scene& plantModel(int i){if(i>=GREENS)return grass::lawn().models.at(i-GREENS);static vector<std::unique_ptr<Scene>> kept(GREENS);auto&s=kept.at(i);if(!s){s=std::make_unique<Scene>();const Green g(*s);const Rng r=seed(i*3.7f+1,11,13);if(i<PALMS)palm(*s,g,{},PALM_H,r);else if(i<PALMS+ROUND)tree(*s,g,{},TREE_H,r);else shrub(*s,g,{},1,r);}return *s;}
// Plants that stood between a long lens and the cars are moved aside, never removed. The views come from the solved rows of
// bh_camera_data.h, so they follow any new solve. First and last frame, then how far the view must stay open.
struct Lens{int a,b;float reach;};
constexpr Lens OPEN_VIEWS[]={{306,491,900},{492,719,150},{720,959,95},{960,1096,1000}};
bool inView(float x,float y,float radius,float height,float spare){const float z=Z(x,y);
    for(auto&o:OPEN_VIEWS)for(int f=o.a;f<=o.b;f+=f+5>o.b&&f<o.b?o.b-f:5){const float*L=detail::LENS[f];const V q{x-L[0],y-L[1],z-L[2]};const float cp=std::cos(L[3]),sp=std::sin(L[3]),d=q.x*cp+q.y*sp;
        if(d<-radius||d>o.reach+radius)continue;const float side=std::abs(q.x*sp-q.y*cp),wide=1/std::cos(L[4]),w=(960+540*std::abs(std::sin(L[5])))/L[6]*std::max(d,0.f)*wide+radius+spare;if(side>w)continue;
        const float mid=std::tan(L[4])*d,h=(540+960*std::abs(std::sin(L[5])))/L[6]*std::max(d,0.f)*wide*1.1f+.5f*spare;if(q.z<mid+h&&q.z+height>mid-h)return true;}
    return false;}
float toLine(float x,float y,const P2*p,int n){float best=1e9f;for(int i=0;i+1<n;i++){const float dx=p[i+1].x-p[i].x,dy=p[i+1].y-p[i].y,l=dx*dx+dy*dy,t=l>0?clamp(((x-p[i].x)*dx+(y-p[i].y)*dy)/l,0.f,1.f):0;best=min(best,std::hypot(p[i].x+dx*t-x,p[i].y+dy*t-y));}return best;}
bool freeGround(float x,float y,float roadM){if(blocked(x,y,roadM,3))return false;for(auto&r:ROADS)if(toLine(x,y,ROADS_P+r.first,r.count)<6)return false;for(auto&r:REST_OF_LAP)if(toLine(x,y,REST_OF_LAP_P+r.first,r.count)<14)return false;
    for(auto&b:BUILDINGS){const P2*p=BUILDINGS_P+b.first;bool in=false;for(int i=0,j=b.count-1;i<b.count;j=i++)if((p[i].y>y)!=(p[j].y>y)&&x<(p[j].x-p[i].x)*(y-p[i].y)/(p[j].y-p[i].y)+p[i].x)in=!in;if(in||toLine(x,y,p,b.count)<4)return false;}return true;}
// Paving, lawn and worn mat of the track mesh on half-metre cells, read once at start-up. Shrubs stand on sand only.
struct Covered{static constexpr int NX=3080,NY=2000;static constexpr float X0=-640,Y0=-900,D=.5f;vector<uint8_t> hard;
    Covered():hard(size_t(NX)*NY,0){vector<float> top(hard.size(),-1e9f);Scene T;track(T);
        for(auto&t:T.tris){const V a=t.a.p,b=t.b.p,c=t.c.p;const float det=(b.x-a.x)*(c.y-a.y)-(c.x-a.x)*(b.y-a.y);if(std::abs(det)<1e-9f)continue;const int f=T.mats[t.mat].finish;const bool h=f==ASPHALT||f==TURF||f==RUNOFF;
            const int i0=max(0,int(std::ceil((min({a.x,b.x,c.x})-X0)/D-.5f))),i1=min(NX-1,int(std::floor((max({a.x,b.x,c.x})-X0)/D-.5f))),j0=max(0,int(std::ceil((min({a.y,b.y,c.y})-Y0)/D-.5f))),j1=min(NY-1,int(std::floor((max({a.y,b.y,c.y})-Y0)/D-.5f)));
            for(int j=j0;j<=j1;j++)for(int i=i0;i<=i1;i++){const float x=X0+(i+.5f)*D,y=Y0+(j+.5f)*D,u=((x-a.x)*(c.y-a.y)-(c.x-a.x)*(y-a.y))/det,v=((b.x-a.x)*(y-a.y)-(x-a.x)*(b.y-a.y))/det;if(u<-1e-4f||v<-1e-4f||u+v>1.0001f)continue;
                const float z=a.z+(b.z-a.z)*u+(c.z-a.z)*v;const size_t k=size_t(j)*NX+i;if(z>top[k]){top[k]=z;hard[k]=h;}}}}
    bool at(float x,float y)const{const int i=int(std::floor((x-X0)/D)),j=int(std::floor((y-Y0)/D));return i>=0&&j>=0&&i<NX&&j<NY&&hard[size_t(j)*NX+i];}
    bool root(float x,float y)const{for(int i=-1;i<=1;i++)for(int j=-1;j<=1;j++)if(at(x+.4f*i,y+.4f*j))return true;return false;}};
void clearViews(Spots&w,const Covered&cover){
    vector<Spot>*sets[3]={&w.palms,&w.trees,&w.shrubs};const float wide[3]={.72f,.52f,.95f},tall[3]={1.62f,1.12f,1.f},gap[3]={5.6f,5.2f,1.5f},roadM[3]={17,17,34};
    for(int k=0;k<3;k++)for(auto&s:*sets[k]){const float R=s.size*wide[k],H=s.size*tall[k];if(!inView(s.x,s.y,R,H,.6f))continue;
        const Spot from=s;bool done=false;   // nearest free place, searched in rings
        for(float d=1.5f;d<90&&!done;d+=1.5f){const int n=max(12,int(TAU*d/1.5f));for(int i=0;i<n&&!done;i++){const float a=TAU*i/n,x=from.x+d*std::cos(a),y=from.y+d*std::sin(a);if(inView(x,y,R,H,1.5f)||!freeGround(x,y,roadM[k])||(k==2&&cover.root(x,y)))continue;
            bool open=true;for(int j=0;j<3&&open;j++)for(auto&o:*sets[j])if(&o!=&s&&std::hypot(o.x-x,o.y-y)<(j==2||k==2?1.5f:max(gap[j],gap[k]))){open=false;break;}
            if(open){s.x=x;s.y=y;done=true;}}}
        if(!done)throw std::runtime_error("no free place for a plant that blocks a camera");}}
const std::vector<PlantPart>& plantParts(){static const vector<PlantPart> list=[]{Spots w;const Covered cover;clearViews(w,cover);w.shrubs.erase(std::remove_if(w.shrubs.begin(),w.shrubs.end(),[&](const Spot&s){return cover.root(s.x,s.y);}),w.shrubs.end());vector<PlantPart> v;int k=0;
    auto put=[&](const vector<Spot>&s,int first,int count,float unitSize,float sink){for(auto&q:s){Rng r=seed(q.x,q.y,14);const float a=r(0,TAU),g=q.size/unitSize,c=g*std::cos(a),d=g*std::sin(a);PlantPart p;p.model=first+(k++*7+int(r()*3))%count;const double m[12]={c,-d,0,q.x,d,c,0,q.y,0,0,g,Z(q.x,q.y)-sink};std::copy(m,m+12,p.transform.m);v.push_back(p);}};
    put(w.palms,0,PALMS,PALM_H,.1f);put(w.trees,PALMS,ROUND,TREE_H,.1f);put(w.shrubs,PALMS+ROUND,SHRUBS,1,.02f);for(auto&q:grass::lawn().parts)v.push_back({GREENS+q.model,q.at});return v;}();return list;}
void environment(Scene&S){const Mats M(S);desert(S,M);roads(S,M);planting(S,M);walls(S,M);int k=0;for(auto&b:BUILDINGS){if(b.kind)carport(S,M,BUILDINGS_P+b.first,b.count,b.v);else building(S,M,BUILDINGS_P+b.first,b.count,b.v,k);k++;}village(S,M);tower(S,M);lamps(S,M);}
}
