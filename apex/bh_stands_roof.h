#pragma once
// Fabric roof, trusses and wind tower of one main stand bay. Origin on the ground below the tower centre line, +X along the road.
// The fabric is a relaxed net: its height is solved between the edge cables, the truss ridges and the ring inside the tower.
#include "bh_stands_plan.h"
#include "stands_chair.h"
namespace bh{namespace standroof{
using namespace standplan;
struct Kit{
    int skin[2],hem,cream,steel,cable,dark,boot,black,grille,lens,concrete[3],pale,white,wall,step,nose,rail,glass,tint,frame,room,floor,ceil,glow,screen,red,door,gravel,rib,panel,spot,clad,ember,truss,front[3],band,core,plate,strip,mast,beacon;
    explicit Kit(Scene& S){
        skin[0]=S.mat(rgb(0x817e77),.62f,0,FABRIC);skin[1]=S.mat(rgb(0x7e7b73),.64f,0,FABRIC);hem=S.mat(rgb(0xaaa69c),.5f,0,PAINT);
        cream=S.mat(rgb(0xe2d9c3),.42f,0,PAINT,.25f);steel=S.mat(rgb(0xb9bcbc),.36f,.85f,STEEL);cable=S.mat(rgb(0x8f9394),.40f,.8f,STEEL);
        dark=S.mat(rgb(0x2a2b2c),.55f,.3f);boot=S.mat(rgb(0x1c1916),.8f,0,FABRIC);black=S.mat(rgb(0x141516),.5f,0,PAINT,.2f);grille=S.mat(rgb(0x202224),.7f,.4f);
        beacon=S.mat(rgb(0xe8e8e8),.4f,0,PLAIN,0,V(26.f,28.f,32.f));
        lens=S.mat(rgb(0xd8dad8),.25f,.6f,STEEL);
        concrete[0]=S.mat(rgb(0x949188),.86f,0,CONCRETE);concrete[1]=S.mat(rgb(0x8e8b82),.88f,0,CONCRETE);concrete[2]=S.mat(rgb(0x9a978e),.84f,0,CONCRETE);
        front[0]=S.mat(rgb(0x868682),.86f,0,CONCRETE);front[1]=S.mat(rgb(0x81817d),.88f,0,CONCRETE);front[2]=S.mat(rgb(0x8b8b87),.84f,0,CONCRETE);band=S.mat(rgb(0xc8c9c7),.60f,0,PAINT,.10f);
        core=S.mat(rgb(0x616573),.8f,0,PAINT);strip=S.mat(rgb(0xc8c8c0),.5f,0,PLAIN,0,V(.75f,.74f,.68f));mast=S.mat(rgb(0xb3adb2),.5f,0,PAINT,.15f);
        pale=S.mat(rgb(0xcdbf9f),.75f,0,PAINT);white=S.mat(rgb(0xe4e4df),.55f,0,PAINT,.15f);wall=S.mat(rgb(0x929593),.82f,0,CONCRETE);
        step=S.mat(rgb(0x928d80),.85f,0,CONCRETE);nose=S.mat(rgb(0xc2bdae),.6f,0,PAINT);rail=S.mat(rgb(0x767672),.48f,.25f,STEEL);plate=S.mat(rgb(0xc6c4bb),.45f,.3f,STEEL);
        glass=S.mat(rgb(0xdfeae6),.03f,0,GLASS);tint=S.mat(rgb(0x9fb4b2),.03f,.05f,GLASS);frame=S.mat(rgb(0x3b3c3b),.42f,.55f,STEEL);
        room=S.mat(rgb(0x8d8270),.8f);floor=S.mat(rgb(0x4a4238),.75f,0,FABRIC);ceil=S.mat(rgb(0xb8b3a6),.8f);glow=S.mat(rgb(0xd0cabc),.5f,0,PLAIN,0,V(2.6f,2.1f,1.45f));
        screen=S.mat(rgb(0x08090b),.15f,0,PLAIN,.6f,V(.35f,.46f,.62f));red=S.mat(rgb(0xa23a2a),.6f,0,PAINT);door=S.mat(rgb(0x5f5647),.55f,0,PAINT);
        gravel=S.mat(rgb(0x9b9384),.95f,0,CONCRETE);rib=S.mat(rgb(0xeceeec),.45f,0,PAINT,.2f);panel=S.mat(rgb(0xd9dbd8),.6f,0,PAINT);spot=S.mat(rgb(0xf0ece2),.4f,0,PLAIN,0,V(26.f,24.5f,21.5f));clad=S.mat(rgb(0x8f969d),.55f,0,PAINT,.1f);truss=S.mat(rgb(0xaea796),.45f,0,PAINT,.2f);ember=S.mat(rgb(0xd8a060),.3f,0,PLAIN,0,V(46.f,17.f,3.2f));
    }
};
inline void slab(Scene& S,float x0,float x1,float y0,float y1,float z0,float z1,int m){if(x1-x0<1e-4f||y1-y0<1e-4f||z1-z0<1e-4f)return;S.obox({(x0+x1)*.5f,(y0+y1)*.5f,(z0+z1)*.5f},{(x1-x0)*.5f,0,0},{0,(y1-y0)*.5f,0},{0,0,(z1-z0)*.5f},m);}
inline void pipe(Scene& S,V a,V b,float r,int m,int k=10){S.cyl(a,b,r,m,k,false);}
inline float arc(float t){return 4*t*(1-t);}
constexpr float TIP_Y=17.2f,TIP_U=HALF-3.7f,TIP_Z=21.6f,HORN_Z=21.6f,END_Z=20.9f,REAR_U=6.8f,REAR_Y=57.0f,REAR_Z=17.6f,BACK_Y=51.0f,BACK_Z=21.4f,CORNER_Y=50.0f,CORNER_Z=19.5f,RING_Z=32.2f;
constexpr float SKIN=.20f;                                     // fabric above the chord centre line
struct Truss{V leg,tip;float low;};
inline V top(const Truss& t,float k){V p=mix(t.leg,t.tip,k);p.z+=.30f*arc(k);return p;}
inline V bottom(const Truss& t,float k){V p=mix(V(t.leg.x,t.leg.y,t.leg.z-t.low),t.tip-V(0,0,.22f),k);p.z+=.35f*arc(k)*(1.12f-.24f*k);return p;}
struct Form{float u0,u1;bool e0,e1;std::vector<Truss> truss;};
inline Form form(int variant){
    Form f;f.e0=variant==1;f.e1=variant==2;f.u0=f.e0?END0-1.6f:-HALF;f.u1=f.e1?END1:HALF;
    const float L=28.0f,LR=25.5f;
    for(float s:{-1.f,1.f}){
        const bool end=s<0?f.e0:f.e1;const float edge=s<0?f.u0:f.u1;
        f.truss.push_back({{s*POST,POST_Y0,L},{s*.22f,TIP_Y+.12f,HORN_Z},3.5f});
        f.truss.push_back({{s*POST,POST_Y0,L},{end?edge-s*.12f:s*TIP_U,TIP_Y+.12f,end?END_Z:TIP_Z},3.5f});
        f.truss.push_back({{s*POST,POST_Y1,LR},{s*REAR_U,REAR_Y-.12f,REAR_Z},2.0f});
        if(end)f.truss.push_back({{s*POST,POST_Y1,LR},{edge-s*.12f,CORNER_Y-.10f,CORNER_Z},2.0f});
    }
    return f;
}
struct Skin{int nx,ny;std::vector<V> p,n;V at(int i,int j)const{return p[j*(nx+1)+i];}V nor(int i,int j)const{return n[j*(nx+1)+i];}
    float height(float x,float y)const{float best=1e9f,z=0;for(auto& q:p){float d=(q.x-x)*(q.x-x)+(q.y-y)*(q.y-y);if(d<best){best=d;z=q.z;}}return z;}};
inline Skin relax(const Form& f){
    Skin k;k.nx=124;k.ny=104;const int W=k.nx+1,H=k.ny+1;k.p.resize(W*H);k.n.resize(W*H);
    std::vector<std::pair<float,float>> tip;                   // front tips, x and z
    if(f.e0)tip.push_back({f.u0,END_Z});else{tip.push_back({-HALF-3.7f,TIP_Z});tip.push_back({-TIP_U,TIP_Z});}
    tip.push_back({0,HORN_Z});
    if(f.e1)tip.push_back({f.u1,END_Z});else{tip.push_back({TIP_U,TIP_Z});tip.push_back({HALF+3.7f,TIP_Z});}
    auto front=[&](float u){size_t i=0;while(i+2<tip.size()&&u>tip[i+1].first)i++;float w=tip[i+1].first-tip[i].first,t=std::clamp((u-tip[i].first)/w,0.f,1.f);
        return V(u,TIP_Y+std::min(1.3f,w*.07f)*arc(t),tip[i].second+(tip[i+1].second-tip[i].second)*t-w*.016f*arc(t)+SKIN*.4f);};
    auto rear=[&](float u){const float a=std::fabs(u);const bool end=u<0?f.e0:f.e1;const float edge=std::fabs(u<0?f.u0:f.u1);
        if(a<REAR_U){float t=(u+REAR_U)/(2*REAR_U);return V(u,REAR_Y-.7f*arc(t),REAR_Z-.15f*arc(t)+SKIN*.4f);}
        float t=(a-REAR_U)/(edge-REAR_U);
        if(end)return V(u,REAR_Y+(CORNER_Y-REAR_Y)*t-1.0f*arc(t),REAR_Z+(CORNER_Z-REAR_Z)*t-.25f*arc(t)+SKIN*.4f);
        float q=(1-t)*(1-t);return V(u,BACK_Y+(REAR_Y-BACK_Y)*q,BACK_Z+(REAR_Z-BACK_Z)*q+SKIN*.4f);};
    std::vector<float> goal(W*H),hold(W*H,0.f);
    for(int j=0;j<H;j++)for(int i=0;i<W;i++){
        const float a=float(i)/k.nx,b=float(j)/k.ny;const float u=f.u0+(f.u1-f.u0)*a;const V F=front(u),R=rear(u);
        V p=mix(F,R,b);const float in=2.1f*arc(b);if(f.e0)p.x+=in*(1-a)*(1-a);if(f.e1)p.x-=in*a*a;
        const int q=j*W+i;const bool side=(i==0&&f.e0)||(i==k.nx&&f.e1);
        if(side)p.z+=2.5f*arc(b);
        if(j==0||j==k.ny||side){goal[q]=p.z;hold[q]=1;}
        for(auto& t:f.truss){V d=t.tip-t.leg;float L2=d.x*d.x+d.y*d.y,s=std::clamp(((p.x-t.leg.x)*d.x+(p.y-t.leg.y)*d.y)/L2,0.f,1.f);V c=top(t,s);
            float r=std::hypot(p.x-c.x,p.y-c.y),w=.75f*std::exp(-(r/.34f)*(r/.34f));if(w>hold[q]){hold[q]=w;goal[q]=c.z+SKIN;}}
        const float r=std::hypot(p.x,(p.y-(POST_Y0+POST_Y1)*.5f));if(r<1.35f&&hold[q]<1){hold[q]=1;goal[q]=RING_Z;}
        k.p[q]=p;if(hold[q]>0)k.p[q].z=mix(V(0,0,p.z),V(0,0,goal[q]),hold[q]).z;
    }
    const float dx=(f.u1-f.u0)/k.nx,dy=36.f/k.ny,wx=1/(dx*dx),wy=1/(dy*dy);
    for(int it=0;it<900;it++)for(int j=1;j<k.ny;j++)for(int i=0;i<W;i++){const int q=j*W+i;if(hold[q]>=1)continue;
        const float l=k.p[q+(i?-1:1)].z,r=k.p[q+(i<k.nx?1:-1)].z;float z=(wx*(l+r)+wy*(k.p[q-W].z+k.p[q+W].z))/(2*wx+2*wy);
        z=k.p[q].z+1.55f*(z-k.p[q].z);k.p[q].z=z+(goal[q]-z)*hold[q];}
    for(int j=0;j<H;j++)for(int i=0;i<W;i++){
        V du=k.at(std::min(i+1,k.nx),j)-k.at(std::max(i-1,0),j),dv=k.at(i,std::min(j+1,k.ny))-k.at(i,std::max(j-1,0));V n=unit(cross(du,dv));if(n.z<0)n=-n;
        if((i==0&&!f.e0)||(i==k.nx&&!f.e1)){n.x=0;n=unit(n);}k.n[j*W+i]=n;}
    return k;
}
inline void lay(Scene& S,const Kit& K,const Form& f,const Skin& k){
    const float T=.0016f;const V C(0,(POST_Y0+POST_Y1)*.5f,0);
    for(int j=0;j<k.ny;j++)for(int i=0;i<k.nx;i++){
        const V m=(k.at(i,j)+k.at(i+1,j+1))*.5f;if(std::hypot(m.x-C.x,m.y-C.y)<.95f)continue;    // open ring, closed by the cap
        const int mat=K.skin[(i/6)&1];auto v=[&](int a,int b,float s){V n=k.nor(a,b);return Vert{k.at(a,b)+n*(T*s),n*s,{float(a)/k.nx*30,float(b)/k.ny*26}};};
        const bool cut=len(k.at(i,j)-k.at(i+1,j+1))<=len(k.at(i+1,j)-k.at(i,j+1));
        for(float s:{1.f,-1.f}){Vert a=v(i,j,s),b=v(i+1,j,s),c=v(i+1,j+1,s),d=v(i,j+1,s);if(cut){S.smooth(a,b,c,mat);S.smooth(a,c,d,mat);}else{S.smooth(a,b,d,mat);S.smooth(b,c,d,mat);}}
    }
    auto edge=[&](std::vector<V> e,float r,int m){S.tube(e,r,m,10);};
    std::vector<V> e;for(int i=0;i<=k.nx;i++)e.push_back(k.at(i,0));edge(e,.055f,K.hem);e.clear();for(int i=0;i<=k.nx;i++)e.push_back(k.at(i,k.ny));edge(e,.055f,K.hem);
    for(int s=0;s<2;s++)if(s?f.e1:f.e0){e.clear();for(int j=0;j<=k.ny;j++)e.push_back(k.at(s?k.nx:0,j));edge(e,.055f,K.hem);}
    // Welded seams: raised 60 mm laps on both faces, at every change of panel.
    for(int i=6;i<k.nx;i+=6)for(int j=0;j<k.ny;j++){V a=k.at(i,j),b=k.at(i,j+1);if(std::hypot(a.x-C.x,a.y-C.y)<1.6f||std::hypot(b.x-C.x,b.y-C.y)<1.6f)continue;V d=unit(b-a);
        for(float s:{1.f,-1.f}){V n=k.nor(i,j)*s,n2=k.nor(i,j+1)*s,w=unit(cross(d,n))*.030f;S.quad(a-w+n*.0035f,a+w+n*.0035f,b+w+n2*.0035f,b-w+n2*.0035f,K.hem);}}
}
inline void lattice(Scene& S,const Kit& K,const Truss& t,int panels){
    std::vector<V> a,b;for(int i=0;i<=panels*3;i++){float k=float(i)/(panels*3);a.push_back(top(t,k));b.push_back(bottom(t,k));}
    S.tube(a,.115f,K.truss,16);S.tube(b,.115f,K.truss,16);
    for(int i=0;i<panels;i++){float k=float(i)/panels,l=float(i+1)/panels,m=(k+l)*.5f;V A=top(t,k),B=bottom(t,k),M=bottom(t,m),C=top(t,l);
        if(i)pipe(S,A,B,.050f,K.truss,12);pipe(S,A,M,.050f,K.truss,12);if(i+1<panels)pipe(S,M,C,.050f,K.truss,12);
        S.sphere(M,{.135f,.135f,.135f},K.truss,14,10);}
    S.sphere(t.tip-V(0,0,.10f),{.26f,.26f,.26f},K.truss,20,12);                 // cast node with the edge cable clamp
    S.cyl(t.tip-V(0,.10f,.10f),t.tip-V(0,.42f,.06f),.10f,K.steel,14);S.obox(t.tip-V(0,.40f,.06f),{.14f,0,0},{0,.02f,0},{0,0,.14f},K.steel);
}
// Tower: four columns through the roof, base beams, pairs of lobed arches and thin rods.
inline void tower(Scene& S,const Kit& K){
    const float R=.43f,ZB=29.0f,ZT=39.0f,cy=(POST_Y0+POST_Y1)*.5f;
    for(float x:{-POST,POST})for(float y:{POST_Y0,POST_Y1}){
        S.cyl({x,y,TERR_Z},{x,y,ZB-.2f},R,K.cream,32);S.cyl({x,y,ZB-.2f},{x,y,39.75f},R,K.mast,32);S.cyl({x,y,39.75f},{x,y,39.83f},R*.86f,K.mast,32);
        S.obox({x,y,TERR_Z+.04f},{.62f,0,0},{0,.62f,0},{0,0,.04f},K.cream);
        for(float z:{23.2f,ZB,ZT-.3f})S.cyl({x,y,z-.10f},{x,y,z+.10f},R+.035f,z>25?K.mast:K.cream,32,true);
    }
    auto side=[&](V a,V b,V in){                               // along one face, `in` points to the middle of the tower
        const V d=unit(b-a);const float L=len(b-a),w=L*.5f;const V M=(a+b)*.5f;
        S.obox(M+V(0,0,ZB),d*(L*.5f-R*.7f),in*.19f,V(0,0,.34f),K.mast);
        pipe(S,M+V(0,0,ZB),M+V(0,0,36.7f),.155f,K.mast,20);
        for(int i=0;i<5;i++){float z=29.80f+i*1.55f;pipe(S,a+V(0,0,z),b+V(0,0,z),.075f,K.mast,12);}
        // Lobed arch: the opening is the union of five circles set round a half circle.
        const float r0=w*.5f-.72f,lobe=.60f,spring=35.95f;const int N=56;
        auto open=[&](float s){float h=spring-1.0f;for(int i=0;i<5;i++){float g=PI*(i+.5f)/5,cx=r0*std::cos(g),cz=r0*std::sin(g)*1.05f,q=lobe*lobe-(s-cx)*(s-cx);if(q>0)h=std::max(h,spring+cz+std::sqrt(q));}return std::min(h,ZT-.32f);};
        for(int bay=0;bay<2;bay++){const V c=a+d*(w*(bay+.5f));const float e=w*.5f-.08f;
            for(int i=0;i<N;i++){float s0=-e+2*e*i/N,s1=-e+2*e*(i+1)/N,h0=open(s0),h1=open(s1);
                for(float g:{1.f,-1.f}){V o=in*(.17f*g);S.quad(c+d*s0+o+V(0,0,h0),c+d*s1+o+V(0,0,h1),c+d*s1+o+V(0,0,ZT),c+d*s0+o+V(0,0,ZT),K.mast);}
                S.quad(c+d*s0+in*.17f+V(0,0,h0),c+d*s1+in*.17f+V(0,0,h1),c+d*s1-in*.17f+V(0,0,h1),c+d*s0-in*.17f+V(0,0,h0),K.mast);}
        }
        S.obox(M+V(0,0,ZT+.04f),d*(L*.5f-R*.6f),in*.24f,V(0,0,.10f),K.mast);
    };
    const V a(-POST,POST_Y0,0),b(POST,POST_Y0,0),c(POST,POST_Y1,0),d(-POST,POST_Y1,0);
    side(a,b,{0,1,0});side(b,c,{-1,0,0});side(c,d,{0,-1,0});side(d,a,{1,0,0});
    for(float s:{-1.f,1.f})pipe(S,{s*POST,cy-POST*.98f,ZB-.05f},{-s*POST,cy+POST*.98f,ZB-.05f},.075f,K.cream,12);   // horizontal cross bracing
    // Cone head: clamp ring, spun cap and finial.
    S.cyl({0,cy,RING_Z-.16f},{0,cy,RING_Z+.14f},1.38f,K.cream,48);
    const float pr[8][2]={{1.36f,.14f},{1.22f,.55f},{1.02f,1.00f},{.74f,1.55f},{.52f,2.35f},{.36f,3.40f},{.22f,4.50f},{.07f,5.55f}};
    for(int i=0;i<7;i++)for(int j=0;j<48;j++){float g=TAU*j/48,h=TAU*(j+1)/48;const float r=pr[i][0],q=pr[i+1][0],z=RING_Z+pr[i][1],y=RING_Z+pr[i+1][1],sl=(r-q)/(y-z);
        auto v=[&](float rr,float zz,float t){return Vert{{rr*std::cos(t),cy+rr*std::sin(t),zz},unit(V(std::cos(t),std::sin(t),sl)),{t,zz}};};
        S.smooth(v(r,z,g),v(r,z,h),v(q,y,h),K.cream);S.smooth(v(r,z,g),v(q,y,h),v(q,y,g),K.cream);}
    S.sphere({0,cy,RING_Z+5.62f},{.13f,.13f,.13f},K.cream,20,12);pipe(S,{0,cy,RING_Z+5.6f},{0,cy,41.1f},.045f,K.mast,14);   // mast above the tower
    for(float x:{-POST,POST})for(float y:{POST_Y0,POST_Y1})pipe(S,{x,y,ZB},{x/POST*.85f,cy+(y<cy?-.85f:.85f),RING_Z},.045f,K.cable,10);   // ring stays
}
// Braced frames on both sides of the tower, front column to rear column, just under the fabric.
inline void sideFrames(Scene& S,const Kit& K){
    for(float x:{-POST,POST}){const V a(x,POST_Y0,28.0f),b(x,POST_Y1,25.2f),c(x,POST_Y0,24.5f),d(x,POST_Y1,23.4f);pipe(S,a,b,.115f,K.truss,16);pipe(S,c,d,.115f,K.truss,16);
        const int n=3;for(int i=0;i<n;i++){const V A=mix(a,b,float(i)/n),B=mix(a,b,float(i+1)/n),C=mix(c,d,float(i)/n),E=mix(c,d,float(i+1)/n);if(i)pipe(S,A,C,.050f,K.truss,12);pipe(S,i%2?C:A,i%2?B:E,.050f,K.truss,12);S.sphere(i%2?C:E,{.135f,.135f,.135f},K.truss,14,10);}}
}
// Dark collar where a column passes the fabric, on both faces.
inline void collar(Scene& S,const Kit& K,const Skin& k,float x,float y){
    const float h=.30f;auto z=[&](float a,float b){return k.height(a,b);};
    V n=unit(V(-(z(x+1.1f,y)-z(x-1.1f,y))/2.2f,-(z(x,y+1.1f)-z(x,y-1.1f))/2.2f,1));V u=unit(cross(V(0,1,0),n)),v=cross(n,u);const V c(x,y,z(x,y));
    for(float s:{1.f,-1.f})for(int i=0;i<36;i++){float g=TAU*i/36,q=TAU*(i+1)/36;auto e=[&](float t,float r,float o){return c+(u*(std::cos(t)*1.15f)+v*std::sin(t))*r+n*(s*o);};
        S.quad(e(g,.36f,h),e(q,.36f,h),e(q,.98f,.10f),e(g,.98f,.10f),K.boot);S.quad(e(g,.98f,.10f),e(q,.98f,.10f),e(q,1.05f,-.06f),e(g,1.05f,-.06f),K.cream);}
}
}}
