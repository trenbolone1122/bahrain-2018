// Grandstands of the Bahrain clip. See bh_stands_plan.h for what is measured and what is authored.
#include "bh_stands.h"
#include "bh_stands_roof.h"
#include "bh_people.h"
#include <memory>
#include <mutex>
namespace bh{
using namespace standplan;using standroof::Kit;using standroof::slab;using standroof::pipe;using standroof::TIP_Y;using standroof::TIP_U;using standroof::TIP_Z;
namespace{
constexpr float SIT=.53f;
inline float jitter(uint32_t a,uint32_t b){uint32_t h=a*374761393u+b*668265263u;h=(h^(h>>13))*1274126177u;return ((h^(h>>16))&0xffffff)/16777216.f;}
// Rail between two tread points: top and knee rails, posts, and thin infill bars where people sit behind it.
void rail(Scene& S,V a,V b,float h,int m,float bars=0){
    const V up(0,0,1),d=b-a;const float L=std::hypot(d.x,d.y);if(L<.08f)return;
    pipe(S,a+up*h,b+up*h,.0240f,m,12);pipe(S,a+up*(h*.52f),b+up*(h*.52f),.0165f,m,8);pipe(S,a+up*.11f,b+up*.11f,.0165f,m,8);
    const int k=std::max(1,int(std::ceil(L/1.9f)));for(int i=0;i<=k;i++){V p=a+d*(float(i)/k);S.cyl(p,p+up*h,.0240f,m,10);S.obox(p+up*.005f,{.055f,0,0},{0,.055f,0},{0,0,.005f},m);}
    if(bars>0){const int n=int(L/bars);for(int i=1;i<n;i++){V p=a+d*(float(i)/n);pipe(S,p+up*.11f,p+up*h,.0065f,m,5);}}
}
template<class F> void split(float a,float b,const std::vector<std::pair<float,float>>& holes,F f){
    float x=a;for(auto& h:holes){if(h.second<=x||h.first>=b)continue;if(h.first>x+.01f)f(x,h.first);x=std::max(x,h.second);}if(b>x+.01f)f(x,b);}
// ---- seating bowl of one bay
void bowl(Scene& S,const Kit& K,int var){
    const float u0=var==1?BOWL0:SHIFT-HALF,u1=var==2?END1:SHIFT+HALF;const auto sec=sections(u0,u1);
    const float X=var==1?FIRST:var==3?FIRST+BAY:FIRST+2*BAY,g1=var==1?u1:var==3?BAY/6+SHIFT:u0;const bool ramp=g1>u0;auto fz=[&](float u){return frontZ(X+u);};      // u0..g1 has the gangway
    std::vector<std::pair<float,float>> doors;for(auto& s:sec)if(s.door<1e8f)doors.push_back({s.door-DOOR*.5f,s.door+DOOR*.5f});
    // Front wall: precast panels 3.0 m wide with open joints, a painted band and a coping.
    const int np=int(std::lround((u1-u0)/3.01f));const float pw=(u1-u0)/np;
    for(int i=0;i<np;i++){const float a=u0+i*pw+.006f,b=u0+(i+1)*pw-.006f;const int m=K.front[int(jitter(i,var)*3)%3];
        const float h=(fz(a)-.14f)*.5f;S.box({(a+b)*.5f,WALL_Y+.09f,h},{(b-a)*.5f,.09f,h},m,.012f);if(var!=1||b>-.9f)slab(S,var==1?std::max(a,-.9f):a,b,WALL_Y-.0025f,WALL_Y,1.85f,2.70f,K.band);      // band height measured in frames 20-270
        slab(S,u0+i*pw,u0+(i+1)*pw,WALL_Y+.12f,WALL_Y+.22f,0,fz(a)-.16f,K.wall);}
    if(g1<u1)slab(S,g1,u1,WALL_Y-.035f,ROW_Y+.02f,4.46f,ROW_Z-.005f,K.front[2]);
    if(ramp){                                                  // sloping coping, gangway floor and the face up to the first seats
        const V a(u0,0,fz(u0)),b(g1,0,fz(g1)),d=(b-a)*.5f,m=(a+b)*.5f;const float y0=WALL_Y-.035f,y1=rowY(1)+.06f;
        S.obox(m+V(0,(y0+ROW_Y)*.5f,-.115f),d,{0,(ROW_Y-y0)*.5f,0},{0,0,.115f},K.concrete[2]);S.obox(m+V(0,(ROW_Y+y1)*.5f,-.10f),d,{0,(y1-ROW_Y)*.5f,0},{0,0,.095f},K.concrete[1]);
        const int n=int(std::lround((g1-u0)/3.f));for(int i=0;i<n;i++){const float p=u0+(g1-u0)*i/n+.004f,q=u0+(g1-u0)*(i+1)/n-.004f;slab(S,p,q,rowY(1)+.002f,rowY(1)+.13f,fz(p)-.12f,rowZ(1)-.40f,K.concrete[i%3]);}
        rail(S,{u0+.03f,WALL_Y+.10f,fz(u0+.03f)},{g1-.03f,WALL_Y+.10f,fz(g1-.03f)},1.05f,K.rail,.115f);}
    slab(S,u0,u1,WALL_Y-.10f,WALL_Y,0,.16f,K.concrete[1]);
    if(g1<u1)rail(S,{g1+.03f,WALL_Y+.10f,ROW_Z},{u1-.03f,WALL_Y+.10f,ROW_Z},1.05f,K.rail,.115f);
    // Light edge along the coping, seen in frames 219-242, and rail brackets on the face of the wall.
    if(g1<u1)slab(S,g1,u1,WALL_Y-.041f,WALL_Y-.034f,ROW_Z-.080f,ROW_Z-.008f,K.band);if(ramp){const V a(u0,WALL_Y-.038f,fz(u0)-.044f),b(g1,WALL_Y-.038f,fz(g1)-.044f);S.obox((a+b)*.5f,(b-a)*.5f,{0,.0035f,0},{0,0,.036f},K.band);}
    const int nb=int(std::lround((u1-u0)/.9f));for(int i=0;i<nb;i++){const float x=u0+(u1-u0)*(i+.5f)/nb,z=fz(x)-.38f;S.box({x,WALL_Y-.045f,z},{.055f,.010f,.055f},K.wall,.004f);S.box({x,WALL_Y-.02f,z},{.03f,.02f,.05f},K.wall);for(float e:{-1.f,1.f})S.cyl({x+e*.055f,WALL_Y-.056f,z},{x+e*.055f,WALL_Y-.066f,z},.012f,K.steel,8);}
    // Treads and risers: L-shaped precast units with a chamfered edge.
    for(int r=0;r<ROWS;r++){const float y=rowY(r),z=rowZ(r);const bool cut=r>=LOW&&r<LOW+DOOR_ROWS;const float under=r==0?.20f:r==LOW?1.0f:RISE+.10f;
        const auto& h=cut?doors:std::vector<std::pair<float,float>>{};
        split(r?u0:std::min(g1,u1),u1,h,[&](float a,float b){const int n=std::max(1,int(std::lround((b-a)/7.5f)));for(int i=0;i<n;i++){const float p=a+(b-a)*i/n+(i?.004f:0),q=a+(b-a)*(i+1)/n-(i+1<n?.004f:0);const int m=K.concrete[int(jitter(r*7+var,i)*3)%3];
            slab(S,p,q,y+.016f,y+ROW+.12f,z-.12f,z,m);S.quad({p,y,z-.016f},{q,y,z-.016f},{q,y+.016f,z},{p,y+.016f,z},m);slab(S,p,q,y,y+.13f,z-under,z-.016f,m);}});
    }
    slab(S,u0,u1,WALK_Y-.02f,HIGH_Y+.02f,WALK_Z-.16f,WALK_Z,K.concrete[1]);
    // Rail in front of the upper tier.
    split(u0,u1,doors,[&](float a,float b){for(auto& s:sec){float p=std::max(a,s.a),q=std::min(b,s.b-AISLE);if(q-p>.4f)rail(S,{p+.05f,HIGH_Y+.06f,HIGH_Z},{q-.05f,HIGH_Y+.06f,HIGH_Z},.95f,K.rail);}});
    // Stairs: half steps with worn painted edges, and a centre handrail every second row in the upper tier.
    for(auto& s:sec){const float a=s.b-AISLE,b=s.b;const bool low=ramp&&b<=g1+.01f;
        if(low){const float z=fz(a),h=rowZ(1)-z;const int n=std::max(2,int(std::ceil(h/.24f)));for(int i=1;i<n;i++){const float y=rowY(1)-.20f*(n-i);slab(S,a+.02f,b-.02f,y,rowY(1)+.02f,z-.05f,z+h*i/n,K.step);slab(S,a+.05f,b-.05f,y+.002f,y+.045f,z+h*i/n,z+h*i/n+.003f,K.nose);}}
        for(int r=low?1:0;r<ROWS;r++){const float y=rowY(r),z=rowZ(r);
            const float zn=r+1==LOW?WALK_Z:r+1<ROWS?rowZ(r+1):TERR_Z,yn=y+ROW;
            if(r+1<ROWS){slab(S,a+.02f,b-.02f,yn-.40f,yn+.02f,z,z+(zn-z)*.5f,K.step);
            slab(S,a+.05f,b-.05f,yn-.398f,yn-.348f,z+(zn-z)*.5f,z+(zn-z)*.5f+.003f,K.nose);}slab(S,a+.05f,b-.05f,y+.018f,y+.068f,z,z+.003f,K.nose);}
        for(int i=1;i<5;i++){const float z=WALK_Z+(HIGH_Z-WALK_Z)*i/5,y=HIGH_Y-.28f*(5-i);slab(S,a+.02f,b-.02f,y,HIGH_Y+.01f,WALK_Z,z,K.step);slab(S,a+.05f,b-.05f,y+.002f,y+.052f,z,z+.003f,K.nose);}
        const float m=(a+b)*.5f;const V p(m,HIGH_Y+.5f,HIGH_Z),q(m,TERR_Y-.3f,rowZ(ROWS-1));
        pipe(S,p+V(0,0,.95f),q+V(0,0,.95f),.022f,K.rail,10);for(int r=LOW;r<ROWS;r+=2)pipe(S,{m,rowY(r)+.5f,rowZ(r)},{m,rowY(r)+.5f,rowZ(r)+.95f+.02f},.022f,K.rail,10);
        const int r0=low?1:0;const V c(m,rowY(r0)+.5f,rowZ(r0)),d(m,WALK_Y-.3f,rowZ(LOW-1));pipe(S,c+V(0,0,.95f),d+V(0,0,.95f),.022f,K.rail,10);for(int r=r0;r<LOW;r+=2)pipe(S,{m,rowY(r)+.5f,rowZ(r)},{m,rowY(r)+.5f,rowZ(r)+.97f},.022f,K.rail,10);
    }
    // Entrances through the upper tier.
    for(auto& d:doors){const float a=d.first,b=d.second,y1=TERR_Y+2.0f,lid=rowZ(LOW+DOOR_ROWS)-.16f;
        slab(S,a,b,HIGH_Y-.02f,y1,WALK_Z-.16f,WALK_Z,K.concrete[1]);
        for(float x:{a-.10f,b+.10f}){slab(S,x-.10f,x+.10f,HIGH_Y+DOOR_ROWS*ROW,y1,WALK_Z-.1f,lid+.05f,K.concrete[0]);
            for(int r=LOW;r<LOW+DOOR_ROWS;r++)slab(S,x-.10f,x+.10f,rowY(r),rowY(r)+ROW,WALK_Z-.1f,rowZ(r)-.001f,K.concrete[0]);
            rail(S,{x,HIGH_Y+.05f,HIGH_Z},{x,HIGH_Y+DOOR_ROWS*ROW,rowZ(LOW+DOOR_ROWS-1)},1.0f,K.rail,.115f);}
        slab(S,a-.2f,b+.2f,HIGH_Y+DOOR_ROWS*ROW-.02f,y1,lid-.12f,lid,K.concrete[0]);
        rail(S,{a-.1f,HIGH_Y+DOOR_ROWS*ROW+.05f,rowZ(LOW+DOOR_ROWS)},{b+.1f,HIGH_Y+DOOR_ROWS*ROW+.05f,rowZ(LOW+DOOR_ROWS)},1.0f,K.rail,.115f);
        slab(S,a,b,y1-.1f,y1,WALK_Z,lid,K.dark);for(float y=33.5f;y<y1-.4f;y+=1.6f)slab(S,(a+b)*.5f-.6f,(a+b)*.5f+.6f,y,y+.10f,lid-.17f,lid-.12f,K.strip);}
    // Raking frames and columns.
    const int nf=int(std::lround((u1-u0)/7.5f));for(int i=0;i<=nf;i++){float x=u0+(u1-u0)*i/nf;x=std::clamp(x,u0+.25f,u1-.25f);
        auto rake=[&](float ya,float za,float yb,float zb,float h){V a(x,ya,za),b(x,yb,zb);standchair::bar(S,a,b,{1,0,0},.22f,h,K.concrete[1]);};
        const bool low=ramp&&x<g1;rake(low?rowY(1)+.35f:WALL_Y+.2f,low?rowZ(1)-1.0f:ROW_Z-.95f,WALK_Y+.8f,WALK_Z-.85f,.40f);rake(WALK_Y+.6f,WALK_Z-.75f,TERR_Y+.6f,TERR_Z-1.05f,.40f);
        for(float y:{WALK_Y+.4f,34.2f}){const float t=y<30?WALK_Z-.9f:WALK_Z-.75f+(y-WALK_Y-.6f)/(TERR_Y-WALK_Y)*(TERR_Z-WALK_Z-.3f)-.3f;slab(S,x-.25f,x+.25f,y-.3f,y+.3f,0,t,K.concrete[0]);}}
}
// ---- boxes, stair cores and the rear of the building
void building(Scene& S,const Kit& K,int var){
    const float u0=var==1?BOWL0:-HALF,u1=var==2?END1:HALF;
    slab(S,u0,u1,TERR_Y-.02f,48.6f,TERR_Z-.30f,TERR_Z,K.concrete[1]);
    {const int k=std::max(1,int(std::lround((u1-u0)/3.76f)));for(int i=0;i<k;i++)S.box({u0+(u1-u0)*(i+.5f)/k,TERR_Y+.09f,TERR_Z-.02f},{(u1-u0)*.5f/k-.005f,.075f,.51f},K.concrete[2],.012f);     // solid parapet behind the last row
     const V a(u0+.04f,TERR_Y+.09f,TERR_Z+.49f),b(u1-.04f,TERR_Y+.09f,TERR_Z+.49f),h(0,0,.55f);pipe(S,a+h,b+h,.021f,K.rail,12);for(int i=0;i<=k;i++){V p=mix(a,b,float(i)/k);pipe(S,p,p+h,.018f,K.rail,10);}}
    const float F1=TERR_Z,C1=17.65f,F2=19.10f,C2=21.00f,RF=22.00f,BK=47.4f;
    for(int side=var==1?1:-1;side<=1;side+=2){                 // no boxes west of the first tower
        const float in=side<0?-GAP0:GAP1,out=side<0?u0:u1,x0=std::min(in,out),x1=std::max(in,out);const int n=std::max(2,int(std::lround((x1-x0)/3.0f)));const float w=(x1-x0)/n;
        // lower level: sliding doors in dark frames behind a small terrace
        slab(S,x0,x1,BOX_Y+.9f,BK,C1,C1+.22f,K.ceil);slab(S,x0,x1,BOX_Y-.35f,BOX_Y+.02f,C1,F2,K.clad);slab(S,x0,x1,BOX_Y,BOX_Y+1.0f,C1-.02f,C1+.2f,K.clad);
        slab(S,x0,x1,BOX_Y-.42f,BOX_Y-.35f,C1-.05f,C1+.10f,K.clad);slab(S,x0,x1,BOX_Y-.44f,BOX_Y-.35f,F2-.14f,F2+.02f,K.clad);
        for(int i=1;i<n*2;i++)slab(S,x0+i*w*.5f-.006f,x0+i*w*.5f+.006f,BOX_Y-.353f,BOX_Y-.349f,C1+.10f,F2-.14f,K.dark);
        slab(S,x0,x1,BOX_Y+.05f,BK,F2-.25f,F2,K.floor);slab(S,x0,x1,BOX_Y-.30f,BK+.2f,C2+.12f,RF-.10f,K.ceil);slab(S,x0-.0f,x1,BOX_Y-.85f,BK+.4f,RF-.10f,RF,K.clad);slab(S,x0,x1,BOX_Y-.85f,BOX_Y-.70f,C2+.05f,RF-.10f,K.clad);
        slab(S,x0,x1,BK,BK+.22f,F1,RF-.1f,K.pale);slab(S,x0,x1,BOX_Y+3.6f,BOX_Y+3.72f,F1,C1,K.room);slab(S,x0,x1,BOX_Y+3.6f,BOX_Y+3.72f,F2,C2+.12f,K.room);
        for(float x:{x0,x1}){float a=x==x0?x:x-.20f;slab(S,a,a+.20f,BOX_Y-.35f,BK,F1,RF-.1f,x==in?K.pale:K.clad);}
        const float fy=BOX_Y+.55f;
        for(int i=0;i<=n;i++){const float x=std::clamp(x0+i*w,x0+.24f,x1-.24f);slab(S,x-.045f,x+.045f,fy-.06f,fy+.06f,F1,C1,K.frame);}
        slab(S,x0+.2f,x1-.2f,fy-.05f,fy+.05f,F1,F1+.09f,K.frame);slab(S,x0+.2f,x1-.2f,fy-.05f,fy+.05f,C1-.12f,C1,K.frame);slab(S,x0+.2f,x1-.2f,fy-.035f,fy+.035f,F1+2.25f,F1+2.32f,K.frame);
        for(int i=0;i<n;i++){const float a=x0+i*w+.05f,b=a+w-.10f,m=(a+b)*.5f;const float p=std::max(a,x0+.25f),q=std::min(b,x1-.25f);
            S.quad({p,fy,F1+.09f},{q,fy,F1+.09f},{q,fy,F1+2.25f},{p,fy,F1+2.25f},K.glass);S.quad({p,fy,F1+2.32f},{q,fy,F1+2.32f},{q,fy,C1-.12f},{p,fy,C1-.12f},K.glass);
            slab(S,m-.03f,m+.03f,fy-.045f,fy+.045f,F1+.09f,F1+2.25f,K.frame);S.cyl({m-.09f,fy-.07f,F1+.95f},{m-.09f,fy-.07f,F1+1.35f},.012f,K.steel,8);
            // room: lit ceiling panels, a screen, a counter and stools
            for(int j=0;j<2;j++)if(jitter(i*2+j,side+7+var)<.72f){const V d(m+(j?.62f:-.62f),fy+.95f,C1-.09f);S.cyl(d+V(0,0,.09f),d,.105f,K.cream,20,false);S.cyl(d+V(0,0,.03f),d+V(0,0,.026f),.088f,K.spot,20);}      // downlights
            if(i%2==0){slab(S,m-.62f,m+.62f,BOX_Y+3.52f,BOX_Y+3.59f,F1+1.45f,F1+2.18f,K.dark);slab(S,m-.59f,m+.59f,BOX_Y+3.515f,BOX_Y+3.52f,F1+1.48f,F1+2.15f,K.screen);}
            else{slab(S,m-.9f,m+.9f,BOX_Y+2.7f,BOX_Y+3.3f,F1+.98f,F1+1.03f,K.door);slab(S,m-.8f,m+.8f,BOX_Y+2.8f,BOX_Y+3.2f,F1,F1+.98f,K.cream);}
            for(int j=0;j<2;j++){float x=m-.6f+j*1.2f,y=BOX_Y+1.75f;S.cyl({x,y,F1+.70f},{x,y,F1+.75f},.19f,K.dark,18);pipe(S,{x,y,F1},{x,y,F1+.70f},.022f,K.steel,10);S.cyl({x,y,F1},{x,y,F1+.012f},.20f,K.steel,18);}
            // upper level: raked glazing with slim mullions
            const float yb=BOX_Y-.28f,yt=BOX_Y-.62f;S.quad({p,yb,F2+.10f},{q,yb,F2+.10f},{q,yt,C2+.05f},{p,yt,C2+.05f},K.tint);
            for(int j=0;j<2;j++){float x=a-.05f+j*w*.5f;x=std::max(x,x0+.03f);standchair::bar(S,{x,yb,F2+.02f},{x,yt,C2+.08f},{1,0,0},.028f,.050f,K.frame);}
            slab(S,m-1.1f,m+1.1f,BOX_Y+.35f,BOX_Y+.95f,F2+.72f,F2+.76f,K.door);slab(S,m-.35f,m+.35f,BOX_Y+.50f,BOX_Y+.53f,F2+.80f,F2+1.2f,K.dark);
        }
        slab(S,x0,x1,BOX_Y-.34f,BOX_Y-.22f,F2,F2+.12f,K.frame);
        for(float x:{-17.7f,-10.3f,-4.95f,4.95f,12.f,19.55f})if(x>x0+.3f&&x<x1-.3f)S.box({x,BOX_Y+.02f,(F1+C1)*.5f},{.36f,.36f,(C1-F1)*.5f-.002f},K.clad,.015f);      // square piers of the lower level
        for(int i=0;i<3;i++){float x=x0+(x1-x0)*(i+.5f)/3;S.box({x,43.6f,RF+.55f},{.9f,.6f,.55f},K.panel,.03f);for(int j=0;j<9;j++)slab(S,x-.8f+j*.2f-.06f,x-.8f+j*.2f+.06f,42.985f,43.0f,RF+.2f,RF+.95f,K.dark);}
    }
    // Gap below the tower: a stair core, beams and landings, open to the front.
    for(float z:{C1+.15f,RF-.35f}){if(var!=1||z<RF-1)slab(S,-GAP0,GAP1,POST_Y0-.28f,POST_Y0+.28f,z-.32f,z+.32f,K.pale);slab(S,-GAP0,GAP1,POST_Y1-.28f,POST_Y1+.28f,z-.32f,z+.32f,K.pale);}
    if(var==1){                                                // west face of the building: a wall beside the columns, and the crossed braces seen in frames 60-167
        slab(S,u0-.25f,u0,TERR_Y,48.4f,0,F1-.3f,K.pale);slab(S,u0-.25f,u0,POST_Y0+.15f,47.6f,F1-.3f,18.95f,K.pale);
        const float a=-POST+.38f,b=GAP1-.04f;for(int i=0;i<2;i++){pipe(S,{a,POST_Y0+(i?.13f:-.13f),i?19.25f:23.35f},{b,POST_Y0+(i?.13f:-.13f),i?23.35f:19.25f},.115f,K.cream,18);}
        S.cyl({(a+b)*.5f,POST_Y0-.16f,21.30f},{(a+b)*.5f,POST_Y0+.16f,21.30f},.26f,K.cream,28);pipe(S,{a,POST_Y0,23.50f},{GAP1+.9f,POST_Y0,23.50f},.115f,K.cream,18);}
    slab(S,-GAP0,GAP1,42.4f,48.4f,C1+.27f,C1+.47f,K.concrete[1]);rail(S,{-GAP0+.05f,42.5f,C1+.47f},{GAP1-.05f,42.5f,C1+.47f},1.05f,K.rail,.115f);
    slab(S,-GAP0,GAP1,BK,BK+.22f,F1,23.4f,K.core);slab(S,-GAP0,GAP1,43.4f,43.6f,C1+.47f,22.9f,K.core);slab(S,-2.1f,2.1f,43.4f,43.6f,F1,C1+.47f,K.core);for(float x:{-2.2f,2.0f})slab(S,x,x+.2f,43.4f,BK,F1,22.9f,K.core);slab(S,-GAP0,GAP1,43.3f,BK,22.9f,23.1f,K.cream);
    for(float z:{F1,C1+.47f}){slab(S,-.55f,.55f,43.36f,43.40f,z,z+2.15f,K.door);slab(S,-.62f,.62f,43.35f,43.365f,z+2.15f,z+2.22f,K.cream);S.cyl({.42f,43.33f,z+1.0f},{.42f,43.33f,z+1.15f},.012f,K.steel,8);slab(S,-.35f,.35f,43.30f,43.36f,z+2.42f,z+2.52f,K.cream);}
    // Bright white lamps behind the lower windows, tracked in frame 167 and 242. The fitting is authored.
    if(var==0)for(float x:{-22.3f,-17.2f,11.95f,15.5f,17.1f}){const float z=15.95f,y=BOX_Y+.62f;S.box({x,y+.07f,z},{.20f,.06f,.13f},K.black,.01f);S.box({x,y,z},{.17f,.012f,.10f},K.beacon);S.cyl({x,y+.06f,z+.12f},{x,y+.06f,z+.40f},.02f,K.steel,10);}
    for(int i=0;i<18;i++){const float z=F1+(C1+.47f-F1)*(i+1)/18,y=47.0f-.19f*i;slab(S,-GAP0+.25f,-2.45f,y-.26f,y,z-.18f,z,K.step);}
    // Rear and under-structure: columns, concourse slab, pointed openings. Not visible in the clip.
    slab(S,u0,u1,38.4f,49.6f,7.1f,7.4f,K.concrete[1]);rail(S,{u0+.05f,49.5f,7.4f},{u1-.05f,49.5f,7.4f},1.05f,K.rail,.115f);rail(S,{u0+.05f,48.5f,TERR_Z},{u1-.05f,48.5f,TERR_Z},1.05f,K.rail,.115f);
    slab(S,u0,u1,38.4f,38.6f,0,TERR_Z-.3f,K.wall);
    const int nc=int(std::lround((u1-u0)/7.5f));for(int i=0;i<=nc;i++){const float x=std::clamp(u0+(u1-u0)*i/nc,u0+.35f,u1-.35f);slab(S,x-.35f,x+.35f,47.6f,48.4f,0,TERR_Z-.3f,K.pale);}
    for(int i=0;i<nc;i++){const float a=u0+(u1-u0)*i/nc+.35f,b=u0+(u1-u0)*(i+1)/nc-.35f,m=(a+b)*.5f,h=(b-a)*.5f;const int N=20;
        for(int j=0;j<N;j++){float s0=a+(b-a)*j/N,s1=a+(b-a)*(j+1)/N;auto o=[&](float s){float q=std::fabs(s-m)/h,g=std::sqrt(std::max(0.f,1.6f*1.6f-(q+.6f)*(q+.6f)));return 10.8f+2.4f*g/1.4832f;};
            for(float y:{47.75f,48.25f})S.quad({s0,y,o(s0)},{s1,y,o(s1)},{s1,y,TERR_Z-.3f},{s0,y,TERR_Z-.3f},K.pale);S.quad({s0,47.75f,o(s0)},{s1,47.75f,o(s1)},{s1,48.25f,o(s1)},{s0,48.25f,o(s0)},K.pale);}}
}
// ---- west end: raked end wall and the landing that sticks out at the front corner, both seen in frames 0-120. The stair behind it is authored.
void westEnd(Scene& S,const Kit& K){
    const float x=BOWL0,g=RAMP_Z;auto P=[&](float y,float z){return V(x-.10f,y,z);};
    for(int r=1;r<ROWS;r++){const float y=rowY(r),z=rowZ(r);slab(S,x-.22f,x+.02f,y,y+ROW,r<LOW+2?0:z-1.3f,z+.02f,r<LOW+2?K.pale:K.concrete[0]);}
    slab(S,x-.22f,x+.02f,WALK_Y,HIGH_Y,0,WALK_Z+.02f,K.pale);slab(S,x-.22f,x+.02f,WALL_Y-.02f,rowY(1),0,g-.004f,K.pale);
    rail(S,P(rowY(1)+.1f,rowZ(1)+.02f),P(WALK_Y,rowZ(LOW-1)+.3f),1.05f,K.rail,.115f);rail(S,P(WALK_Y,WALK_Z),P(HIGH_Y,WALK_Z),1.05f,K.rail,.115f);rail(S,P(HIGH_Y,HIGH_Z),P(TERR_Y,TERR_Z),1.05f,K.rail,.115f);
    const float a=x-3.60f,b=x-.22f,y0=WALL_Y-.10f,y1=23.60f,c=.22f;
    slab(S,a+c,b,y0+c,y1-c,g-.25f,g,K.concrete[1]);slab(S,a,b,y0,y0+c,2.85f,g+.15f,K.concrete[2]);slab(S,a,a+c,y0+c,y1,2.85f,g+.15f,K.concrete[2]);slab(S,a+c+1.45f,b,y1-c,y1,2.85f,g+.15f,K.concrete[2]);slab(S,a+c,a+c+1.45f,y1-c,y1,g-.25f,g,K.concrete[1]);
    rail(S,{a+.11f,y0+.11f,g+.15f},{b-.02f,y0+.11f,g+.15f},1.05f,K.rail,.115f);rail(S,{a+.11f,y0+.11f,g+.15f},{a+.11f,y1-.05f,g+.15f},1.05f,K.rail,.115f);rail(S,{a+c+1.50f,y1-.11f,g+.15f},{b-.02f,y1-.11f,g+.15f},1.05f,K.rail,.115f);
    for(float u:{a+.20f,b-.30f}){S.cyl({u,y1-.20f,0},{u,y1-.20f,2.85f},.09f,K.red,20);S.obox({u,y1-.20f,.012f},{.17f,0,0},{0,.17f,0},{0,0,.012f},K.steel);}
    const int n=16;const float w0=a+c+.05f,w1=a+c+1.40f,run=.185f;for(int i=1;i<n;i++){const float z=g-g*i/n,y=y1+run*(i-1);slab(S,w0,w1,y,y+run+.03f,z-.04f,z,K.step);slab(S,w0+.03f,w1-.03f,y+run-.02f,y+run+.03f,z,z+.003f,K.nose);}
    for(float u:{w0,w1}){standchair::bar(S,{u,y1,g-.16f},{u,y1+run*n,.02f},{1,0,0},.025f,.11f,K.steel);rail(S,{u,y1,g},{u,y1+run*(n-1),g/n},1.0f,K.rail);}
}
// ---- east end wall with landings and a switchback stair, as in the 2024 photograph
void endWall(Scene& S,const Kit& K,int var){
    if(var==1){westEnd(S,K);return;}
    const float x=var==1?END0:END1,o=var==1?-1.f:1.f;auto box=[&](float a,float b,float y0,float y1,float z0,float z1,int m){slab(S,std::min(x+o*a,x+o*b),std::max(x+o*a,x+o*b),y0,y1,z0,z1,m);};
    for(int r=0;r<ROWS;r++){const float y=rowY(r),z=rowZ(r);box(-.02f,.22f,y,y+ROW,r<LOW+2?0:z-1.3f,z+.02f,r<LOW+2?K.pale:K.concrete[0]);}
    box(-.02f,.22f,WALK_Y,HIGH_Y,0,WALK_Z+.02f,K.pale);box(0,.24f,WALL_Y-.02f,ROW_Y,0,ROW_Z,K.pale);
    auto P=[&](float y,float z){return V(x+o*.10f,y,z);};
    rail(S,P(ROW_Y+.1f,ROW_Z+.02f),P(WALK_Y,rowZ(LOW-1)+.3f),1.05f,K.rail,.115f);rail(S,P(WALK_Y,WALK_Z),P(HIGH_Y,WALK_Z),1.05f,K.rail,.115f);rail(S,P(HIGH_Y,HIGH_Z),P(TERR_Y,TERR_Z),1.05f,K.rail,.115f);
    box(0,5.2f,TERR_Y+.4f,48.6f,TERR_Z-.30f,TERR_Z,K.concrete[1]);auto Q=[&](float a,float y,float z){return V(x+o*a,y,z);};
    rail(S,Q(5.1f,TERR_Y+.5f,TERR_Z),Q(5.1f,48.5f,TERR_Z),1.05f,K.rail,.115f);rail(S,Q(.1f,TERR_Y+.5f,TERR_Z),Q(5.1f,TERR_Y+.5f,TERR_Z),1.05f,K.rail,.115f);rail(S,Q(.1f,48.5f,TERR_Z),Q(5.1f,48.5f,TERR_Z),1.05f,K.rail,.115f);
    for(float y:{38.6f,43.f,47.8f}){box(0,5.0f,y-.2f,y+.2f,TERR_Z-.75f,TERR_Z-.3f,K.concrete[0]);box(3.9f,4.4f,y-.25f,y+.25f,0,TERR_Z-.75f,K.concrete[0]);}
    box(.3f,1.6f,44.4f,46.4f,0,TERR_Z-.75f,K.red);
    // two flights to the mid landing, two to the ground
    float z=TERR_Z;for(int f=0;f<4;f++){const float x0=f%2?1.75f:.30f+1.45f*2,w=1.35f;const bool back=f%2;const int n=20;const float ya=back?33.2f:39.4f-.0f;(void)ya;
        for(int i=0;i<n;i++){const float t=z-(TERR_Z/4)*(i+1)/n;const float y=back?32.6f+.29f*i:38.4f-.29f*i;box(x0,x0+w,y-.29f,y+.01f,t-.17f,t,K.step);box(x0+.03f,x0+w-.03f,back?y-.29f:y-.04f,back?y-.24f:y+.01f,t,t+.003f,K.nose);}
        const float z1=z-TERR_Z/4,y0=back?32.3f:38.4f,y1=back?38.1f:32.6f;for(float a:{x0+.04f,x0+w-.04f})rail(S,Q(a,y0,z-.18f),Q(a,y1,z1),1.0f,K.rail);
        if(f<3){const float yl=back?38.1f:31.0f;box(1.70f,4.60f,yl,yl+1.4f,z1-.2f,z1,K.concrete[1]);rail(S,Q(1.75f,back?yl+1.35f:yl+.05f,z1),Q(4.55f,back?yl+1.35f:yl+.05f,z1),1.05f,K.rail,.115f);
            for(float a:{1.9f,4.4f})box(a-.12f,a+.12f,yl+.55f,yl+.80f,0,z1-.2f,K.concrete[0]);}
        z=z1;}
}
struct Lamp{V p,u,v,e;};
// ---- everything hung from the roof. Fixture bodies are in the bay mesh; the emitters go into the world as lights.
constexpr float LAMP_Y=27.3f,HEAD=.20f,PITCH=.84f,LAMP_L=2900;constexpr int HEADS=9;constexpr float ROW_DX=.40f,ROW_L=3.72f;     // rows sit a little past the tower line
constexpr float LAMP_AIM[HEADS]={-9.5f,2.0f,-7.5f,-3.0f,-10.0f,4.0f,-8.5f,-.5f,-9.0f};     // y on the ground each head points at, in order of x
inline float lampZ(bool tower){return tower?22.0f:22.7f;}       // measured: rows at a tower hang lower than rows between towers
V lampAim(int i,float z){return unit(V(0,LAMP_AIM[i]-LAMP_Y,-z));}
void row(Scene& S,const Kit& K,float x,float LAMP_Z){
    const V r(1,0,0);
    for(float d:{0.f,.42f}){pipe(S,{x-ROW_L,LAMP_Y,LAMP_Z+.52f+d},{x+ROW_L,LAMP_Y,LAMP_Z+.52f+d},.030f,K.steel,12);}
    for(int i=0;i<=12;i++){float a=x-ROW_L+.05f+(ROW_L-.05f)*i/6.f;pipe(S,{a,LAMP_Y,LAMP_Z+.52f},{a,LAMP_Y,LAMP_Z+.94f},.013f,K.steel,6);if(i<12)pipe(S,{a,LAMP_Y,LAMP_Z+.52f},{a+(ROW_L-.05f)/6.f,LAMP_Y,LAMP_Z+.94f},.010f,K.steel,6);}
    for(int i=0;i<HEADS;i++){const V n=lampAim(i,LAMP_Z),up=unit(cross(n,r)),c(x+(i-4)*PITCH,LAMP_Y,LAMP_Z),b=c-n*.03f;
        S.cyl(c-n*.004f,c-n*.10f,.275f,K.lens,40);S.cyl(c-n*.10f,c-n*.24f,.20f,K.black,32);S.cyl(c-n*.24f,c-n*.40f,.115f,K.black,24);
        for(int j=0;j<16;j++){float g=TAU*j/16;V d=r*std::cos(g)+up*std::sin(g);S.obox(c-n*.17f+d*.215f,d*.030f,cross(n,d)*.004f,n*.062f,K.black);}      // cooling fins
        for(int j=0;j<40;j++){float g=TAU*j/40,h=TAU*(j+1)/40;V d=r*std::cos(g)+up*std::sin(g),e=r*std::cos(h)+up*std::sin(h);S.quad(c+d*.275f+n*.035f,c+e*.275f+n*.035f,c+e*.275f-n*.004f,c+d*.275f-n*.004f,K.black);S.quad(c+d*.268f-n*.004f,c+e*.268f-n*.004f,c+e*.268f+n*.035f,c+d*.268f+n*.035f,K.lens);}
        for(float s:{-1.f,1.f})pipe(S,b-n*.14f+r*(s*.225f),V(c.x+s*.225f,LAMP_Y,LAMP_Z+.50f),.012f,K.steel,8);pipe(S,{c.x-.225f,LAMP_Y,LAMP_Z+.50f},{c.x+.225f,LAMP_Y,LAMP_Z+.50f},.012f,K.steel,8);}
    S.obox({x+2.2f,LAMP_Y+.10f,LAMP_Z+.75f},{.22f,0,0},{0,.07f,0},{0,0,.15f},K.black);
}
void hung(Scene& S,const Kit& K,const standroof::Form& f,const standroof::Skin& k){
    // centre row, on rods from the paired trusses
    const float LAMP_Z=lampZ(true),MID=lampZ(false);row(S,K,ROW_DX,LAMP_Z);if(!f.e1)row(S,K,HALF+ROW_DX,MID);const auto& c=f.truss[0];for(float s:{-1.f,1.f}){const float t=(POST_Y0-LAMP_Y)/(POST_Y0-TIP_Y-.12f);V b=standroof::bottom(c,t);b.x=s*std::fabs(b.x);pipe(S,{s*2.3f,LAMP_Y,LAMP_Z+.94f},{b.x,b.y,b.z},.022f,K.steel,10);pipe(S,{s*.6f,LAMP_Y,LAMP_Z+.94f},b,.012f,K.cable,8);}
    for(float s:{-1.f,1.f}){
        const bool end=s<0?f.e0:f.e1;const auto& d=f.truss[s<0?1:(f.e0?5:4)];
        if(!end){const float t=(POST_Y0-LAMP_Y)/(POST_Y0-TIP_Y-.12f);V b=standroof::bottom(d,t);     // the row between two bays hangs from by two cables
            for(float h:{0.f,.42f}){std::vector<V> p;for(int i=0;i<=16;i++){float q=i/16.f;p.push_back({b.x+(s*(HALF)-b.x)*q,LAMP_Y,b.z+h*.35f+(MID+.98f+h*.5f-b.z)*q});}S.tube(p,.026f,K.cable,10);}
            }
        // loudspeakers on the roof of the boxes, dark shapes beside the amber lamps in the clip
        if(s<0&&f.e0)continue;
        const float x=s*16.9f,y=41.6f,z=22.0f+.62f;const V o=unit(V(0,-.92f,-.39f)),q=unit(cross(o,V(1,0,0)));
        for(int i=0;i<2;i++){const V p=V(x+s*(i*.86f-.43f),y,z);S.obox(p,V(.40f,0,0),q*.31f,o*.27f,K.black);S.obox(p+o*.272f,V(.37f,0,0),q*.28f,o*.006f,K.grille);S.cyl(p+o*.279f,p+o*.283f,.20f,K.black,32);}
        for(float e:{-.8f,-.06f,.06f,.8f})pipe(S,{x+e,y+.1f,z},{x+e,y+.1f,22.0f},.020f,K.steel,8);
    }
}
struct Up{V p,n;float hu,hv,power;bool warm=false;};                             // amber floods aimed up into the fabric: eight at the tower columns, two at the middle of the bay (positions tracked through clip frames 143-200)
std::vector<Up> uplights(int bay){
    std::vector<Up> r;
    for(float s:{-1.f,1.f}){const bool open=s<0&&bay==0;          // the roof beyond the west end only gets spill
        if(!open)r.push_back({{s*(POST+.62f),POST_Y0-.10f,23.90f},unit(V(s*.58f,.04f,.80f)),.24f,.18f,5600.f});      // front column, along the bay
        r.push_back({{s*POST,POST_Y0+.76f,23.95f},unit(V(-s*.10f,.36f,1)),.30f,.22f,open?1500.f:5600.f});                // front column, into the cone
        if(!open)r.push_back({{s*(POST+1.05f),POST_Y1+.05f,24.10f},unit(V(s*.93f,-.30f,.12f)),.30f,.22f,12000.f});      // rear column, along the bay
        r.push_back({{s*(POST-1.55f),POST_Y1-.40f,23.85f},unit(V(-s*.25f,-.30f,1)),.26f,.19f,2600.f});}        // inner side of the rear column
    // One lamp each side of the middle of the bay, close below the fabric and aimed across it at the next bay.
    for(float s:{-1.f,1.f}){const float x=s*18.6f;if(x>(bay?-HALF:BOWL0)&&x<(bay<BAYS-1?HALF:END1))r.push_back({{x,40.4f,23.10f},unit(V(s*.90f,-.10f,.22f)),.15f,.11f,3600.f,true});}
    return r;
}
void bayModel(Scene& S,int var){
    Kit K(S);bowl(S,K,var);building(S,K,var);if(var==1||var==2)endWall(S,K,var);
    const auto f=standroof::form(var);const auto k=standroof::relax(f);standroof::lay(S,K,f,k);for(auto& t:f.truss)standroof::lattice(S,K,t,t.low>3?7:5);standroof::sideFrames(S,K);
    standroof::tower(S,K);for(float x:{-POST,POST})for(float y:{POST_Y0,POST_Y1})standroof::collar(S,K,k,x,y);
    hung(S,K,f,k);
    for(int g=0;g<2;g++){const float s=g?1.f:-1.f;if(!(g?f.e1:f.e0)){V a(s*TIP_U,TIP_Y+.12f,TIP_Z-.1f);pipe(S,a,{s*HALF,TIP_Y+.12f,TIP_Z-.1f},.085f,K.cream,14);}}
    // uplight fixtures on the roof of the boxes
    const int bay=var==1?0:var==2?BAYS-1:var==3?1:2;for(auto& q:uplights(bay)){const V p=q.p,n=q.n,e=std::fabs(n.x)>.9f?V(0,1,0):V(1,0,0),u=unit(e-n*dot(e,n)),v=cross(n,u);const bool post=p.y<POST_Y0+1&&p.z>23.5f;
        S.obox(p-n*.10f,u*(q.hu+.035f),v*(q.hv+.035f),n*.085f,K.black);S.cyl(p-u*(q.hu+.07f)-n*.1f,p+u*(q.hu+.07f)-n*.1f,.016f,K.steel,10);
        const V g=p-V(0,q.hv+.045f,.06f);S.cyl(g,g-V(0,.012f,0),.085f,K.ember,20);                       // glow of the lens towards the track: the amber points in the clip
        for(int i=0;i<7;i++)S.obox(p-n*.205f+u*((i-3)*q.hu*.27f),u*.005f,v*q.hv*.85f,n*.022f,K.black);
        if(post){const float s=p.y<POST_Y0?-1.f:1.f;S.obox(V(p.x,POST_Y0+s*.30f,p.z-.20f),{.05f,0,0},{0,.36f,0},{0,0,.03f},K.steel);}else for(float s:{-1.f,1.f})pipe(S,p+u*(s*(q.hu+.06f))-n*.1f,V(p.x+s*(q.hu+.06f),p.y,22.00f),.024f,K.steel,10);}
}
// ---- Turn 1 and University stands: one bay between two rafters
constexpr float SMALL_Y=7.0f,SMALL_Z=R_Z+7.80f,LEG=-3.4f,STRUT_Y=13.45f,STRUT_Z=R_Z+5.75f;
const V smallAim=unit(V(0,-.55f,-.835f)),upAim=unit(V(0,.30f,.95f)),strutAim=unit(V(0,.90f,.43f));
void smallLamp(Scene& S,const Kit& K){                          // floodlight under the rafter, seen from the track; a small one behind it lights the rafter
    const V p(0,SMALL_Y,SMALL_Z),n=smallAim,u(1,0,0),v=unit(cross(n,u));S.obox(p-n*.060f,u*.34f,v*.145f,n*.052f,K.black);
    for(int i=-5;i<=5;i++)S.obox(p-n*.135f+u*(i*.06f),u*.004f,v*.13f,n*.026f,K.black);for(float s:{-1.f,1.f}){S.obox(p+u*(s*.355f)-n*.03f,u*.006f,v*.05f,n*.07f,K.steel);pipe(S,p+u*(s*.355f)-n*.05f,V(s*.08f,SMALL_Y+.02f,roofZ(SMALL_Y)-.36f),.012f,K.steel,8);}
    const V q(0,STRUT_Y,STRUT_Z);S.obox(q-strutAim*.05f,{.085f,0,0},unit(cross(strutAim,V(1,0,0)))*.06f,strutAim*.042f,K.black);pipe(S,q-strutAim*.07f,{0,STRUT_Y-.05f,roofZ(STRUT_Y)-.52f},.014f,K.steel,8);
}
// Turn 1 only: a second row on every rafter, tracked in onboard frames 1284-1329: 5.0 m behind the front row and 1.0 m lower, just over the brace. Fitting authored.
constexpr float ROW2_Y=12.0f,ROW2_Z=R_Z+6.77f;const V row2Aim=unit(V(0,-.86f,-.51f));
void rowLamp(Scene& S,const Kit& K){
    const V p(0,ROW2_Y,ROW2_Z),n=row2Aim,u(1,0,0),v=unit(cross(n,u));S.obox(p-n*.055f,u*.29f,v*.125f,n*.048f,K.black);
    for(int i=-5;i<=5;i++)S.obox(p-n*.125f+u*(i*.05f),u*.004f,v*.11f,n*.024f,K.black);
    for(float s:{-1.f,1.f}){S.obox(p+u*(s*.305f)-n*.03f,u*.006f,v*.05f,n*.07f,K.steel);pipe(S,p+u*(s*.305f)-n*.05f,V(s*.07f,ROW2_Y+.10f,roofZ(ROW2_Y)-.36f),.012f,K.steel,8);}
}
void roofFrame(Scene& S,const Kit& K,float x){
    const V a(x,ROOF_Y0,roofZ(ROOF_Y0)-.18f),b(x,ROOF_Y1,roofZ(ROOF_Y1)-.18f);standchair::bar(S,a,b,{1,0,0},.05f,.15f,K.rib);for(float s:{-1.f,1.f})standchair::bar(S,a+V(0,0,s*.16f),b+V(0,0,s*.16f),{1,0,0},.12f,.014f,K.rib);
    S.box({x,ROOF_Y0-.03f,roofZ(ROOF_Y0)-.20f},{.17f,.03f,.24f},K.rib,.008f);S.box({x,ROOF_Y1+.03f,roofZ(ROOF_Y1)-.18f},{.15f,.03f,.20f},K.rib,.008f);
    // Two legs meeting under the rafter, and a brace running forward to it.
    const V top(x,15.05f,roofZ(15.05f)-.40f),f(x,14.50f,R_Z+3.55f),r(x,17.75f,R_Z+3.00f);S.sphere(top,{.23f,.23f,.23f},K.rib,20,12);S.box({x,15.05f,roofZ(15.05f)-.345f},{.17f,.24f,.02f},K.rib,.004f);
    pipe(S,top,f,.135f,K.rib,20);pipe(S,top,r,.155f,K.rib,20);S.cyl(f,{x,f.y,LEG},.135f,K.rib,20);S.cyl(r,{x,r.y,LEG},.155f,K.rib,20);S.sphere(f,{.14f,.14f,.14f},K.rib,16,8);S.sphere(r,{.16f,.16f,.16f},K.rib,16,8);
    pipe(S,{x,14.62f,R_Z+4.55f},{x,10.4f,roofZ(10.4f)-.36f},.085f,K.rib,16);pipe(S,{x,f.y,R_Z+3.1f},{x,r.y,R_Z+3.1f},.07f,K.rib,12);pipe(S,{x,f.y,R_Z+3.0f},{x,r.y,.2f},.045f,K.rib,10);
}
void vault(Scene& S,const Kit& K){                              // roof of one bay: fabric over a shallow arch, on five arched tubes
    constexpr int NX=28,NY=16;const float W=RB;auto at=[&](int i,int j){const float t=float(i)/NX,v=float(j)/NY,y=ROOF_Y0+(ROOF_Y1-ROOF_Y0)*v;return V(W*t,y,roofZ(y)+.03f+(.40f-.12f*v)*standroof::arc(t));};
    const V d(0,0,.004f);for(int j=0;j<NY;j++)for(int i=0;i<NX;i++){const V a=at(i,j),b=at(i+1,j),c=at(i+1,j+1),e=at(i,j+1);S.quad(a+d,b+d,c+d,e+d,K.skin[1]);S.quad(e-d,c-d,b-d,a-d,K.skin[1]);}
    for(int k=0;k<=4;k++){const int j=k*NY/4;for(int i=0;i<NX;i+=2)pipe(S,at(i,j)-V(0,0,.05f),at(i+2,j)-V(0,0,.05f),k%4?.034f:.045f,K.rib,8);}
    for(int i=0;i<NX;i++)for(int e=0;e<2;e++){const V a=at(i,e*NY),b=at(i+1,e*NY),o(0,e?.012f:-.012f,0),h(0,0,.13f);S.quad(a+o-h,b+o-h,b+o+d,a+o+d,K.hem);S.quad(a+o+d,b+o+d,b+o-h,a+o-h,K.hem);}      // hem along the edge
    for(float t:{.25f,.5f,.75f})for(int j=0;j<NY;j+=2){const int i=int(t*NX+.5f);pipe(S,at(i,j)-V(0,0,.045f),at(i,j+2)-V(0,0,.045f),.017f,K.cable,6);}
}
void roofedModel(Scene& S,bool uni,bool aisle){
    Kit K(S);const float W=RB,D0=R_Y,y1=R_BACK,low=uni?LEG:0.f;const int kind=uni*2+aisle;
    for(int r=0;r<R_ROWS;r++){const float y=D0+r*ROW,z=R_Z+r*R_RISE;const int m=K.concrete[int(jitter(r,kind)*3)%3];slab(S,0,W,y+.014f,y+ROW+.1f,z-.10f,z,m);S.quad({0,y,z-.014f},{W,y,z-.014f},{W,y+.014f,z},{0,y+.014f,z},m);slab(S,0,W,y,y+.10f,z-(r?R_RISE+.06f:.3f),z-.014f,m);
        if(aisle){const float a=.06f,b=R_AISLE-.02f,zn=z+R_RISE;if(r+1<R_ROWS){slab(S,a,b,y+ROW-.40f,y+ROW+.02f,z,z+R_RISE*.5f,K.step);slab(S,a+.03f,b-.03f,y+ROW-.398f,y+ROW-.35f,(z+zn)*.5f,(z+zn)*.5f+.003f,K.nose);}slab(S,a+.03f,b-.03f,y+.016f,y+.064f,z,z+.003f,K.nose);}}
    // front deck with its pale edge, rails and what closes the space below: red panels at Turn 1, open slats at University 2 and 3
    slab(S,0,W,.45f,D0+.02f,R_Z-.18f,R_Z,K.concrete[1]);slab(S,0,W,.38f,.46f,R_Z-.32f,R_Z+.05f,K.rib);rail(S,{.03f,.52f,R_Z},{W-.03f,.52f,R_Z},1.05f,K.rib);
    if(!uni){const int np=3;for(int i=0;i<np;i++)S.box({W*(i+.5f)/np,.52f,(R_Z-.34f)*.5f+.02f},{W*.5f/np-.012f,.035f,(R_Z-.36f)*.5f},K.red,.008f);}
    // rear walkway and rail
    slab(S,0,W,y1+.02f,y1+.95f,R_Z+(R_ROWS-1)*R_RISE-.2f,R_Z+(R_ROWS-1)*R_RISE,K.concrete[1]);rail(S,{.03f,y1+.9f,R_Z+(R_ROWS-1)*R_RISE},{W-.03f,y1+.9f,R_Z+(R_ROWS-1)*R_RISE},1.1f,K.rib,.115f);
    const float full=R_ROWS*R_RISE;auto under=[&](float y){return R_Z-.55f+std::max(0.f,y-1.6f)/(y1-1.2f)*full;};
    for(int i=0;i<2;i++){const float x=W*(i+.25f)*.5f;standchair::bar(S,{x,.7f,R_Z-.42f},{x,y1+.8f,under(y1+.8f)},{1,0,0},.09f,.16f,K.rail);for(float y:{1.0f,5.4f,9.8f,14.2f})S.cyl({x,y,low},{x,y,under(y)},.085f,K.rail,14);
        for(int j=0;j<3;j++){const float y=1.0f+4.4f*j;pipe(S,{x,y,std::max(low,-1.f)+.3f},{x,y+4.4f,under(y+4.4f)-.2f},.034f,K.rail,10);}}
    for(float y:{1.0f,5.4f,9.8f}){pipe(S,{W*.125f,y,.25f},{W*.625f,y,under(y)-.15f},.030f,K.rail,8);pipe(S,{0,y,under(y)-.35f},{W,y,under(y)-.35f},.040f,K.rail,8);}
    vault(S,K);roofFrame(S,K,0);smallLamp(S,K);if(!uni)rowLamp(S,K);
}
void slatModel(Scene& S){Kit K(S);for(int i=0;i<14;i++){const float z=R_Z-.50f-i*.25f;S.obox({RB*.5f,.47f,z},{RB*.5f-.01f,0,0},{0,.012f,0},{0,.02f,.055f},K.wall);}for(int i=0;i<4;i++)S.obox({RB*(i+.5f)/4,.53f,(R_Z-.33f+LEG)*.5f},{.035f,0,0},{0,.035f,0},{0,0,(R_Z-.33f-LEG)*.5f},K.rail);}
void capModel(Scene& S,bool last,bool stair,bool row2=false){                   // rails, side wall and closing rafter at one end of a stand
    Kit K(S);const float x=0,o=last?1.f:-1.f;auto side=[&](float a,float b,float y0,float y1,float z0,float z1,int m){slab(S,std::min(x+o*a,x+o*b),std::max(x+o*a,x+o*b),y0,y1,z0,z1,m);};
    for(int r=0;r<R_ROWS;r++){const float y=R_Y+r*ROW,z=R_Z+r*R_RISE;side(0,.06f,y,y+ROW,z-.62f,z+.02f,K.wall);}
    rail(S,{x+o*.05f,R_Y,R_Z},{x+o*.05f,R_BACK+.9f,R_Z+(R_BACK+.9f-R_Y)/ROW*R_RISE},1.1f,K.rib,.115f);if(!stair)rail(S,{x+o*.05f,.52f,R_Z},{x+o*.05f,R_Y,R_Z},1.1f,K.rib,.115f);
    side(0,.08f,.38f,R_Y,R_Z-.32f,R_Z+.05f,K.rib);if(last){roofFrame(S,K,0);smallLamp(S,K);if(row2)rowLamp(S,K);}
    if(stair){for(int i=0;i<14;i++){const float z=R_Z*(14-i)/14.f;side(.08f+i*.28f,.08f+(i+1)*.28f+.03f,.50f,1.95f,z-R_Z/14-.05f,z-R_Z/14,K.step);side(.08f+i*.28f,.11f+i*.28f,.50f,1.95f,z-R_Z/14,z-.05f,K.concrete[1]);}
        for(float y:{.52f,1.93f}){standchair::bar(S,{x+o*.08f,y,R_Z-.12f},{x+o*4.0f,y,-.06f},{0,1,0},.03f,.13f,K.rib);rail(S,{x+o*.12f,y,R_Z-.05f},{x+o*4.0f,y,.02f},1.0f,K.rib);}}
}
void panelModel(Scene& S){                                      // pale screen beside the south end of University 1; frames 912-932
    Kit K(S);const int n=4;const float L=6.85f,top=R_Z+.90f;for(int i=0;i<n;i++){S.box({.30f+L*(i+.5f)/n,0,top-1.6f},{L*.5f/n-.012f,.04f,1.6f},K.white,.01f);pipe(S,{.30f+L*i/n,.12f,LEG},{.30f+L*i/n,.12f,top+.02f},.045f,K.steel,12);}pipe(S,{.30f+L,.12f,LEG},{.30f+L,.12f,top+.02f},.045f,K.steel,12);
}
void cloth(Scene& S,float x0,float x1,float y,float z0,float z1,std::initializer_list<int> bands,bool upright=false){     // hanging cloth with soft folds; bands from the top, or from the left
    const int n=int(bands.size()),N=upright?n*8:28,M=8;int b=0;for(int m:bands){for(int i=upright?b*8:0;i<(upright?b*8+8:N);i++)for(int j=0;j<M;j++){auto at=[&](int p,int q){const float t=float(p)/N,h=upright?float(q)/M:(b+float(q)/M)/n;return V(x0+(x1-x0)*t,y-.03f-.035f*h*std::sin(t*17.f+x0)-.012f*std::sin(t*41.f),z1-(z1-z0)*h-.02f*std::sin(t*3.1416f)*(1-h));};
        S.quad(at(i,j+1),at(i+1,j+1),at(i+1,j),at(i,j),m);S.quad(at(i,j),at(i+1,j),at(i+1,j+1),at(i,j+1),m);}b++;}
}
void extraModel(Scene& S,int which){                            // what shows under and on the front of University 1 and 2. Shapes are blurred in the clip: positions measured, objects authored
    Kit K(S);
    if(which==1){for(auto& q:{std::pair{4.0f,8.8f},{10.5f,17.7f},{53.2f,58.4f},{60.8f,63.4f}}){const int n=int(std::lround((q.second-q.first)/1.3f));const float w=(q.second-q.first)/n;for(int i=0;i<n;i++)S.box({q.first+w*(i+.5f),1.05f,R_Z-1.55f},{w*.5f-.01f,.03f,1.15f},K.panel,.006f);}
        for(float x:{22.35f,35.8f,38.0f}){const float w=1.0f,z=R_Z-.95f,y=-1.6f;for(float a:{-w,w})for(float b:{-w,w})S.cyl({x+a,y+b,LEG},{x+a,y+b,z},.025f,K.steel,10);
            for(int s=0;s<4;s++){const float g=s*PI*.5f,c=std::cos(g),e=std::sin(g);auto R=[&](float a,float b,float h){return V(x+a*c-b*e,y+a*e+b*c,h);};const V p=R(-w,-w,z),q=R(w,-w,z),t(x,y,z+.62f);S.tri(p,q,t,K.white);S.tri(q,p,t,K.white);const V h(0,0,.26f);S.quad(p-h,q-h,q,p,K.white);S.quad(p,q,q-h,p-h,K.white);
                if(s!=0){const V l(0,0,2.0f);S.quad(p-l,q-l,q-h,p-h,K.white);S.quad(p-h,q-h,q-l,p-l,K.white);}}}
    }else{for(float x:{3.54f,6.75f})S.box({x,.42f,R_Z-1.15f},{.55f,.012f,.55f},K.panel,.004f);for(float x:{17.95f,22.4f,26.3f})S.box({x,.33f,R_Z-.38f},{.36f,.03f,.24f},K.white,.01f);
        const int red=S.mat(rgb(0xb5202c),.8f,0,FABRIC),white=S.mat(rgb(0xd8d6d2),.8f,0,FABRIC),blue=S.mat(rgb(0x1f3a86),.8f,0,FABRIC),violet=S.mat(rgb(0x6a5f8c),.8f,0,FABRIC),wine=S.mat(rgb(0x6e2438),.8f,0,FABRIC);
        cloth(S,57.3f,58.7f,.38f,R_Z+.10f,R_Z+1.02f,{red,white,blue});cloth(S,58.85f,60.3f,.38f,R_Z+.08f,R_Z+1.02f,{red,white,blue});cloth(S,60.8f,62.5f,.38f,R_Z-.25f,R_Z+1.0f,{violet,wine},true);cloth(S,62.6f,64.8f,.38f,R_Z-.25f,R_Z+1.02f,{red,violet,violet,white});cloth(S,36.1f,38.0f,.38f,R_Z-1.6f,R_Z-.1f,{white,violet,red},true);}
}
enum{BAY0,BAY1,BAY2,CHAIR0,CHAIR1,T1_A,T1_B,UNI_A,UNI_B,CAP_A,CAP_B,CAP_C,PANEL,BAY3,SLATS,EXTRA1,EXTRA2,CAP_D,MODELS};      // _A bays have an aisle; CAP_C: north end without a stair
struct Place{float x,y,yaw;V at(float a,float b,float z)const{float c=std::cos(yaw),s=std::sin(yaw);return {x+a*c-b*s,y+a*s+b*c,z};}V dir(V d)const{float c=std::cos(yaw),s=std::sin(yaw);return {d.x*c-d.y*s,d.x*s+d.y*c,d.z};}};
struct Solid{int model;Place at;float z=0,k=0;};               // k: climb per metre along the model's x
std::vector<Solid> solids(){
    std::vector<Solid> r;for(int b=0;b<BAYS;b++)r.push_back({variant(b)==3?int(BAY3):BAY0+variant(b),{FIRST+b*BAY,0,0}});
    for(auto& q:roofed()){const Place o{q.o.x,q.o.y,q.yaw};const bool uni=q.id!=40;for(int i=0;i<q.bays;i++){const V p=o.at(i*RB,0,0);const Place at{p.x,p.y,q.yaw};r.push_back({(uni?UNI_A:T1_A)+i%2,at,q.z()+q.at(i),q.slope(i)});if(q.id>=42)r.push_back({SLATS,at,q.z()});}
        r.push_back({uni?CAP_C:CAP_A,o,q.z()+q.at(0)});const V e=o.at(q.bays*RB,0,0);const Place at{e.x,e.y,q.yaw};r.push_back({uni?CAP_B:CAP_D,at,q.z()+q.at(q.bays)});if(q.id==41||q.id==42)r.push_back({q.id==41?EXTRA1:EXTRA2,o,q.z()});if(q.id==41)r.push_back({PANEL,at,q.z()});}
    return r;
}
template<class F> void eachSeat(F f){                           // position, facing, block, row, column
    for(int b=0;b<BAYS;b++){int i=0;for(auto& s:sections(lo(b),hi(b))){++i;for(int r=0;r<ROWS;r++)for(int c=0;c<s.seats;c++){const float u=s.first+c*SEAT;if(blocked(s,r,u)||(r==0&&gangway(b,u)))continue;
        f(V(FIRST+b*BAY+u,rowY(r)+SIT,rowZ(r)+CROWD_PAN),-PI*.5f,b*3+i,r+1,c+1);}}}
    for(auto& q:roofed()){const Place o{q.o.x,q.o.y,q.yaw};for(int b=0;b<q.bays;b++)for(int r=0;r<R_ROWS;r++)for(int c=0;c<rowSeats(b);c++)
        f(o.at(b*RB+rowStart(b)+c*SEAT,R_Y+r*ROW+SIT,q.deck+q.rise(b*RB+rowStart(b)+c*SEAT)+r*R_RISE+CROWD_PAN),q.yaw-PI*.5f,q.id*100+b+1,r+1,c+1);}
}
std::vector<Lamp> lamps(){
    std::vector<Lamp> r;const V white=V(.97f,1.f,1.04f),amber(1.f,.36f,.055f),purple(.32f,.08f,1.f);
    auto add=[&](V p,V n,V u,float hu,float hv,V e){u=unit(u-n*dot(u,n));r.push_back({p,u*hu,cross(n,u)*hv,e});};
    for(int i=0;i<2*BAYS-1;i++){const float z=lampZ(i%2==0);for(int j=0;j<HEADS;j++)add(V(FIRST+i*HALF+ROW_DX+(j-4)*PITCH,LAMP_Y,z),lampAim(j,z),{1,0,0},HEAD,HEAD,V(.97f,1.f,1.04f)*LAMP_L);}
    for(int b=0;b<BAYS;b++){const float x=FIRST+b*BAY;
        for(auto& q:uplights(b))add(q.p+V(x,0,0),q.n,std::fabs(q.n.x)>.9f?V(0,1,0):V(1,0,0),q.hu,q.hv,(q.warm?V(1.f,.48f,.17f):amber)*q.power);
        const float cy=(POST_Y0+POST_Y1)*.5f;for(int s=0;s<4;s++){const float g=s*PI*.5f;const V o(std::cos(g),std::sin(g),0);add(V(x,cy,30.6f)+o*(POST-.75f),unit(V(0,0,1)-o*.50f),cross(V(0,0,1),o),.55f,.09f,purple*105.f);}}
    for(auto& q:roofed()){const Place o{q.o.x,q.o.y,q.yaw};const V u=o.dir({1,0,0});for(int k=0;k<=q.bays;k++){const float x=k*RB,z=q.z()+q.at(k);     // pale pink floodlight, its glow on the rafter, and a floodlight on every second pair of legs
        add(o.at(x,SMALL_Y,SMALL_Z+z),o.dir(smallAim),u,.30f,.11f,V(1.f,.82f,.92f)*20.f);add(o.at(x,SMALL_Y+.16f,SMALL_Z+z+.10f),o.dir(upAim),u,.26f,.05f,V(1.f,.72f,.62f)*230.f);
        if(q.id==40)add(o.at(x,ROW2_Y,ROW2_Z+z),o.dir(row2Aim),u,.25f,.09f,V(1.f,.96f,1.03f)*70.f);
        if(litFrame(q.id,k))add(o.at(x,STRUT_Y,STRUT_Z+z),o.dir(strutAim),u,.080f,.056f,V(.95f,1.08f,.93f)*140.f);}}                // even spread below 700, so both legs and the brace light up
    return r;
}
void append(Scene& S,const Scene& M,const Place& o,float dz,float k,int base){
    for(auto t:M.tris){for(Vert* v:{&t.a,&t.b,&t.c}){const float z=v->p.z+dz+k*v->p.x;v->p=o.at(v->p.x,v->p.y,z);v->n=o.dir(unit(V(v->n.x-k*v->n.z,v->n.y,v->n.z)));}t.mat+=base;S.tris.push_back(t);}}
std::once_flag once[MODELS];std::unique_ptr<Scene> cache[MODELS];
}
int standModels(){return MODELS;}
const Scene& standModel(int m){
    std::call_once(once[m],[&]{auto s=std::make_unique<Scene>();
        switch(m){case BAY0:case BAY1:case BAY2:bayModel(*s,m-BAY0);break;case BAY3:bayModel(*s,3);break;
        case CHAIR0:standchair::build(*s,rgb(0x6f859d),.46f);break;case CHAIR1:standchair::build(*s,rgb(0x76899e),.56f);break;
        case T1_A:case T1_B:roofedModel(*s,false,m==T1_A);break;case UNI_A:case UNI_B:roofedModel(*s,true,m==UNI_A);break;case SLATS:slatModel(*s);break;
        case CAP_A:capModel(*s,false,true);break;case CAP_B:capModel(*s,true,true);break;case CAP_C:capModel(*s,false,false);break;case CAP_D:capModel(*s,true,true,true);break;case EXTRA1:case EXTRA2:extraModel(*s,m-EXTRA1+1);break;default:panelModel(*s);}
        cache[m]=std::move(s);});
    return *cache[m];
}
std::vector<StandPart> standParts(){
    std::vector<StandPart> r;r.reserve(21000);for(auto& s:solids()){Xform x=Xform::rigid(s.at.x,s.at.y,s.z,s.at.yaw);x.m[8]+=s.k;r.push_back({s.model,x});}
    eachSeat([&](V p,float yaw,int b,int row,int col){r.push_back({jitter(b*64+row,col)<.62f?CHAIR0:CHAIR1,Xform::rigid(p.x,p.y,p.z,yaw)});});
    return r;
}
// Seats first, then standing places on the terrace in front of the boxes: blocks 31-38, one per bay.
void standSeats(std::vector<CrowdSeat>& out){
    eachSeat([&](V p,float yaw,int b,int row,int col){out.push_back({p,yaw,b,row,col,0});});
    for(int b=0;b<BAYS;b++)for(int r=0;r<2;r++){int k=0;float u=lo(b)+.5f+r*.37f;while(u<hi(b)-.4f){const float j=jitter(b*97+r*31+k,511);
        if(!(std::fabs(std::fabs(u)-POST)<.85f)&&!(r&&std::fabs(u)<GAP0+.6f)){++k;out.push_back({V(FIRST+b*BAY+u,TERR_Y+(r?1.45f:.58f)+.22f*jitter(k,b*7+r),TERR_Z),-PI*.5f+(j-.5f)*.7f,31+b,r+1,k,1});}else ++k;u+=.66f+1.1f*j*j;}}
    // and along the rail of the ramped gangway: row 3 of blocks 31 and 32
    for(int b=0;b<2;b++){int k=0;for(float u=lo(b)+.45f;u<hi(b)-.3f&&gangway(b,u+.4f);){const float j=jitter(b*53+k,907);++k;out.push_back({V(FIRST+b*BAY+u,ROW_Y+.12f+.16f*jitter(k,b+77),frontZ(FIRST+b*BAY+u)),-PI*.5f+(j-.5f)*.6f,31+b,3,k,1});u+=.62f+(b?1.5f:.55f)*j*j;}}
}
std::vector<StandOutline> standOutlines(){
    std::vector<StandOutline> r;r.push_back({"Main grandstand",{{FIRST+BOWL0-3.7f,20.8f,0},{FIRST+7*BAY+END1+5.3f,20.8f,0},{FIRST+7*BAY+END1+5.3f,57.2f,0},{FIRST+BOWL0-3.7f,57.2f,0}},39.9f});
    for(auto& q:roofed()){const Place o{q.o.x,q.o.y,q.yaw};const float a=-4.2f,b=q.bays*RB+4.2f;r.push_back({q.name,{o.at(a,-.1f,0),o.at(b,-.1f,0),o.at(b,18.1f,0),o.at(a,18.1f,0)},q.deck+q.at(q.bays)+9.3f});}
    return r;
}
void stands(Scene& S){
    if(!standPartsInstanced){int base[MODELS];std::fill(base,base+MODELS,-1);
        for(auto& s:solids()){const Scene& M=standModel(s.model);if(base[s.model]<0){base[s.model]=int(S.mats.size());S.mats.insert(S.mats.end(),M.mats.begin(),M.mats.end());}append(S,M,s.at,s.z,s.k,base[s.model]);}}
    for(auto& l:lamps())S.rectLight(l.p,l.u,l.v,l.e);
}
}
