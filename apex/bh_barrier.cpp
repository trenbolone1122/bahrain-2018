// Steel guardrail, debris fence, pit wall and gates. Turns 1 to 3 follow OpenStreetMap lines (bh_barrier_data.h).
// Measured from the 2018 clip: offsets and heights on the straight, both fence types there and their 8 m posts, the breaks in the left
// rail (first two to 3 m, last two to 10 m), the pit wall's far end (12 m) and the pit entry rail from x = -200.
// Authored: where the low fence changes to the tall one, fences and rail height around Turns 1 to 3, cables above the low mesh, the set
// back after the last three breaks, pit exit rail, recess depth, wire and bolt sizes.
#include "bh_barrier.h"
#include "bh_barrier_data.h"
#include "bh_camera_data.h"
#include <functional>
#include <map>
namespace bh{
namespace{
using std::min;using std::max;using P2=std::array<float,2>;
constexpr float FINISH=336.f;                                // map station of the timing line, so that Turn 1 falls at S_T1; stations below are minus this
constexpr float VERGE=4.8f;                                  // white line to left rail
constexpr float RAIL=.311f,RAIL_TOP=.98f,PIT_TOP=1.45f,PIT_FENCE=3.28f,PIT_THICK=.40f,PIT_BACK=.35f;   // pit wall from frames 383 and 446, .1 m; its fence stands PIT_BACK behind the face, top from the same frames and from its rail in frames 90 and 167
constexpr float TOP=3.55f,POST_TOP=5.f,PITCH=4.f,WIRE=.05f;  // mesh top, post top on the straight, rail post pitch, mesh size
constexpr float BEND=5.50f,TIP=5.95f,LEAN=.68f,TALL_FROM=63.2f; // tall fence by the grandstand: straight to BEND, tips over the rail; from its end post in frame 306, .2 m. The change is somewhere from s 55 to 105
constexpr float LOW_BEND=2.95f,LOW_TIP=3.38f,LOW_LEAN=.43f;    // fence on both sides of the break at the timing line: bent tips, from its end posts in frame 333, .1 m
constexpr float FACE_TOP=1.13f;                              // boards and belting outside Turn 2: 1.03 to 1.18 m in 19 readings, frames 885 to 959
constexpr float BAY=8.f,BAY0=7.2f,STAND_OFF=1.22f,CLOSE=.30f; // fence posts on the straight every BAY from BAY0; mesh behind the rail face there (frames 306 and 333, .15 m) and elsewhere
constexpr float PIT_JOINTS[]={1.f,97.f};                    // full-height joints in the wall face, frame 383, 15 m
const V UP(0,0,1);
V flat(V v){v.z=0;return v;}
V leftOf(V d){return V(-d.y,d.x,0);}
float hash(uint32_t a,uint32_t b=0){a=a*2654435761u^(b+0x9e3779b9u+(a<<6));a^=a>>15;a*=2246822519u;a^=a>>13;return float(a&0xffffff)/16777216.f;}
V at(float s,float off){Road r=road(s);return r.p+unit(flat(r.left))*off;}

enum Kind{ARMCO,PIT,GATE};
struct Run{std::string name;Kind kind;std::vector<V> p;bool fence=true,block=false;int down=1;float s0=0,s1=0;int brk=-1,beams=3;bool wide=false,up=false;};   // up: the orange block stands at the upstream end; down: +1 if cars travel along the line's direction
struct Node{V p,t,o;float s;};                               // o: outward, stretched so that offsets stay parallel through a bend

// Curve through the points, cut into equal units near the wanted length.
std::vector<Node> nodes(const std::vector<V>&k,float unitLen){
    std::vector<V> d;const int n=int(k.size());
    if(n==2)d=k;else for(int i=0;i+1<n;i++){V a=i?k[i-1]:k[0]*2-k[1],b=k[i],c=k[i+1],e=i+2<n?k[i+2]:k[n-1]*2-k[n-2];const int m=max(1,int(len(c-b)/1.f));
        for(int j=0;j<m;j++){float t=float(j)/m;d.push_back((b*2+(c-a)*t+(a*2-b*5+c*4-e)*(t*t)+(b*3-a-c*3+e)*(t*t*t))*.5f);}if(i+2==n)d.push_back(c);}
    std::vector<float> s{0};for(size_t i=1;i<d.size();i++)s.push_back(s.back()+len(d[i]-d[i-1]));
    const float L=s.back();const int u=max(1,int(std::lround(L/unitLen)));std::vector<Node> r(u+1);size_t j=1;
    for(int i=0;i<=u;i++){float x=L*i/u;while(j+1<d.size()&&s[j]<x)j++;r[i].p=mix(d[j-1],d[j],(x-s[j-1])/max(1e-6f,s[j]-s[j-1]));r[i].s=x;r[i].p.z=ground(r[i].p.x,r[i].p.y);}
    for(int i=0;i<=u;i++){V a=unit(flat(r[i].p-r[i?i-1:0].p)),b=unit(flat(r[min(i+1,u)].p-r[i].p));if(!i)a=b;if(i==u)b=a;r[i].t=unit(a+b);r[i].o=leftOf(r[i].t)/max(.5f,dot(r[i].t,b));}
    return r;}

struct Build{
    Scene&S;int galv,post,wire,mesh,strand,cable,bolt,conc,white,red,orange,dark,foot,belt,dull,hazard,tan,tanMesh,guard,guardTop;
    explicit Build(Scene&s):S(s){
        galv=S.mat(V(.40f,.408f,.405f),.60f,.35f,STEEL);mesh=S.mat(V(.46f,.45f,.36f),.45f,.80f,STEEL);strand=S.mat(V(.11f,.108f,.10f),.55f,.30f,STEEL);post=S.mat(V(.50f,.505f,.50f),.52f,.65f,STEEL);wire=S.mat(V(.52f,.53f,.53f),.42f,.80f,STEEL);cable=S.mat(V(.38f,.385f,.39f),.38f,.88f,STEEL);
        bolt=S.mat(V(.36f,.36f,.355f),.40f,.85f,STEEL);conc=S.mat(V(.36f,.345f,.315f),.86f,0,CONCRETE);white=S.mat(V(.70f,.70f,.68f),.55f,0,PAINT);red=S.mat(V(.50f,.022f,.030f),.50f,0,PAINT);
        orange=S.mat(V(.66f,.21f,.02f),.46f,0,PLAIN,.10f);dark=S.mat(V(.030f,.031f,.033f),.70f,0,PLAIN);foot=S.mat(V(.30f,.30f,.29f),.75f,0,CONCRETE);belt=S.mat(V(.175f,.225f,.228f),.62f,0,PLAIN);dull=S.mat(V(.34f,.335f,.30f),.60f,.35f,STEEL);hazard=S.mat(V(.58f,.43f,.035f),.50f,0,PAINT);tan=S.mat(V(.50f,.47f,.40f),.62f,0,PAINT);tanMesh=S.mat(V(.41f,.395f,.345f),.80f,0,PAINT);guard=S.mat(V(.18f,.25f,.215f),.72f,0,PLAIN);guardTop=S.mat(V(.20f,.23f,.26f),.70f,0,PLAIN);}
    V on(const Node&n,float d,float z)const{return n.p+n.o*d+UP*z;}
    void rod(V a,V b,float r,int m,int n=6){S.cyl(a,b,r,m,n,false);}
    void slab(V c,V x,V y,V z,int m){S.obox(c,x,y,z,m);}
    // Cross-section (depth behind the face, height) carried from one node to the next; corners under 50 degrees are shaded round.
    void sweep(const std::vector<P2>&q,const Node&a,const Node&b,int m,bool closed,float da=0,float db=0){
        const int n=int(q.size()),e=closed?n:n-1;auto seg=[&](int i){P2 u=q[(i+n)%n],v=q[(i+1+n)%n];float x=v[0]-u[0],z=v[1]-u[1],l=std::sqrt(x*x+z*z);return P2{-z/l,x/l};};
        auto nor=[&](int i,int side){P2 c=seg(i),o=seg(i+side);if((!closed&&(i+side<0||i+side>=e))||c[0]*o[0]+c[1]*o[1]<.64f)return c;float x=c[0]+o[0],z=c[1]+o[1],l=std::sqrt(x*x+z*z);return P2{x/l,z/l};};
        for(int i=0;i<e;i++){P2 u=q[i],v=q[(i+1)%n],nu=nor(i,-1),nv=nor(i,1);auto V3=[&](const Node&k,P2 w,P2 h,float d,float x){return Vert{on(k,w[0]+d,w[1]),unit(unit(k.o)*h[0]+UP*h[1]),{x,w[1]}};};
            Vert A=V3(a,u,nu,da,a.s),B=V3(b,u,nu,db,b.s),C=V3(b,v,nv,db,b.s),D=V3(a,v,nv,da,a.s);S.smooth(A,B,C,m);S.smooth(A,C,D,m);}}
    // Closed 3 mm W-beam, 311 mm high and 81 mm deep, crests towards the track.
    static const std::vector<P2>& beam(){static const std::vector<P2> q=[]{const float f[][2]={{.079f,0},{.074f,.010f},{.056f,.022f},{.012f,.050f},{.002f,.060f},{.002f,.092f},{.012f,.102f},{.066f,.138f},{.076f,.147f},{.076f,.164f},{.066f,.173f},{.012f,.209f},{.002f,.219f},{.002f,.251f},{.012f,.261f},{.056f,.289f},{.074f,.301f},{.079f,.311f}};
        std::vector<P2> r;for(auto&k:f)r.push_back({k[0],k[1]});for(int i=17;i>=0;i--){const int a=max(0,i-1),b=min(17,i+1);float x=f[b][0]-f[a][0],z=f[b][1]-f[a][1],l=std::sqrt(x*x+z*z);r.push_back({f[i][0]+.003f*z/l,f[i][1]-.003f*x/l});}return r;}();return q;}
    void stud(V p,V n,float r,float h){S.cyl(p,p+n*h,r,bolt,8,true);}

    void armco(const std::vector<Node>&n,int beams){
        const float top=.04f+beams*(RAIL+.0013f),ph=top*.5f+.005f;
        for(size_t i=0;i<n.size();i++){const Node&a=n[i];const V o=unit(a.o),t=a.t;
            for(int half=0;half<2;half++){if(half&&i+1==n.size())break;const Node*b=half?&n[i+1]:nullptr;V c=half?mix(a.p,b->p,.5f):a.p;V oo=half?unit(o+unit(b->o)):o,tt=half?unit(b->p-a.p):t;tt.z=0;
                auto Q=[&](float x,float d,float z){return c+tt*x+oo*d+UP*z;};                          // I-section post on a base plate, with spacer blocks
                slab(Q(0,.150f,ph),tt*.050f,oo*.004f,UP*ph,post);slab(Q(0,.246f,ph),tt*.050f,oo*.004f,UP*ph,post);slab(Q(0,.198f,ph),tt*.003f,oo*.044f,UP*ph,post);slab(Q(0,.198f,.008f),tt*.11f,oo*.12f,UP*.008f,post);
                for(float x:{-.08f,.08f})for(float d:{.11f,.29f})stud(Q(x,d,.016f),UP,.012f,.022f);
                for(int r=0;r<beams;r++){const float z=.04f+r*(RAIL+.0013f)+RAIL*.5f;slab(Q(0,.112f,z),tt*.045f,oo*.034f,UP*.10f,post);stud(Q(0,.077f,z),-oo,.017f,.012f);}}
            if(i+1==n.size())break;const Node&b=n[i+1];Node lap=b;const float L=len(b.p-a.p),ex=i+2<n.size()?.16f:0.f;lap.p=b.p+unit(b.p-a.p)*ex;lap.s=b.s+ex;(void)L;
            for(int r=0;r<beams;r++){const float z0=.04f+r*(RAIL+.0013f);std::vector<P2> q=beam();for(auto&k:q)k[1]+=z0;sweep(q,a,lap,galv,true,0,-.0042f);
                if(ex>0)for(float x:{-.10f,.10f})for(float z:{.076f,.155f,.235f})stud(b.p+b.t*x-unit(b.o)*(z>.1f&&z<.2f?-.071f:.003f)+UP*(z0+z),-unit(b.o),.013f,.010f);}}
        for(const Node*e:{&n.front(),&n.back()}){const V o=unit(e->o);const float g=e==&n.front()?-1.f:1.f;std::vector<V> c;for(int k=0;k<=8;k++){float a=PI*k/8;c.push_back(e->p+o*(.10f-.10f*std::cos(a))+e->t*(g*.10f*std::sin(a)));}
            for(int k=0;k<8;k++)S.quad(c[k]+UP*.04f,c[k+1]+UP*.04f,c[k+1]+UP*top,c[k]+UP*top,galv);}}

    // Debris fence: straight tube posts, tension cables, 50 mm welded mesh drawn wire by wire, and bare cables from the mesh to the post
    // tops. d: mesh behind the rail face. ends: mesh top at the first and last post.
    void fence(const std::vector<Node>&n,float d,float ptop,uint32_t seed,P2 ends={TOP,TOP}){
        const float P=d+.066f;auto top=[&](size_t i){return !i?ends[0]:i+1==n.size()?ends[1]:TOP;};std::vector<float> high;for(float z=TOP+.48f;z<ptop-.2f;z+=.48f)high.push_back(z);high.push_back(ptop-.05f);
        for(size_t i=0;i<n.size();i++){const Node&a=n[i];const V o=unit(a.o);auto Q=[&](float x,float z){return a.p+o*x+UP*z;};
            S.cyl(Q(P,0),Q(P,ptop),.050f,post,16);S.sphere(Q(P,ptop),V(.052f,.052f,.030f),post,12,6);
            slab(Q(P,.008f),a.t*.14f,o*.14f,UP*.008f,post);for(float x:{-.10f,.10f})for(float y:{-.10f,.10f})stud(Q(P+y,.016f)+a.t*x,UP,.013f,.024f);
            for(float z:{1.40f,1.90f,2.40f,2.90f,top(i)})if(z<=top(i))slab(Q(d+.008f,z),a.t*.028f,o*.012f,UP*.020f,bolt);for(float z:high)slab(Q(d+.008f,z),a.t*.028f,o*.012f,UP*.020f,bolt);
            if(!i||i+1==n.size()){                                                                       // end post: raking stay and cable tensioners
                const float g=i?-1.f:1.f;V f=Q(P+.02f,0)+a.t*(g*1.55f),h=Q(P+.02f,2.55f);S.cyl(f,h,.030f,post,12);slab(f+UP*.007f,a.t*.10f,o*.10f,UP*.007f,post);
                for(float z:{1.40f,1.90f,2.40f}){V c=Q(d+.016f,z)+a.t*(g*.30f);S.cyl(c-a.t*.11f,c+a.t*.11f,.013f,bolt,8);S.cyl(c-a.t*.05f,c+a.t*.05f,.017f,cable,8);}}
            if(i+1==n.size())break;const Node&b=n[i+1];const float L=len(b.p-a.p),ta=top(i),tb=top(i+1);
            const int nv=max(1,int(std::lround(L/WIRE)));for(int k=0;k<nv;k++){const float f=(k+.5f)/nv;rod(mix(on(a,d,.16f),on(b,d,.16f),f),mix(on(a,d,ta),on(b,d,tb),f),.002f,mesh,3);}
            for(float z=.16f;z<max(ta,tb);z+=WIRE){float f0=0,f1=1;if(z>ta)f0=(z-ta)/(tb-ta);if(z>tb)f1=(ta-z)/(ta-tb);if(f1-f0>.002f)rod(mix(on(a,d-.004f,z),on(b,d-.004f,z),f0),mix(on(a,d-.004f,z),on(b,d-.004f,z),f1),.002f,mesh,3);}
            auto line=[&](float x,float za,float zb,float r,float sag,int sides){V p=on(a,x,za);const int m=L>5?6:4;for(int k=1;k<=m;k++){float f=float(k)/m;V q=mix(on(a,x,za),on(b,x,zb),f)-UP*(sag*4*f*(1-f));rod(p,q,r,strand,sides);p=q;}};
            for(float z:{1.40f,1.90f,2.40f,2.90f})if(z<min(ta,tb))line(d+.012f,z,z,.005f,.004f,6);line(d+.012f,ta,tb,.006f,.005f,6);
            for(size_t k=0;k<high.size();k++)line(d+.012f,high[k],high[k],.008f,.010f+.010f*hash(seed*16+uint32_t(k),uint32_t(i)),8);}}

    void tallFence(const std::vector<Node>&n,float d,uint32_t seed,float BEND=bh::BEND,float TIP=bh::TIP,float LEAN=bh::LEAN,int post=-1){if(post<0)post=this->post;
        const float P=d+.066f,slant=std::sqrt(LEAN*LEAN+(TIP-BEND)*(TIP-BEND));auto bent=[&](float k){return P2{d-LEAN*k,BEND+(TIP-BEND)*k};};
        for(size_t i=0;i<n.size();i++){const Node&a=n[i];const V o=unit(a.o);auto Q=[&](float x,float z){return a.p+o*x+UP*z;};
            S.tube({Q(P,0),Q(P,2.4f),Q(P,BEND-.16f),Q(P-.018f,BEND-.04f),Q(P-.070f,BEND+.07f),Q(P-LEAN,TIP+.01f)},.050f,post,16);S.sphere(Q(P-LEAN,TIP+.01f),V(.050f,.050f,.050f),post,12,6);
            slab(Q(P,.008f),a.t*.14f,o*.14f,UP*.008f,post);for(float x:{-.10f,.10f})for(float y:{-.10f,.10f})stud(Q(P+y,.016f)+a.t*x,UP,.013f,.024f);
            {V lo=Q(d-.012f,.18f),hi=Q(d-.012f,BEND);slab(mix(lo,hi,.5f),a.t*.022f,o*.005f,UP*((BEND-.18f)*.5f),post);for(float z=1.18f;z<BEND+.05f;z+=.35f)slab(Q(d-.020f,z),a.t*.032f,o*.007f,UP*.022f,bolt);}   // flat bar that holds the mesh to the post, on the track side
            if(!i||i+1==n.size()){const float g=i?-1.f:1.f;V f=Q(P+.02f,0)+a.t*(g*1.55f),h=Q(P+.02f,2.55f);S.cyl(f,h,.030f,post,12);slab(f+UP*.007f,a.t*.10f,o*.10f,UP*.007f,post);
                for(float z=1.18f;z<BEND+.05f;z+=.35f){V c=Q(d+.016f,z)+a.t*(g*.30f);S.cyl(c-a.t*.11f,c+a.t*.11f,.013f,bolt,8);}}
            if(i+1==n.size())break;const Node&b=n[i+1];const float L=len(b.p-a.p);const int nv=max(1,int(std::lround(L/WIRE)));const float slack=(hash(seed*31+7,uint32_t(i))*.040f-.015f)*min(1.f,L/8.f);auto belly=[&](float f,float z){const float h=min(1.f,z/BEND);return d+slack*4*f*(1-f)*(.35f+1.6f*h*(1-h));};auto off=[&](int k,int c){return .008f*hash(seed*97+uint32_t(k),uint32_t(i)*4+uint32_t(c))-.004f;};
            for(int k=0;k<nv;k++){Node m;const float f=(k+.5f)/nv;m.p=mix(a.p,b.p,f);m.o=mix(a.o,b.o,f);V x=on(m,belly(f,.16f)+off(k,0),.16f),w=on(m,belly(f,BEND*.5f)+off(k,1),BEND*.5f),y=on(m,belly(f,BEND),BEND),z=on(m,d-LEAN,TIP);rod(x,w,.002f,mesh,4);rod(w,y,.002f,mesh,4);rod(y,z,.002f,mesh,4);}
            const int nh=L>5?4:1;int c=0;for(float z=.16f;z<BEND;z+=WIRE,c++){V p=on(a,d-.004f,z);for(int k=1;k<=nh;k++){const float f=float(k)/nh;V q=mix(a.p,b.p,f)+mix(a.o,b.o,f)*(belly(f,z)-.004f+(k<nh?off(c,2):0))+UP*(z+(k<nh?off(c,3):0));rod(p,q,.002f,mesh,4);p=q;}}
            for(float k=WIRE*.5f;k<slant;k+=WIRE){P2 q=bent(k/slant);rod(on(a,q[0]-.003f,q[1]+.003f),on(b,q[0]-.003f,q[1]+.003f),.002f,mesh,3);}
            uint32_t w=0;auto line=[&](float x,float z,float r){const float sag=(.035f+.025f*hash(seed*64+w++,uint32_t(i)))*min(1.f,L*L/64.f);V p=on(a,x,z);for(int k=1;k<=6;k++){float f=k/6.f;V q=mix(on(a,x,z),on(b,x,z),f)-UP*(sag*4*f*(1-f));rod(p,q,r,strand,6);p=q;}};
            for(float z=1.18f;z<BEND+.05f;z+=.35f)line(d-.014f,z,.007f);P2 h=bent(.5f);line(h[0]-.012f,h[1]+.008f,.006f);line(d-LEAN,TIP,.009f);}}

    // Dark fence at Turn 2: mesh to 3.1 m, posts bent towards the track above it up to 4.05 m, two cables on the bent part. Heights, bend and
    // post spacing are from the clip at 19.2 s, the cables are authored.
    // The clip (19.2 and 20.3 s) looks along this fence at 18 degrees and .4 to .65 of the light behind gets through. 3 mm wire at 25 by 50 mm
    // passes .58 at that angle; the spacing itself is authored, the clip does not resolve it.
    void darkFence(const std::vector<Node>&n,float d){
        const float P=d+.066f,H=3.10f,B=2.95f,T=4.05f,G=.40f;
        for(size_t i=0;i<n.size();i++){const Node&a=n[i];const V o=unit(a.o);auto Q=[&](float x,float z){return a.p+o*x+UP*z;};
            S.tube({Q(P,0),Q(P,1.5f),Q(P,B-.10f),Q(P-.015f,B+.03f),Q(P-.05f,B+.14f),Q(P-G,T)},.045f,dark,16);S.sphere(Q(P-G,T),V(.045f,.045f,.045f),dark,12,6);slab(Q(P,.008f),a.t*.13f,o*.13f,UP*.008f,dark);
            for(float x:{-.09f,.09f})for(float y:{-.09f,.09f})stud(Q(P+y,.016f)+a.t*x,UP,.013f,.024f);for(float z:{1.2f,1.8f,2.4f,H-.02f})slab(Q(d+.008f,z),a.t*.028f,o*.012f,UP*.020f,dark);
            if(i+1==n.size())break;const Node&b=n[i+1];const float L=len(b.p-a.p);const int nv=max(1,int(std::lround(L/.025f)));
            for(int k=0;k<nv;k++){const float f=(k+.5f)/nv;rod(mix(on(a,d,.10f),on(b,d,.10f),f),mix(on(a,d,H),on(b,d,H),f),.0015f,dark,3);}for(float z=.10f;z<H;z+=WIRE)rod(on(a,d-.004f,z),on(b,d-.004f,z),.0015f,dark,3);
            for(float z:{1.2f,1.8f,2.4f,H})rod(on(a,d+.012f,z),on(b,d+.012f,z),.005f,dark,6);for(float k:{.55f,.98f})rod(on(a,P-.05f-(G-.05f)*k,B+.14f+(T-B-.14f)*k),on(b,P-.05f-(G-.05f)*k,B+.14f+(T-B-.14f)*k),.005f,dark,6);}}

    // Smooth grey belting bolted over the rail, as on the outside of Turn 2 at 17.5 to 17.9 s. Height and colour are from the clip, bolts authored.
    void facing(const std::vector<Node>&n){const float f=-.030f,k=-.008f,z0=.04f;
        for(size_t i=0;i+1<n.size();i++){const Node&a=n[i],&b=n[i+1];S.quad(on(a,f,z0),on(b,f,z0),on(b,f,FACE_TOP),on(a,f,FACE_TOP),belt);S.quad(on(a,f,FACE_TOP),on(b,f,FACE_TOP),on(b,k,FACE_TOP),on(a,k,FACE_TOP),belt);S.quad(on(b,k,z0),on(a,k,z0),on(a,k,FACE_TOP),on(b,k,FACE_TOP),belt);
            for(float q:{.25f,.75f})for(float z:{.20f,.55f,.90f})stud(mix(on(a,f,z),on(b,f,z),q),-unit(a.o),.014f,.008f);}
        const Node&a=n.front(),&b=n.back();S.quad(on(a,k,z0),on(a,f,z0),on(a,f,FACE_TOP),on(a,k,FACE_TOP),belt);S.quad(on(b,f,z0),on(b,k,z0),on(b,k,FACE_TOP),on(b,f,FACE_TOP),belt);}
    // A-shaped brace in the plane of a fence, feet 2.16 m either side.
    void brace(const Node&n,float d,int m){for(float g:{-1.f,1.f}){const V f=on(n,d+.15f,.012f)+n.t*(g*2.16f);S.cyl(f,on(n,d+.15f,2.70f),.032f,m,14);slab(f,n.t*.10f,unit(n.o)*.10f,UP*.008f,m);}}

    // Precast pit wall, white, 7 m units with a short upright recess at each joint: the row of dark bars in frame 383. full: a recess as high as the wall.
    void pitWall(const std::vector<Node>&n){
        const float T=PIT_THICK,H=PIT_TOP,g=.006f,z0=.06f,dp=.05f;
        for(size_t i=0;i+1<n.size();i++){const Node&a=n[i],&b=n[i+1];auto Q=[&](float f,float d,float z){return mix(on(a,d,z),on(b,d,z),f);};const float L=len(b.p-a.p),e=g/L,r0=.12f/L,r1=.40f/L;
            bool full=false;for(float x:PIT_JOINTS)full|=(x-a.p.x)*(x-b.p.x)<=0;const float z1=full?H-.02f:.66f;
            auto F=[&](float f0,float f1,float lo,float hi,float d,int m){S.quad(Q(f0,d,lo),Q(f1,d,lo),Q(f1,d,hi),Q(f0,d,hi),m);};
            F(e,r0,.03f,H-.02f,0,white);F(r1,1-e,.03f,H-.02f,0,white);F(r0,r1,.03f,z0,0,white);if(!full)F(r0,r1,z1,H-.02f,0,white);F(r0,r1,z0,z1,dp,conc);
            S.quad(Q(r0,0,z0),Q(r1,0,z0),Q(r1,dp,z0),Q(r0,dp,z0),conc);S.quad(Q(r0,dp,z1),Q(r1,dp,z1),Q(r1,0,z1),Q(r0,0,z1),conc);S.quad(Q(r0,0,z0),Q(r0,dp,z0),Q(r0,dp,z1),Q(r0,0,z1),conc);S.quad(Q(r1,dp,z0),Q(r1,0,z0),Q(r1,0,z1),Q(r1,dp,z1),conc);
            auto band=[&](float d0,float h0,float d1,float h1,int m){S.quad(Q(e,d0,h0),Q(1-e,d0,h0),Q(1-e,d1,h1),Q(e,d1,h1),m);};
            band(-.03f,0,0,.03f,white);band(0,H-.02f,.02f,H,white);band(.02f,H,T-.02f,H,conc);band(T-.02f,H,T,H-.02f,conc);band(T,H-.02f,T,0,conc);
            for(float f:{e,1-e})S.quad(Q(f,0,0),Q(f,T,0),Q(f,T,H-.02f),Q(f,0,H-.02f),conc);}
    }
    // Fence along the back edge of the wall, for one length between two openings: a slim post at each node and between them a panel of 50 mm mesh in a
    // pale tube frame with rounded top corners. Panel pitch, gaps and top rail are read from frames 90, 167 and 219; post and bracket sizes are authored.
    // With under > 0 it is the part left over a hatch: shallow panels from that height up, hung between the posts at the hatch ends.
    void pitFence(const std::vector<Node>&n,float under=0){
        const bool hatch=under>0;const float H=PIT_TOP,D=PIT_BACK,lo=hatch?under+.032f:H+.07f,hi=PIT_FENCE-.032f,R=min(.24f,(hi-lo)*.45f);
        if(hatch&&hi-lo<.30f){for(size_t i=0;i+1<n.size();i++)rod(n[i].p+unit(n[i].o)*D+UP*hi,n[i+1].p+unit(n[i+1].o)*D+UP*hi,.032f,tan,12);return;}
        for(size_t i=0;i<n.size();i++){const Node&a=n[i];const V o=unit(a.o),c=a.p+o*D;
            if(hatch){if(i&&i+1<n.size()){S.cyl(c+UP*lo,c+UP*(hi-.10f),.026f,tan,16);for(float z:{lo,hi-.10f})S.sphere(c+UP*z,V(.026f,.026f,.014f),tan,16,6);}}
            else{S.cyl(c+UP*H,c+UP*(hi-.22f),.026f,tan,16);S.sphere(c+UP*(hi-.22f),V(.026f,.026f,.014f),tan,16,6);slab(c-o*.015f+UP*(H+.006f),a.t*.09f,o*.055f,UP*.006f,tan);for(float x:{-.06f,.06f})for(float y:{-.045f,.020f})stud(c+a.t*x+o*y+UP*(H+.012f),UP,.009f,.016f);}
            if(i+1==n.size())break;const Node&b=n[i+1];const V d=b.p+unit(b.o)*D;const float L=len(d-c),x0=.20f,x1=L-.20f;auto Q=[&](float x,float z){return mix(c,d,x/L)+UP*z;};
            std::vector<V> k;auto arc=[&](float x,float z,float q,float from){for(int j=0;j<=8;j++){const float t=(from+j/8.f)*PI*.5f;k.push_back(Q(x+q*std::cos(t),z+q*std::sin(t)));}};
            arc(x1-R,hi-R,R,0);arc(x0+R,hi-R,R,1);arc(x0+.06f,lo+.06f,.06f,2);arc(x1-.06f,lo+.06f,.06f,3);k.push_back(k.front());S.tube(k,.032f,tan,12);
            for(float z:{hatch?lo+.12f:lo+.30f,hatch?hi-R-.02f:hi-.45f}){rod(Q(0,z),Q(x0,z),.014f,tan,10);rod(Q(x1,z),Q(L,z),.014f,tan,10);}if(!hatch)rod(Q(x0,(lo+hi)*.5f),Q(x1,(lo+hi)*.5f),.018f,tan,12);
            const V off=o*-.030f;auto top=[&](float x){const float q=max(0.f,max(x0+R-x,x-x1+R));return hi-R+std::sqrt(max(0.f,R*R-q*q));};
            const int nv=max(1,int(std::lround((x1-x0)/WIRE)));for(int j=1;j<nv;j++){const float x=mix(V(x0),V(x1),float(j)/nv).x;rod(Q(x,lo)+off,Q(x,top(x))+off,.002f,tanMesh,4);}
            for(float z=lo+WIRE;z<hi-.01f;z+=WIRE){const float q=max(0.f,z-hi+R),in=R-std::sqrt(max(0.f,R*R-q*q));rod(Q(x0+in,z)+off*1.13f,Q(x1-in,z)+off*1.13f,.002f,tanMesh,4);}}}

    // Rounded box in any direction.
    void block(V c,V x,V y,V h,float r,int m){Scene t;const bool flip=x.x*y.y-x.y*y.x<0;t.box(V(),h,0,r);for(Tri q:t.tris){for(Vert*v:{&q.a,&q.b,&q.c}){V p=v->p,k=v->n;v->p=c+x*p.x+y*p.y+UP*p.z;v->n=unit(x*k.x+y*k.y+UP*k.z);}if(flip)std::swap(q.b,q.c);q.mat=m;S.tris.push_back(q);}}
    // Water-filled orange block in front of a rail end.
    void endBlock(const Node&e,float dir,bool wide=false,float tall=1.01f,bool thin=false){const float w=thin?.13f:wide?.80f:.40f;   // thin: .24 m across and .8 to .9 m high in frames 306 and 333, about 1.2 m long at 0.8 s
        const V o=unit(e.o),x=e.t*dir;V c=e.p+x*.75f+o*(w-(thin?.03f:.18f));block(c+UP*(tall*.5f+.005f),x,o,V(.60f,w,tall*.5f-.005f),thin?.035f:.07f,orange);for(float z:{tall*.30f,tall*.71f})for(float s:{-1.f,1.f})block(c+o*(s*(w-.002f))+UP*z,x,o,V(.48f,.022f,.05f),.018f,orange);S.cyl(c+UP*(tall-.01f),c+UP*(tall+.025f),.06f,dark,16);}
    // Striped block at the pit entry end of the pit wall: diagonal bands clipped to each face.
    // Column behind the grandstand fence at s 159 with a long bare arm out over the grass and a brace on the track side. Place, arm length and height are
    // fitted to clip frames 212, 242 and 306, good to about .6 m; the hazard sleeve is read from a yellow patch at its foot. What the arm carried is not known.
    void column(float s,float yPost,float yTip,float h){V p=at(s,yPost),q=at(s,yTip);p.z=ground(p.x,p.y);q.z=p.z;const V o=unit(flat(p-q)),t=leftOf(o),A=p+UP*h,T=q+UP*h;
        S.cyl(p+UP*.02f,A+UP*.16f,.10f,post,32);S.sphere(A+UP*.16f,V(.10f,.10f,.035f),post,24,8);block(p+UP*.011f,t,o,V(.21f,.21f,.011f),.003f,post);
        for(float x:{-.16f,.16f})for(float y:{-.16f,.16f})stud(p+t*x+o*y+UP*.022f,UP,.013f,.035f);
        for(float a:{0.f,1.5707963f,3.1415927f,4.712389f}){const V d=t*std::cos(a)+o*std::sin(a),n=leftOf(d);block(p+d*.135f+UP*.10f,d,n,V(.038f,.005f,.078f),.002f,post);}
        for(int i=0;i<4;i++)S.cyl(p+UP*(.20f+.17f*i),p+UP*(.37f+.17f*i),.104f,i%2?dark:hazard,32);
        S.cyl(A+o*.13f,T,.080f,post,32);S.sphere(T,V(.080f,.080f,.080f),post,24,12);S.cyl(A-o*.17f,A+o*.15f,.122f,galv,32);S.cyl(A-UP*.13f,A+UP*.13f,.120f,galv,32);
        const V b0=A-o*1.43f-UP*.06f,b1=p+o*-.08f+UP*(h-.87f);S.cyl(b0,b1,.045f,post,20);S.cyl(b1+o*.08f-UP*.06f,b1+o*.08f+UP*.06f,.112f,galv,32);S.cyl(b0-o*.07f+UP*.06f,b0+o*.07f+UP*.06f,.092f,galv,32);
        for(int i=1;i<=4;i++){const V c=A-o*(.27f*i);S.cyl(c-o*.02f,c+o*.02f,.086f,dark,32);}}
    void striped(V c,V x,V y,V h){block(c+UP*(h.z-.004f),x,y,V(h.x-.006f,h.y-.006f,h.z-.006f),.03f,white);
        auto face=[&](V o,V u,float hu,V n){const float w=.30f;for(int k=-12;k<12;k+=2){std::vector<P2> q={{-hu,0},{hu,0},{hu,2*h.z-.03f},{-hu,2*h.z-.03f}};for(int side=0;side<2;side++){const float lim=(k+side)*w;std::vector<P2> r;for(size_t i=0;i<q.size();i++){P2 a=q[i],b=q[(i+1)%q.size()];auto f=[&](P2 p){float v=p[0]+p[1]*.75f-lim;return side?-v:v;};float fa=f(a),fb=f(b);if(fa>=0)r.push_back(a);if(fa*fb<0){float t=fa/(fa-fb);r.push_back({a[0]+(b[0]-a[0])*t,a[1]+(b[1]-a[1])*t});}}q=r;}
                for(size_t i=1;i+1<q.size();i++){auto W=[&](P2 p){return Vert{o+u*(p[0]*.97f)+UP*(p[1]+.012f)+n*.004f,n,{p[0],p[1]}};};S.smooth(W(q[0]),W(q[i]),W(q[i+1]),red);}}};
        for(float s:{-1.f,1.f}){face(c+x*(s*h.x),y,h.y,x*s);face(c+y*(s*h.y),x,h.x,y*s);}}
    // Closed pair of steel gates between two rail ends.
    void gate(V a,V b){V x=flat(b-a);const float L=len(x);x=unit(x);const V o=leftOf(x);const float H=2.55f;const int leaves=L>4.5f?2:1;for(V p:{a,b}){S.cyl(p,p+UP*(H+.12f),.055f,post,16);slab(p+UP*.008f,x*.13f,o*.13f,UP*.008f,post);}
        const float w=(L-.18f)/leaves;for(int k=0;k<leaves;k++){V p=a+x*(.09f+w*k+.012f),q=a+x*(.09f+w*(k+1)-.012f);const V z0=UP*.12f,z1=UP*H,zm=UP*1.25f;for(auto&e:{std::pair<V,V>{p+z0,q+z0},{p+z1,q+z1},{p+zm,q+zm},{p+z0,p+z1},{q+z0,q+z1},{k?q+z0:p+z0,k?p+zm:q+zm}})S.cyl(e.first,e.second,.021f,post,12);
            const int nv=max(1,int((w-.03f)/WIRE));for(int i=1;i<nv;i++){V c=mix(p,q,float(i)/nv)+o*.024f;rod(c+z0,c+z1,.002f,wire,3);}for(float z=.16f;z<H;z+=WIRE)rod(p+o*.028f+UP*z,q+o*.028f+UP*z,.002f,wire,3);
            const V hg=k?q:p;for(float z:{.45f,2.2f})S.cyl(hg+UP*(z-.06f)+x*(k?.05f:-.05f),hg+UP*(z+.06f)+x*(k?.05f:-.05f),.018f,bolt,10);}
        if(leaves==2){V m=mix(a,b,.5f);slab(m+UP*1.18f-o*.03f,x*.09f,o*.012f,UP*.045f,bolt);S.cyl(m+x*.05f+UP*.02f-o*.03f,m+x*.05f+UP*.62f-o*.03f,.009f,bolt,8);}}
    // Edge of the raised platform the second camera stands on, across the bottom of frames 478 to 491. Its outline is measured in frame 491 (dark edge, pixels at
    // 1920 wide) and laid on the lines of sight of that row, so it follows the camera table. Fixed against the camera in 480 to 491 within about 4 px. The distance is from
    // the blur (24 px at f/4) and the .4 m top from the grey band above the edge. Deck, legs and everything below the picture are authored.
    void platform(){
        const float*q=detail::LENS[491];const V e(q[0],q[1],q[2]);const float cp=std::cos(q[4]),cr=std::cos(q[5]),sr=std::sin(q[5]);const V d(cp*std::cos(q[3]),cp*std::sin(q[3]),std::sin(q[4])),r(std::sin(q[3]),-std::cos(q[3]),0),u=cross(r,d);
        const V rr=r*cr+u*sr,uu=u*cr-r*sr;constexpr float FAR=16.f,DEPTH=.40f,HIGH=1.16f,R=.022f;
        constexpr float EDGE[][2]={{2700,932},{2300,940},{1800,949},{1500,955},{1250,960},{960,967},{700,975},{420,983},{-400,1007},{-800,1018}};   // from +Y to -Y: right in the picture is the driver's left
        std::vector<V> top;for(auto&k:EDGE){V w=d+rr*((k[0]-960)/q[6])-uu*((k[1]-540)/q[6]);top.push_back(e+w*(FAR/-w.x));}std::reverse(top.begin(),top.end());
        std::vector<P2> f;f.push_back({0,-HIGH});for(int k=0;k<=8;k++){float a=PI*.5f*k/8;f.push_back({-R+R*std::cos(a),-R+R*std::sin(a)});}for(int k=0;k<=8;k++){float a=PI*.5f*(1+k/8.f);f.push_back({-DEPTH+R+R*std::cos(a),-R+R*std::sin(a)});}f.push_back({-DEPTH,-HIGH});
        auto P=[&](size_t i,size_t k){return top[i]+V(f[k][0],0,f[k][1]);};const size_t n=f.size();
        for(size_t i=0;i+1<top.size();i++)for(size_t k=0;k<n;k++){const size_t j=(k+1)%n;const bool cap=k>=5&&k<=13;S.quad(P(i,k),P(i+1,k),P(i+1,j),P(i,j),cap?guardTop:guard);}
        for(size_t k=1;k+1<n;k++){S.tri(P(0,0),P(0,k),P(0,k+1),guard);S.tri(P(top.size()-1,0),P(top.size()-1,k+1),P(top.size()-1,k),guard);}
        const float y0=top.front().y+.06f,y1=top.back().y-.06f,x1=top.front().x-.05f,x0=x1-.30f,x2=x1+1.9f,deck=top.front().z-HIGH-.03f;
        for(int k=0;k<9;k++){const float x=x0+.13f+k*.255f;slab(V(x,(y0+y1)*.5f,deck),V(.122f,0,0),V(0,(y1-y0)*.5f+.05f,0),UP*.022f,guard);}
        for(float x:{x0+.05f,x2-.05f}){rod(V(x,y0,deck-.06f),V(x,y1,deck-.06f),.0242f,guard,16);for(float y:{y0+.1f,y1-.1f}){const float g=ground(x,y);rod(V(x,y,g+.02f),V(x,y,deck-.04f),.0242f,guard,16);slab(V(x,y,g+.010f),V(.09f,0,0),V(0,.09f,0),UP*.010f,guard);}
            for(float z:{.33f,.66f}){const float g=ground(x,y0);rod(V(x,y0,mix(V(g),V(deck),z).x),V(x,y1,mix(V(g),V(deck),z).x),.0242f,guard,16);}}
        for(float y:{y0+.1f,y1-.1f}){const float g=ground(x0,y);rod(V(x0+.05f,y+.05f,g+.25f),V(x2-.05f,y+.05f,deck-.12f),.0242f,guard,16);}}
};

// Openings in the pit wall fence. The first two are for the monitor arms in frame 20; the rest from frame 446, 20 m along the track, until that camera is final. Only
// the longest is open to the top; the fence carries on above the others. Between x 85 and 157 the rail runs on without one, frames 0 to 219.
std::vector<Opening> gaps{{64.f,68.f,2.45f},{79.f,83.f,3.12f},{181.f,187.f,2.80f},{204.f,222.9f,2.80f},{223.1f,279.f},{286.f,292.f,2.90f},{307.f,326.f,2.90f},{343.f,349.f,2.60f}};
V fromMap(osm::LL q){return geo(q.lat,q.lon);}
template<size_t N> std::vector<V> pts(const osm::LL(&q)[N]){std::vector<V> r;for(auto&k:q){V p=fromMap(k);if(r.empty()||len(flat(p-r.back()))>.4f)r.push_back(p);}return r;}
// The part of a line where axis (0 x, 1 y) lies between lo and hi. The lines used here cross each limit once.
std::vector<V> within(const std::vector<V>&p,int axis,float lo,float hi){std::vector<V> r;for(size_t i=0;i+1<p.size();i++){const float a=p[i][axis],d=p[i+1][axis]-a;float f0=0,f1=1;
        if(std::fabs(d)<1e-5f){if(a<lo||a>hi)continue;}else{float u=(lo-a)/d,v=(hi-a)/d;if(u>v)std::swap(u,v);f0=max(f0,u);f1=min(f1,v);if(f1-f0<1e-4f)continue;}
        const V s=mix(p[i],p[i+1],f0),e=mix(p[i],p[i+1],f1);if(r.empty())r.push_back(s);if(len(e-r.back())>.05f)r.push_back(e);}for(V&q:r)q.z=ground(q.x,q.y);return r;}
// Turns 1 and 2, corrected from the clip. The map has more here than the picture shows.
constexpr float T1_FENCE_X=750;                             // T1_OUTER_0 has a fence only beyond this point; the last part, behind the opening at Turn 2, shows none
constexpr float T2_YELLOW_Y=-124.6f,T2_FENCE_Y=-141.5f;     // outside Turn 2: grey belting north of the first, yellow boards south of it; the dark fence starts at the second
constexpr float SIDE_X=714.f,SIDE_PITCH=3.62f,SIDE_BRACE=753.8f; // Turn 1 fence behind the kerb: posts and brace from frames 720 to 838
constexpr Opening SHOT={-5.5f,6.5f};                         // y range without a fence on T1_OUTER_1. The camera of 6.1 to 9.8 s looks through here, 53 m in front of it
constexpr Opening SHOT_T2={-143.f,-121.f};                  // the same on T2_INNER: the camera of 24.0 to 32.0 s stands 2 m inside this fence and the clip has a clear view. The rail carries on below the picture
constexpr float T2_TAIL_Y=-390;                             // no fence on the last 11 m of T2_OUTER_0
std::vector<V> offsetLine(float s0,float s1,const std::function<float(float)>&f){std::vector<V> r;const int n=max(1,int(std::fabs(s1-s0)/8.f));for(int i=0;i<=n;i++){float s=mix(V(s0),V(s1),float(i)/n).x;r.push_back(at(s,f(s)));}return r;}

struct Layout{std::vector<Run> runs;std::map<std::string,std::vector<V>> lines;};
constexpr float ENTRY=-89.f;                                // pit wall start, from the clip
// Breaks in the left rail. end: last metre of the rail before it, an orange block follows. The next length starts `gap` further on, set back by
// `back`, and curves in over `hook`. bare: rail without a fence at the start of that length. tail: the same at the end of the length before the break.
// The first is read at 0.4 s by track_artist, checked here; its next length starts behind the end of the last one, along FIRST. The second is
// from the onboard at 22.3 s against the start line (3 m). The last two are from a camera solved at 9.8 s (10 m); beyond the last one nothing is visible.
struct Break{float end,gap,back,hook;bool gate;float bare,tail;};
constexpr float FIRST[][2]={{0,4.73f},{1,4.73f},{6.7f,3.13f},{12.2f,1.83f},{16.3f,1.08f},{20,.83f},{30,.70f},{50,.61f},{60,.48f},{70,.38f},{80,.29f},{90,.17f},{100,.08f},{115,.04f},{130,-.03f},{180,-.04f},{205,-.15f},{225,-.35f},{239.1f,-.50f}};   // to s 130 from six frames at 0.8 to 3.0 s, 0.1 m; the rest from frames 306 and 333, 0.2 m
constexpr Break BREAKS[]={{.5f,-.5f,4.73f,40.f,false,0,0},{239.1f,7.f,1.9f,80.f,false,0,0},{512.f,11.f,.3f,4.f,false,20.2f,8.8f},{585.f,7.f,.3f,4.f,false,0,0}};
constexpr int NB=4;
constexpr Opening LIGHTS={284.5f,287.5f};                    // mesh left out in front of the second set of start lights; the rail carries on
float pitOff(float){return PIT_WALL_Y;}
constexpr float PIT_END=395.f;                               // surface_artist's onboard reading, 3 m; lighting_artist reads 385 to 390 from the same shot
constexpr float EXIT_FROM=440.f,EXIT_FENCE[]={441.f,472.f},EXIT_BEND=6.25f,EXIT_TIP=6.83f,EXIT_LEAN=.64f;   // pit exit rail and the tall bent fence behind it, frame 491; heights .4 m
constexpr float PIT_TAIL=6.5f;                               // guardrail after the wall: 6 to 9 m long from its growth in the onboard frames
float leftOff(float s){const float e=road(s).wl+VERGE,far=17.6f,t=min(1.f,max(0.f,(s-592.f)/113.f));return e+(max(far,e)-e)*t;}
constexpr float FAR_BLOCK[2]={-264.9f,13.0f};               // x, y of the wide orange block upstream of the first rail, frame 333, 20 m along the track
constexpr float L0_START=-178.f;                             // the rail starts here, frame 333, 10 m
constexpr float REAR[][2]={{-178,.95f},{-172,.87f},{-139,.61f},{-111,.40f},{-83,.19f},{-43,.03f},{.5f,-.07f}};   // its long slow curve, frame 333, .2 m
template<size_t N> float along(const float(&k)[N][2],float s){for(size_t i=1;i<N;i++)if(s<=k[i][0])return k[i-1][1]+(k[i][1]-k[i-1][1])*max(0.f,(s-k[i-1][0])/(k[i][0]-k[i-1][0]));return k[N-1][1];}
float setBack(int b,float s){if(b<0)return along(REAR,s);if(!b)return along(FIRST,s);const Break&k=BREAKS[b];const float t=min(1.f,max(0.f,1-(s-k.end-k.gap)/k.hook));return k.back*t*t*(3-2*t);}
float railOff(int b,float s){return leftOff(s)+setBack(b,s);}
const Layout& layout(){static const Layout L=[]{Layout l;
    auto add=[&](Run r){for(V&p:r.p)p.z=ground(p.x,p.y);const V m=r.p[r.p.size()/2],t=unit(flat(r.p[min(r.p.size()-1,r.p.size()/2+1)]-r.p[r.p.size()/2-(r.p.size()>1)]));float best=1e9f;Road k=road(0);for(float s=-420;s<1500;s+=3){Road q=road(s);float d=len(flat(q.p-m));if(d<best){best=d;k=q;}}
        if(r.kind!=GATE&&dot(leftOf(t),flat(m-k.p))<0)std::reverse(r.p.begin(),r.p.end());V a=unit(flat(r.p.back()-r.p.front()));r.down=dot(a,k.forward)>=0?1:-1;l.lines[r.name]=r.p;l.runs.push_back(r);};
    // Left of the straight: five lengths of rail with a break between each pair.
    for(int i=0;i<=NB;i++){const float s0=i?BREAKS[i-1].end+BREAKS[i-1].gap:L0_START,s1=i<NB?BREAKS[i].end:1041.f-FINISH;Run r{"STRAIGHT_L"+std::to_string(i),ARMCO,offsetLine(s0,s1,[&](float s){return railOff(i-1,s);})};
        r.block=i<NB;r.s0=s0;r.s1=s1;r.brk=i-1;add(r);
        if(i<NB&&BREAKS[i].gate){const float y=leftOff(s1)+BREAKS[i].back+.4f;add({"GATE_L"+std::to_string(i),GATE,{at(s1+.6f,y),at(s1+BREAKS[i].gap-.3f,y)},false});}}
    {Run r{"PIT_WALL",PIT,offsetLine(ENTRY,PIT_END,[](float s){return pitOff(s);})};r.s0=ENTRY;r.s1=PIT_END;add(r);}
    add({"PIT_WALL_TAIL",ARMCO,offsetLine(PIT_END+.05f,PIT_END+PIT_TAIL,[](float s){return pitOff(s);}),false});
    auto blend=[](std::vector<P2> k){return [k](float s){for(size_t i=1;i<k.size();i++)if(s<=k[i][0])return -(k[i-1][1]+(k[i][1]-k[i-1][1])*max(0.f,(s-k[i-1][0])/(k[i][0]-k[i-1][0])));return -k.back()[1];};};
    // Pit entry, right-hand side: track_artist's reading at 0.4 s, carried on straight upstream of x = -200. The short rail after it is mine.
    {Run r{"PIT_ENTRY",ARMCO,{at(-400,-16.3f),at(-300,-16.3f)}};for(auto&q:PIT_ENTRY_RAIL)r.p.push_back(V(q[0],q[1],0));add(r);}
    {Run r{"PIT_ENTRY_E",ARMCO,{V(-34.5f,-26.1f,0),V(-22,-25.8f,0),V(-11,-25.5f,0)},false};add(r);}
    add({"PIT_EXIT",ARMCO,offsetLine(EXIT_FROM,884-FINISH,blend({{EXIT_FROM,16.4f},{475,16.5f},{518,16.4f},{884-FINISH,14.3f}}))});   // near end and the unbroken run to x 510 from frame 491, 15 m along the track; x 518 to 548 is out of view, eased to the old end
    // Mapped lines, cut at their sharp corners. A short piece between two corners is an opening, closed by a gate.
    auto map=[&](const char*name,std::vector<V> k){std::vector<std::vector<V>> part(1);for(size_t i=0;i<k.size();i++){part.back().push_back(k[i]);if(i&&i+1<k.size()&&dot(unit(flat(k[i]-k[i-1])),unit(flat(k[i+1]-k[i])))<.55f)part.push_back({k[i]});}
        int w=0,g=0;for(auto&p:part){if(p.size()<2)continue;float n=0;const std::string id=std::string(name)+"_"+std::to_string(w);for(size_t i=1;i<p.size();i++)n+=len(p[i]-p[i-1]);if(n<9&&part.size()>1){const std::string gate=std::string("GATE_")+name+"_"+std::to_string(g);if(gate=="GATE_T2_OUTER_1"||gate=="GATE_T2_OUTER_2"){g++;continue;}if(n>1.2f)add({std::string("GATE_")+name+"_"+std::to_string(g++),GATE,{p.front(),p.back()},false});}
            else{
                if(id=="T2_OUTER_2"){Run f{"T2_OUTER_N",ARMCO,within(p,1,T2_YELLOW_Y,1e6f),false,true};f.wide=f.up=true;add(f);p=within(p,1,-1e6f,T2_YELLOW_Y);}Run r{part.size()>1?std::string(name)+"_"+std::to_string(w++):std::string(name),ARMCO,p};r.block=part.size()>1;r.wide=r.name=="T2_OUTER_2"||r.name=="T2_OUTER_0"||r.name=="T1_OUTER_0";add(r);}}};
    map("T1_SIDE",pts(osm::T1_SIDE));map("T1_OUTER",pts(osm::T1_OUTER));map("T2_OUTER",pts(osm::T2_OUTER));map("T3_EXIT",pts(osm::T3_EXIT));map("T1_INNER",pts(osm::T1_INNER));map("T2_INNER",pts(osm::T2_INNER));
    map("LINK_BEND",pts(osm::LINK_BEND));map("LINK_WEST",pts(osm::LINK_WEST));map("LINK_STUB",pts(osm::LINK_STUB));map("LINK_EAST",pts(osm::LINK_EAST));map("T3_INNER",pts(osm::T3_INNER));map("T3_INNER_E",pts(osm::T3_INNER2));
    // Closes the 6 m between the last length on the straight and the Turn 1 rail. Not seen in the clip; authored.
    {const auto&f=l.lines["STRAIGHT_L4"],&g=l.lines["T1_SIDE"];V p=f.front(),q=g.front();for(const V&x:{f.front(),f.back()})for(const V&y:{g.front(),g.back()})if(len(flat(x-y))<len(flat(p-q))){p=x;q=y;}add({"T1_LINK",ARMCO,{p,q}});}
    return l;}();return L;}
// Part of a left-hand length, with short units through the curve at its start.
std::vector<Node> railNodes(const Run&r,float a,float b){auto line=[&](float x,float y,float unitLen,float step){std::vector<V> p;const int n=max(1,int((y-x)/step));for(int i=0;i<=n;i++){const float s=x+(y-x)*i/n;V q=at(s,railOff(r.brk,s));q.z=ground(q.x,q.y);p.push_back(q);}return nodes(p,unitLen);};
    const float h=r.s0+(r.brk<0?28.f:BREAKS[r.brk].hook);if(a>h-1)return line(a,b,PITCH,8.f);if(b<h+1)return line(a,b,2.f,1.f);
    auto n=line(a,h,2.f,1.f),m=line(h,b,PITCH,8.f);const float base=n.back().s;n.pop_back();for(Node k:m){k.s+=base;n.push_back(k);}return n;}
// Fence posts of a left-hand length from a to b: every PITCH through the curve at its start, then on the clip's 8 m grid.
std::vector<Node> fenceNodes(const Run&r,float a,float b){std::vector<float> k{a};const float h=r.brk<0?a+16:r.brk?a:20.f;for(float s=a+PITCH;s<=h+.1f;s+=PITCH)k.push_back(s);
    for(float s=BAY0+BAY*std::ceil((k.back()+1.5f-BAY0)/BAY);s<b-1.5f;s+=BAY)k.push_back(s);k.push_back(b);
    std::vector<Node> n;float run=0;for(size_t i=0;i<k.size();i++){V q=at(k[i],railOff(r.brk,k[i]));q.z=ground(q.x,q.y);if(i)run+=len(q-n.back().p);n.push_back({q,V(),V(),run});}
    for(size_t i=0;i<n.size();i++){V x=unit(flat(n[i].p-n[i?i-1:0].p)),y=unit(flat(n[min(i+1,n.size()-1)].p-n[i].p));if(!i)x=y;if(i+1==n.size())y=x;n[i].t=unit(x+y);n[i].o=leftOf(n[i].t)/max(.5f,dot(n[i].t,y));}return n;}
float fenceStart(const Run&r){return r.s0+(r.brk<0?0.f:BREAKS[r.brk].bare);}
float fenceEnd(const Run&r){return r.s1-(r.brk+1<NB?BREAKS[r.brk+1].tail:0.f);}
}  // namespace

const std::vector<V>& barrierLine(const std::string&n){static const std::vector<V> none;auto&l=layout().lines;auto i=l.find(n);return i==l.end()?none:i->second;}
void barrierOpenings(std::vector<Opening> g){gaps=std::move(g);}
const std::vector<Opening>& pitOpenings(){return gaps;}
float pitWallEnd(){return PIT_END;}
Face barrierFace(float s,int side){Face f;
    if(side<0){if(s<ENTRY||s>PIT_END)return f;f.wall=f.fence=true;f.off=pitOff(s);f.top=PIT_TOP;f.mesh=f.off-PIT_BACK+.034f;f.fenceTop=PIT_FENCE;f.pitch=3.4f;for(auto&g:gaps)if(s>=g.s0&&s<=g.s1)f.fence=false;return f;}
    for(auto&r:layout().runs)if(r.name.rfind("STRAIGHT_L",0)==0&&s>=r.s0&&s<=r.s1){f.wall=true;f.fence=s>=fenceStart(r)&&s<=fenceEnd(r)&&!(s>LIGHTS.s0&&s<LIGHTS.s1);f.off=railOff(r.brk,s);f.base=.04f;f.top=RAIL_TOP;f.mesh=f.off+STAND_OFF-.006f;f.fenceTop=s<TALL_FROM?LOW_BEND:BEND;f.pitch=BAY;break;}
    return f;}

void barrier(Scene&S){Build b(S);uint32_t seed=0;
    {Node n;n.p=V(FAR_BLOCK[0],FAR_BLOCK[1],0);n.p.z=ground(n.p.x,n.p.y);n.t=unit(flat(road(FAR_BLOCK[0]).forward));n.o=leftOf(n.t);b.endBlock(n,-1.f,true,1.23f);}
    b.column(158.8f,14.1f,7.7f,4.9f);b.platform();
    for(const Run&r:layout().runs){seed++;
    if(r.kind==GATE){b.gate(r.p.front(),r.p.back());continue;}
    if(r.kind==PIT){auto n=nodes(r.p,7.f);b.pitWall(n);
        // Laid from high s to low, like the wall, so outward is the pit side. The post bases stand just outside each opening, so its full length is clear.
        auto list=gaps;std::sort(list.begin(),list.end(),[](const Opening&x,const Opening&y){return x.s0<y.s0;});float from=r.s0+.12f;auto length=[&](float to){if(to-from>.5f)b.pitFence(nodes(offsetLine(to,from,[](float s){return pitOff(s);}),3.4f));};
        for(auto&k:list){if(k.s1<=r.s0||k.s0>=r.s1)continue;length(k.s0-.09f);if(k.top<PIT_FENCE)b.pitFence(nodes(offsetLine(k.s1+.09f,k.s0-.09f,[](float s){return pitOff(s);}),3.4f),k.top);from=max(from,k.s1+.09f);}length(r.s1-.12f);
        const Node&e=r.down>0?n.front():n.back();const float g=r.down>0?-1.f:1.f;b.striped(e.p+e.t*(g*.80f)-unit(e.o)*.35f,e.t,unit(e.o),V(.75f,.50f,.615f));continue;}
    const bool left=r.name.rfind("STRAIGHT_L",0)==0;auto n=left?railNodes(r,r.s0,r.s1):nodes(r.p,PITCH);b.armco(n,r.beams);
    if(left){const float f=fenceStart(r),e1=fenceEnd(r);auto put=[&](float x,float y,uint32_t k){
            auto low=[&](float x,float y,uint32_t k){b.tallFence(fenceNodes(r,x,y),STAND_OFF,k,LOW_BEND,LOW_TIP,LOW_LEAN,b.dull);};auto tall=[&](float x,float y,uint32_t k){b.tallFence(fenceNodes(r,x,y),STAND_OFF,k,BEND,TIP,LEAN,b.dull);};
            if(y<=TALL_FROM)low(x,y,k);else if(x>=TALL_FROM)tall(x,y,k);else{low(x,TALL_FROM,k);tall(TALL_FROM+.16f,y,k+25);}};
        if(LIGHTS.s0>f&&LIGHTS.s1<e1){put(f,LIGHTS.s0,seed);put(LIGHTS.s1,e1,seed+50);}else put(f,e1,seed);}
    else if(r.name=="PIT_EXIT")b.tallFence(nodes(within(r.p,0,EXIT_FENCE[0],EXIT_FENCE[1]),BAY),STAND_OFF,seed,EXIT_BEND,EXIT_TIP,EXIT_LEAN,b.dull);
    else if(r.name=="T1_LINK")b.tallFence(nodes(r.p,BAY),STAND_OFF,seed,BEND,TIP,LEAN,b.dull);
    else if(r.name=="T2_INNER"){b.fence(nodes(within(r.p,1,-1e6f,SHOT_T2.s0),PITCH),CLOSE,TOP+.06f,seed);b.fence(nodes(within(r.p,1,SHOT_T2.s1,1e6f),PITCH),CLOSE,TOP+.06f,seed+50);}
    else if(r.name=="T1_OUTER_1"){b.fence(nodes(within(r.p,1,-1e6f,SHOT.s0),PITCH),CLOSE,TOP+.06f,seed);b.fence(nodes(within(r.p,1,SHOT.s1,1e6f),PITCH),CLOSE,TOP+.06f,seed+50);}
    else if(r.name=="T2_OUTER_2"){b.darkFence(nodes(within(r.p,1,-1e6f,T2_FENCE_Y),PITCH),CLOSE);const V e=r.p.back().y<r.p.front().y?r.p.back():r.p.front();b.darkFence(nodes({e+V(.75f,.35f,0),V(727.6f,-182.f,ground(727.6f,-182.f))},PITCH),CLOSE);}
    else if(r.name=="T2_OUTER_N")b.facing(nodes(r.p,2.f));
    else if(r.name=="T1_OUTER_0")b.fence(nodes(within(r.p,0,T1_FENCE_X,1e6f),PITCH),CLOSE,TOP+.06f,seed);
    else if(r.name=="T1_SIDE"){const auto k=nodes(within(r.p,0,SIDE_X,1e6f),SIDE_PITCH);b.tallFence(k,CLOSE,seed,2.95f,3.32f,.38f,b.dull);size_t j=0;for(size_t i=0;i<k.size();i++)if(std::abs(k[i].p.x-SIDE_BRACE)<std::abs(k[j].p.x-SIDE_BRACE))j=i;b.brace(k[j],CLOSE+.066f,b.dull);}
    else if(r.name=="T2_OUTER_0")b.fence(nodes(within(r.p,1,T2_TAIL_Y,1e6f),PITCH),CLOSE,TOP+.06f,seed);
    else if(r.fence)b.fence(n,CLOSE,TOP+.06f,seed);
if(r.block){const bool last=(r.down>0)!=r.up;b.endBlock(last?n.back():n.front(),last?1.f:-1.f,r.wide,left?.87f:r.wide&&r.name!="T2_OUTER_0"?1.14f:1.01f,left);}}}
}  // namespace bh
