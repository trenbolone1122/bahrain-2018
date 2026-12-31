// Primary bodywork: nose, monocoque skin, sidepods, airbox, engine cover, fin, tail.
// Authored reconstruction. Every surface is an analytic or B-spline loft, evaluated in car-local metres.
// Livery follows the 2018 Bahrain night race and daylight photographs of the same car: dark satin fin, graphite engine cover,
// red race number on the nose and on the fin. Driver name and flag are left off. It is baked into 4K maps from the same surface functions. Outlines come from livery_art.h.
#include "scene.h"
#include "livery_art.h"
#include "bh_body.h"
#include <cstdio>
#include <cstring>
#include <functional>
#include <fstream>
#include <mutex>

namespace vehicle {
using std::vector;
using std::string;
static float sat(float x){return std::clamp(x,0.f,1.f);}
static float ss(float a,float b,float x){float t=sat((x-a)/(b-a));return t*t*(3-2*t);}
static float lerp(float a,float b,float t){return a+(b-a)*t;}

// Natural cubic spline through authored stations. Keys may ascend or descend.
struct Curve {
    vector<float> x,y,m;
    Curve(std::initializer_list<std::pair<float,float>> k){
        vector<std::pair<float,float>> s(k);std::sort(s.begin(),s.end());
        for(auto&p:s){x.push_back(p.first);y.push_back(p.second);}
        int n=int(x.size());m.assign(n,0);vector<float>c(n,0),d(n,0);
        for(int i=1;i<n-1;i++){
            float h0=x[i]-x[i-1],h1=x[i+1]-x[i],b=2*(h0+h1)-h0*c[i-1];
            c[i]=h1/b;d[i]=(6*((y[i+1]-y[i])/h1-(y[i]-y[i-1])/h0)-h0*d[i-1])/b;
        }
        for(int i=n-2;i>0;i--)m[i]=d[i]-c[i]*m[i+1];
    }
    float operator()(float q)const{
        int n=int(x.size());
        if(q<=x[0])return y[0];
        if(q>=x[n-1])return y[n-1];
        int i=int(std::upper_bound(x.begin(),x.end(),q)-x.begin())-1;
        float h=x[i+1]-x[i],a=(x[i+1]-q)/h,b=1-a;
        return a*y[i]+b*y[i+1]+((a*a*a-a)*m[i]+(b*b*b-b)*m[i+1])*h*h/6;
    }
};

// Rear light, 2018 technical regulations article 14.5: centre of its rear face 300 +/-5 mm above the reference plane and
// at least 595 mm behind the rear axle (3.2.3 caps the car at 710 mm). The car sits raked, so the plane, which is the
// underside of the central floor in aero.cpp, is at z = .0288 - .012 x: .082 at the lamp, not the .05 it has mid-car.
static constexpr float LAMP_X=-4.4295f, LAMP_Z=.0288f-.012f*LAMP_X+.300f;
// Offset of the cockpit group (cockpit cut, airbox, cover column) from its authored stations, in metres forward.
static const float AHEAD=.32f;
static float ck(float x){return x+AHEAD;}
// ---------------------------------------------------------------- monocoque and nose
static const float TIP=1.04f,TUBEND=-2.36f+AHEAD;
// Authored station for a car station: identical ahead of the axle, shifted from the windscreen back.
static float station(float x){return x-AHEAD*ss(0.f,-1.f+AHEAD,x);}
static const Curve tubTop{{1.04f,.300f},{.95f,.327f},{.80f,.372f},{.60f,.430f},{.40f,.486f},{.20f,.537f},{0,.574f},{-.20f,.595f},
    {-.40f,.607f},{-.60f,.613f},{-.80f,.619f},{-1.00f,.629f},{-1.12f,.6345f},{-1.20f,.636f},{-1.30f,.6375f},{-1.42f,.650f},{-1.60f,.667f},{-1.9f,.670f},{-2.36f,.668f}};
static const Curve tubLow{{1.04f,.228f},{.95f,.235f},{.80f,.250f},{.60f,.270f},{.40f,.300f},{.20f,.330f},{0,.340f},{-.20f,.330f},
    {-.40f,.313f},{-.60f,.297f},{-.80f,.268f},{-1.00f,.215f},{-1.20f,.145f},{-1.40f,.090f},{-1.60f,.070f},{-2.36f,.070f}};
static const Curve tubHalf{{1.04f,.112f},{.95f,.110f},{.80f,.106f},{.60f,.101f},{.40f,.100f},{.20f,.107f},{0,.126f},{-.13f,.148f},{-.27f,.176f},
    {-.43f,.214f},{-.60f,.248f},{-.75f,.272f},{-.90f,.291f},{-1.00f,.303f},{-1.20f,.319f},{-1.33f,.331f},{-1.50f,.349f},{-1.70f,.357f},{-2.0f,.359f},{-2.36f,.355f}};
// Flat crown half-width, depth of the widest point below the crown, and keel half-width.
static const Curve tubCrown{{1.04f,.097f},{.95f,.096f},{.80f,.092f},{.60f,.087f},{.40f,.086f},{.20f,.092f},{0,.109f},{-.13f,.127f},{-.27f,.149f},{-.43f,.173f},{-.60f,.191f},{-.80f,.204f},{-1.0f,.214f},{-1.2f,.225f},{-2.36f,.24f}};
static const Curve tubDrop{{1.04f,.022f},{.80f,.028f},{.40f,.036f},{0,.050f},{-.27f,.060f},{-.60f,.070f},{-.85f,.086f},{-1.0f,.115f},{-1.2f,.20f},{-2.36f,.22f}};
static const Curve tubKeel{{1.04f,.092f},{.80f,.088f},{.40f,.080f},{0,.083f},{-.40f,.110f},{-.80f,.165f},{-1.2f,.27f},{-2.36f,.33f}};
static const Curve tubSquare{{1.04f,2.3f},{.7f,2.5f},{.3f,2.9f},{0,3.3f},{-.5f,3.6f},{-1.0f,3.7f},{-1.3f,4.2f},{-1.6f,5.6f},{-2.36f,5.8f}};
static const Curve tubTaper{{1.04f,.05f},{.5f,.10f},{0,.22f},{-.5f,.34f},{-1.0f,.32f},{-1.4f,.16f},{-2.36f,.06f}};

struct Section {vector<V> p;vector<float> s;};
static const int NS=900;
static void measure(Section& r){r.s.resize(r.p.size());r.s[0]=0;for(size_t i=1;i<r.p.size();i++)r.s[i]=r.s[i-1]+len(r.p[i]-r.p[i-1]);}
static V along(const Section& r,float t){
    t=std::abs(t);float q=t*r.s.back();
    int i=int(std::upper_bound(r.s.begin(),r.s.end(),q)-r.s.begin())-1;i=std::clamp(i,0,int(r.s.size())-2);
    float d=r.s[i+1]-r.s[i];return mix(r.p[i],r.p[i+1],d>1e-9f?(q-r.s[i])/d:0);
}
// Twice-integrated quartic kernel: rounds a polygon corner with continuous curvature.
static float ramp(float t){if(t<=-1)return 0;if(t>=1)return t;float q=t*t;return t*.5f+.9375f*(q*.5f-q*q/6+q*q*q/30)+.15625f;}
// Squared section: flat crown, crisp upper edge, near-flat flank, keel. Top centre to bottom centre.
static Section squared(float x,float q){
    float zt=tubTop(q),zb=tubLow(q),w=tubHalf(q),wc=tubCrown(q),dz=std::min(tubDrop(q),(zt-zb)*.62f),wb=std::min(tubKeel(q),w*.98f),cam=.035f*wc;
    V p[5]={{x,0,zt},{x,wc,zt-cam},{x,w,zt-dz},{x,wb,zb+.004f},{x,0,zb}};
    float L[5]={wc*.5f,0,0,0,wb*.4f};
    const float want[5]={0,lerp(.016f,.050f,ss(.2f,-.9f,q)),lerp(.030f,.075f,ss(.4f,-.9f,q)),lerp(.030f,.055f,ss(.4f,-.8f,q)),0};
    p[0].z+=.3125f*L[0]*cam/wc;
    float seg[4],at[5]={0,0,0,0,0};V d[4];
    for(int i=0;i<4;i++){seg[i]=len(p[i+1]-p[i]);d[i]=(p[i+1]-p[i])/seg[i];at[i+1]=at[i]+seg[i];}
    for(int i=1;i<4;i++)L[i]=std::min(want[i],.49f*std::min(seg[i-1],seg[i]));
    Section r;r.p.resize(NS+1);
    for(int i=0;i<=NS;i++){
        float s=at[4]*i/NS;int k=0;while(k<3&&s>at[k+1])k++;
        V o=p[k]+d[k]*(s-at[k]);
        for(int c=0;c<5;c++)if(L[c]>0&&std::abs(s-at[c])<L[c]){
            V in=c?d[c-1]:V{0,d[0].y,-d[0].z},out=c<4?d[c]:V{0,d[3].y,-d[3].z};float t=(s-at[c])/L[c];
            o=p[c]-in*(L[c]*ramp(-t))+out*(L[c]*ramp(t));
        }
        r.p[i]=o;
    }
    r.p[0].y=r.p[NS].y=0;measure(r);return r;
}
// Cockpit section: the superellipse the coaming was fitted to.
static Section boxed(float x,float q){
    float zt=tubTop(q),zb=tubLow(q),w=tubHalf(q),n=tubSquare(q),k=tubTaper(q),zc=lerp(zb,zt,.53f),nl=lerp(n,2.5f,.55f);
    Section r;r.p.resize(NS+1);
    for(int i=0;i<=NS;i++){
        float phi=PI*i/NS,c=std::cos(phi),s=std::max(0.f,std::sin(phi)),e=c>0?2/n:2/nl;
        float y=w*std::pow(s,e),z=c>0?zc+(zt-zc)*std::pow(c,e):zc-(zc-zb)*std::pow(-c,e);
        if(z<zc){float h=(zc-z)/(zc-zb);y*=1-k*h*h*(3-2*h);}
        r.p[i]={x,y,z};
    }
    measure(r);return r;
}
static Section tubSection(float x){
    float q=station(x),k=ss(-.84f,-1.14f,q);
    if(k>=1)return boxed(x,q);
    Section r=squared(x,q);
    if(k>0){Section b=boxed(x,q);vector<V> m(NS+1);for(int i=0;i<=NS;i++)m[i]=mix(along(r,i/float(NS)),along(b,i/float(NS)),k);r.p=m;}
    const float L=.075f;
    if(x>TIP-L){ // rounded in plan and in side view, blunt across the middle
        float a=(x-(TIP-L))/L,cy=std::pow(std::max(0.f,1-std::pow(a,3.0f)),1/3.0f),cz=std::pow(std::max(0.f,1-std::pow(a,2.1f)),1/2.1f),zc=lerp(tubLow(q),tubTop(q),.46f);
        for(V&p:r.p){p.y*=cy;p.z=zc+(p.z-zc)*cz;}
    }
    measure(r);return r;
}
V tubPoint(float x,float t){V p=along(tubSection(x),t);if(t<0)p.y=-p.y;return p;}

// ---------------------------------------------------------------- sidepod and engine cover net
struct Row {float x,zs,wc,zv,yv,ysh,zsh,yo,zo,yl,zl,yf,zf,sweep,inset;};
static const int NJ=19;
static const vector<Row>& rows(){
    static const vector<Row> r=[]{
    vector<Row> t={
    // x      spine  column deck  valley shoulder     widest       under-turn   foot  low   sweep inset
    {-1.960f,.620f,.100f,.620f,.300f,.520f,.606f,.752f,.460f,.575f,.292f,.380f,.095f,.10f,.050f},
    {-1.780f,.620f,.100f,.620f,.300f,.512f,.612f,.738f,.468f,.565f,.322f,.355f,.095f,.24f,.036f},
    {-1.670f,.620f,.100f,.620f,.300f,.505f,.611f,.722f,.471f,.555f,.336f,.345f,.095f,.31f,.024f},
    {-1.626f,.620f,.100f,.620f,.300f,.502f,.610f,.717f,.471f,.552f,.340f,.342f,.095f,.32f,.019f},
    {-1.606f,.620f,.100f,.620f,.300f,.501f,.609f,.715f,.471f,.551f,.341f,.341f,.095f,.32f,.008f},
    {-1.624f,.620f,.100f,.620f,.300f,.502f,.610f,.717f,.471f,.552f,.340f,.342f,.095f,.32f,.000f},
    {-1.680f,.620f,.100f,.620f,.300f,.506f,.612f,.725f,.470f,.557f,.334f,.346f,.095f,.30f,.000f},
    {-1.800f,.620f,.100f,.620f,.300f,.514f,.612f,.740f,.466f,.567f,.317f,.358f,.095f,.22f,.000f}};
    // Flank shape against car station; the column in front of it rides with the cockpit group.
    static const Curve deck{{-1.8f,.620f},{-2.11f,.620f},{-2.31f,.618f},{-2.48f,.612f},{-2.62f,.603f},{-2.79f,.584f},{-2.97f,.557f},{-3.15f,.527f},{-3.33f,.501f},{-3.5f,.483f},{-3.66f,.474f},{-3.82f,.474f},{-3.96f,.478f},{-4.03f,.480f}},
        yv{{-1.8f,.300f},{-2.21f,.300f},{-2.31f,.297f},{-2.48f,.285f},{-2.62f,.267f},{-2.79f,.240f},{-2.97f,.208f},{-3.15f,.178f},{-3.33f,.152f},{-3.5f,.133f},{-3.66f,.120f},{-3.82f,.111f},{-4.03f,.100f}},
        ysh{{-1.8f,.514f},{-1.96f,.522f},{-2.11f,.526f},{-2.21f,.524f},{-2.31f,.518f},{-2.48f,.499f},{-2.62f,.473f},{-2.79f,.434f},{-2.97f,.385f},{-3.15f,.330f},{-3.33f,.273f},{-3.5f,.226f},{-3.66f,.193f},{-3.82f,.170f},{-3.96f,.153f},{-4.03f,.145f}},
        zsh{{-1.8f,.612f},{-1.96f,.607f},{-2.11f,.601f},{-2.31f,.589f},{-2.48f,.574f},{-2.62f,.559f},{-2.79f,.537f},{-2.97f,.511f},{-3.15f,.485f},{-3.33f,.463f},{-3.5f,.450f},{-3.66f,.447f},{-3.82f,.451f},{-3.96f,.459f},{-4.03f,.463f}},
        yo{{-1.8f,.740f},{-1.96f,.753f},{-2.11f,.757f},{-2.21f,.756f},{-2.31f,.750f},{-2.48f,.729f},{-2.62f,.697f},{-2.79f,.643f},{-2.97f,.569f},{-3.15f,.480f},{-3.33f,.386f},{-3.5f,.305f},{-3.66f,.245f},{-3.82f,.204f},{-3.96f,.176f},{-4.03f,.164f}},
        zo{{-1.8f,.466f},{-1.96f,.458f},{-2.11f,.447f},{-2.31f,.429f},{-2.48f,.412f},{-2.62f,.397f},{-2.79f,.377f},{-2.97f,.355f},{-3.15f,.337f},{-3.33f,.326f},{-3.5f,.323f},{-3.66f,.329f},{-3.82f,.343f},{-3.96f,.360f},{-4.03f,.369f}},
        yl{{-1.8f,.567f},{-1.96f,.578f},{-2.11f,.584f},{-2.31f,.583f},{-2.48f,.573f},{-2.62f,.557f},{-2.79f,.525f},{-2.97f,.473f},{-3.15f,.406f},{-3.33f,.334f},{-3.5f,.271f},{-3.66f,.222f},{-3.82f,.187f},{-3.96f,.160f},{-4.03f,.149f}},
        zl{{-1.8f,.317f},{-1.96f,.291f},{-2.11f,.265f},{-2.31f,.234f},{-2.48f,.214f},{-2.62f,.200f},{-2.79f,.187f},{-2.97f,.176f},{-3.15f,.168f},{-3.33f,.166f},{-3.5f,.172f},{-3.66f,.190f},{-3.82f,.222f},{-3.96f,.260f},{-4.03f,.281f}},
        yf{{-1.8f,.358f},{-1.96f,.379f},{-2.11f,.399f},{-2.31f,.421f},{-2.48f,.429f},{-2.62f,.429f},{-2.79f,.419f},{-2.97f,.394f},{-3.15f,.354f},{-3.33f,.303f},{-3.5f,.253f},{-3.66f,.210f},{-3.82f,.177f},{-3.96f,.150f},{-4.03f,.138f}},
        zf{{-1.8f,.095f},{-1.96f,.097f},{-2.11f,.099f},{-2.31f,.101f},{-2.62f,.105f},{-2.97f,.109f},{-3.15f,.112f},{-3.33f,.114f},{-3.5f,.118f},{-3.66f,.138f},{-3.82f,.190f},{-3.96f,.246f},{-4.03f,.272f}},
        sweep{{-1.8f,.22f},{-1.96f,.10f},{-2.11f,.03f},{-2.21f,0},{-4.03f,0}};
    const float A=AHEAD;
    static const Curve spine{{-1.80f,.620f},{-2.205f+A,.620f},{-2.262f+A,.680f},{-2.31f+A,.820f},{-2.375f+A,.938f},{-2.48f+A,.988f},{-2.62f+A*.8f,.980f},{-2.80f+A*.4f,.925f},
        {-2.97f,.858f-.03f*A},{-3.15f,.785f},{-3.33f,.716f},{-3.50f,.655f},{-3.66f,.608f},{-3.82f,.580f},{-3.96f,.570f},{-4.03f,.566f}};
    static const Curve column{{-1.80f,.100f},{-2.21f+A,.098f},{-2.262f+A,.096f},{-2.375f+A,.108f},{-2.48f+A,.122f},{-2.62f+A*.8f,.124f},{-2.80f+A*.4f,.114f},{-2.97f,.102f},{-3.15f,.091f},{-3.33f,.082f},{-3.5f,.076f},{-3.66f,.073f},{-4.03f,.068f}};
    vector<float> at;
    if(A<.1f)at={-1.96f,-2.11f};
    for(float q:{-2.21f,-2.262f,-2.31f,-2.375f,-2.48f})at.push_back(q+A);
    if(A>.1f)at.insert(at.end(),{-2.30f,-2.45f});
    at.insert(at.end(),{-2.62f,-2.79f,-2.97f,-3.15f,-3.33f,-3.50f,-3.66f,-3.82f,-3.96f,-4.03f});
    for(float x:at){
        float z=x>-2.205f+A?.620f:spine(x);
        t.push_back({x,z,column(x),deck(x),yv(x),ysh(x),zsh(x),yo(x),zo(x),yl(x),zl(x),yf(x),zf(x),std::max(0.f,sweep(x)),0});
    }
    return t;}();
    return r;
}
static std::array<V,NJ> rowPoints(const Row& r){
    std::array<V,NJ> p;
    static const float cy[7]={0,.50f,.90f,1.10f,1.34f,0,1},cz[7]={0,.025f,.13f,.38f,.68f,.90f,1.0f};
    float H=r.zs-r.zv,q=r.inset;
    for(int j=0;j<7;j++){
        float y=j<5?r.wc*cy[j]:j==5?lerp(r.wc*1.45f,r.yv,.42f):r.yv;
        p[j]={r.x,y,r.zs-H*cz[j]};
    }
    float ysh=r.ysh,zsh=r.zsh-q,yo=r.yo-q,zo=r.zo,yl=r.yl-q*.4f,zl=r.zl+q;
    p[7]={r.x,lerp(r.yv,ysh,.52f),lerp(r.zv-q,zsh,.55f)+.001f};
    p[8]={r.x,ysh,zsh};
    p[9]={r.x,lerp(ysh,yo,.56f),lerp(zsh,zo,.105f)};
    p[10]={r.x,lerp(ysh,yo,.90f),lerp(zsh,zo,.42f)};
    p[11]={r.x,yo,zo};
    p[12]={r.x,lerp(yo,yl,.20f),lerp(zo,zl,.52f)};
    p[13]={r.x,lerp(yo,yl,.56f),lerp(zo,zl,.86f)};
    p[14]={r.x,yl,lerp(zl,r.zf,.06f)};
    p[15]={r.x,lerp(yl,r.yf,.58f),lerp(zl,r.zf,.27f)};
    p[16]={r.x,lerp(yl,r.yf,.93f),lerp(zl,r.zf,.62f)};
    p[17]={r.x,r.yf,lerp(zl,r.zf,.90f)};
    p[18]={r.x,r.yf-.004f,r.zf};
    for(int j=6;j<NJ;j++)p[j].x-=r.sweep*std::max(0.f,p[j].y-.36f);
    return p;
}
struct Net {
    int nu,nv;vector<V> c;
    V at(int i,int j)const{
        if(j<0){V p=at(i,-j);p.y=-p.y;return p;}
        if(j>=nv)return at(i,nv-1)*2-at(i,2*(nv-1)-j);
        if(i<0)return at(0,j)*2-at(-i,j);
        if(i>=nu)return at(nu-1,j)*2-at(2*(nu-1)-i,j);
        return c[i*nv+j];
    }
    static void basis(float t,float*b){float s=1-t;b[0]=s*s*s/6;b[1]=(3*t*t*t-6*t*t+4)/6;b[2]=(3*s*s*s-6*s*s+4)/6;b[3]=t*t*t/6;}
    V eval(float u,float v)const{
        int i=std::clamp(int(std::floor(u)),0,nu-2),j=std::clamp(int(std::floor(v)),0,nv-2);
        float a[4],b[4];basis(u-i,a);basis(v-j,b);V r;
        for(int k=0;k<4;k++)for(int l=0;l<4;l++)r+=at(i+k-1,j+l-1)*(a[k]*b[l]);
        return r;
    }
};
static const Net& coverNet(){
    static const Net n=[]{
        Net a;a.nu=int(rows().size());a.nv=NJ;
        for(auto&r:rows())for(V p:rowPoints(r))a.c.push_back(p);
        vector<V> goal=a.c;
        // Pull the approximating surface onto the authored points without solving for exact interpolation.
        for(int k=0;k<3;k++){
            vector<V> d(goal.size());
            for(int i=0;i<a.nu;i++)for(int j=0;j<a.nv;j++)d[i*a.nv+j]=goal[i*a.nv+j]-a.eval(float(i),float(j));
            for(size_t i=0;i<d.size();i++)a.c[i]+=d[i]*.85f;
        }
        return a;
    }();
    return n;
}
// Net parameter for a station behind the airbox, where rows are planar in x.
static float coverU(float x){
    float a=8,b=float(coverNet().nu-1);
    for(int i=0;i<32;i++){float m=(a+b)*.5f;(coverNet().eval(m,8).x>x?a:b)=m;}
    return (a+b)*.5f;
}
V coverPoint(float u,float v,int side){V p=coverNet().eval(u,v);p.y*=side;return p;}
static V coverNormal(float u,float v,int side){
    const Net&n=coverNet();float e=.012f;
    V a=n.eval(std::min(u+e,float(n.nu-1)),v)-n.eval(std::max(0.f,u-e),v),b=n.eval(u,std::min(v+e,18.f))-n.eval(u,std::max(0.f,v-e));
    V m=unit(cross(b,a));if(u>5.f&&dot(m,V{0,.5f,.35f})<0&&v<14)m=-m;
    m.y*=side;return m;
}

// ---------------------------------------------------------------- grid meshing with trims and grooves
struct Grid {int nu=0,nv=0;vector<Vert> v;Vert& at(int i,int j){return v[i*nv+j];}};
static void normals(Grid& g,V inside){
    for(int i=0;i<g.nu;i++)for(int j=0;j<g.nv;j++){
        V a=g.at(std::min(i+1,g.nu-1),j).p-g.at(std::max(i-1,0),j).p,b=g.at(i,std::min(j+1,g.nv-1)).p-g.at(i,std::max(j-1,0)).p;
        g.at(i,j).n=unit(cross(a,b));
    }
    (void)inside;
}
static void orient(Grid& g,bool flip){if(flip)for(auto&v:g.v)v.n=-v.n;}
using Field=std::function<float(V)>; // negative is removed
static void emit(Scene& s,Vert a,Vert b,Vert c,int m){
    V f=cross(b.p-a.p,c.p-a.p);if(dot(f,f)<1e-20f)return;
    s.smooth(a,b,c,m);
}
static Vert cut(const Vert&a,const Vert&b,float fa,float fb){
    float t=fa/(fa-fb);return {mix(a.p,b.p,t),unit(mix(a.n,b.n,t)),{lerp(a.uv.u,b.uv.u,t),lerp(a.uv.v,b.uv.v,t)}};
}
static void clipped(Scene& s,Vert a,Vert b,Vert c,int m,const Field* f){
    if(!f){emit(s,a,b,c,m);return;}
    Vert p[3]={a,b,c};float d[3];int in=0;
    for(int i=0;i<3;i++){d[i]=(*f)(p[i].p);in+=d[i]>=0;}
    if(!in)return;
    if(in==3){emit(s,a,b,c,m);return;}
    vector<Vert> q;
    for(int i=0;i<3;i++){int k=(i+1)%3;if(d[i]>=0)q.push_back(p[i]);if((d[i]>=0)!=(d[k]>=0))q.push_back(cut(p[i],p[k],d[i],d[k]));}
    for(size_t i=1;i+1<q.size();i++)emit(s,q[0],q[i],q[i+1],m);
}
static void mesh(Scene& s,Grid& g,std::function<int(int,int)> mat,const Field* f=nullptr){
    for(int i=0;i+1<g.nu;i++)for(int j=0;j+1<g.nv;j++){
        int m=mat(i,j);if(m<0)continue;
        clipped(s,g.at(i,j),g.at(i+1,j),g.at(i+1,j+1),m,f);clipped(s,g.at(i,j),g.at(i+1,j+1),g.at(i,j+1),m,f);
    }
}
// Even samples plus tight support lines around each shut line, so grooves are real geometry.
static vector<float> samples(float a,float b,int n,const vector<float>& seams,float w){
    vector<float> r;for(int i=0;i<=n;i++)r.push_back(lerp(a,b,i/float(n)));
    for(float q:seams)for(float k:{-2.6f,-1.25f,-.75f,0.f,.75f,1.25f,2.6f})r.push_back(q+k*w);
    std::sort(r.begin(),r.end());if(b<a)std::reverse(r.begin(),r.end());
    vector<float> o;float lo=std::min(a,b),hi=std::max(a,b);
    for(float q:r){if(q<lo-1e-6f||q>hi+1e-6f)continue;if(o.empty()||std::abs(q-o.back())>w*.12f)o.push_back(q);}
    return o;
}
static float groove(float d,float w){float q=std::abs(d)/w;return q<.8f?1:q<1.25f?1-ss(.8f,1.25f,q):0;}

// ---------------------------------------------------------------- artwork: outline marks rasterised once, sampled with a box filter
struct Stamp {
    int w=0,h=0;float px=0,x0=0,y0=0;vector<uint8_t> a; // coverage, px per unit of mark height
    float at(float x,float y)const{
        x=(x-x0)*px-.5f;y=(y-y0)*px-.5f;int i=int(std::floor(x)),j=int(std::floor(y));if(i<0||j<0||i+1>=w||j+1>=h)return 0;
        x-=i;y-=j;const uint8_t*q=&a[size_t(j)*w+i];return ((q[0]*(1-x)+q[1]*x)*(1-y)+(q[w]*(1-x)+q[w+1]*x)*y)/255.f;
    }
};
static Stamp rasterise(const char* id,float px){
    const livery::TypeLine* t=livery::art(id);Stamp r;if(!t){std::fprintf(stderr,"livery mark missing: %s\n",id);return r;}
    vector<vector<std::pair<float,float>>> loops;const char*c=t->path;char op=0;std::pair<float,float> p{0,0};
    auto num=[&]{while(*c==' '||*c==',')c++;char*e;float v=std::strtof(c,&e);c=e;return v;};
    auto pt=[&]{float x=num(),y=num();return std::pair<float,float>(x,y);};
    while(*c){
        while(*c==' ')c++;
        if(!*c)break;
        if(std::strchr("MLQCZ",*c)){op=*c++;if(op=='Z')continue;}
        if(op=='M'){p=pt();loops.push_back({p});op='L';}
        else if(op=='L'){p=pt();loops.back().push_back(p);}
        else if(op=='Q'){auto a=pt(),b=pt();for(int i=1;i<=10;i++){float t1=i/10.f,s=1-t1;loops.back().push_back({s*s*p.first+2*s*t1*a.first+t1*t1*b.first,s*s*p.second+2*s*t1*a.second+t1*t1*b.second});}p=b;}
        else if(op=='C'){auto a=pt(),b=pt(),d=pt();for(int i=1;i<=16;i++){float t1=i/16.f,s=1-t1,A=s*s*s,B=3*s*s*t1,C=3*s*t1*t1,D=t1*t1*t1;loops.back().push_back({A*p.first+B*a.first+C*b.first+D*d.first,A*p.second+B*a.second+C*b.second+D*d.second});}p=d;}
        else break;
    }
    float lx=1e9f,ly=1e9f,hx=-1e9f,hy=-1e9f;for(auto&l:loops)for(auto&q:l){lx=std::min(lx,q.first);hx=std::max(hx,q.first);ly=std::min(ly,q.second);hy=std::max(hy,q.second);}
    r.px=px;r.x0=lx-3/px;r.y0=ly-3/px;r.w=int((hx-lx)*px)+7;r.h=int((hy-ly)*px)+7;r.a.assign(size_t(r.w)*r.h,0);
    const int SUB=4;vector<float> row(r.w);vector<std::pair<float,int>> hit;
    for(int j=0;j<r.h;j++){
        std::fill(row.begin(),row.end(),0.f);
        for(int k=0;k<SUB;k++){
            float y=r.y0+(j+(k+.5f)/SUB)/px;hit.clear();
            for(auto&l:loops)for(size_t i=0;i<l.size();i++){auto a=l[i],b=l[(i+1)%l.size()];if((a.second<=y)==(b.second<=y))continue;hit.push_back({a.first+(y-a.second)*(b.first-a.first)/(b.second-a.second),a.second<=y?1:-1});}
            std::sort(hit.begin(),hit.end());int wind=0;
            for(size_t i=0;i+1<hit.size();i++){
                wind+=hit[i].second;if(!wind)continue;
                float a=(hit[i].first-r.x0)*px,b=(hit[i+1].first-r.x0)*px;
                for(int x=std::max(0,int(a));x<=std::min(r.w-1,int(b));x++)row[x]+=std::max(0.f,std::min(b,x+1.f)-std::max(a,float(x)))/SUB;
            }
        }
        for(int x=0;x<r.w;x++)r.a[size_t(j)*r.w+x]=uint8_t(std::lround(255*sat(row[x])));
    }
    return r;
}

// ---------------------------------------------------------------- livery
static const V SILVER{.56f,.585f,.60f},GUN{.050f,.056f,.062f},TEAL{.004f,.40f,.345f},EMERALD{.003f,.290f,.235f},BLUE{.018f,.215f,.60f},AQUA{.006f,.660f,.540f},INK{.012f,.013f,.015f},WHITE{.82f,.84f,.84f},
    BLACK{.0085f,.0092f,.0100f},NAVY{.006f,.012f,.060f},RED{.52f,.012f,.016f},FLUO{.42f,.62f,.012f},SATIN{.072f,.076f,.079f},GRAPHITE{.046f,.049f,.052f},RACE{bh::NUMBER_RED[0],bh::NUMBER_RED[1],bh::NUMBER_RED[2]};
struct Paint {
    V c;float px;
    float cover(float d)const{return sat(.5f-d/px);}
    void lay(V k,float d,float a=1){c=mix(c,k,cover(d)*a);}
    void soft(V k,float a){c=mix(c,k,sat(a));}
};
// One mark on the surface. x,z is its centre, h its height; rule adds a dark outline of that width.
struct Mark {
    Stamp ink;float wide,x,z,h,rule;V colour;
    Mark(const char* id,float x,float z,float h,V colour,float rule=0):ink(rasterise(id,h/.00042f)),wide(livery::art(id)?livery::art(id)->width:1),x(x),z(z),h(h),rule(rule),colour(colour){}
    // s runs along the text and t up, metres from the mark centre.
    void lay(Paint& p,float s,float t,float du,float dv)const{
        if(std::abs(s)>wide*h*.5f+h*.25f+rule+.004f||std::abs(t)>h*.62f+rule+.004f)return;
        float u=s/h+wide*.5f,v=t/h+.5f;
        auto box=[&](float a,float b){float q=0;for(int i=-1;i<=1;i++)for(int j=-1;j<=1;j++)q+=ink.at(u+a+i*du/(3*h),v+b+j*dv/(3*h));return q/9;};
        if(rule>0){float e=0;for(int k=0;k<12;k++){float a=TAU*k/12;e=std::max(e,ink.at(u+rule/h*std::cos(a),v+rule/h*std::sin(a)));}p.soft(BLACK,e);}
        float k=box(0,0);if(k>0)p.soft(colour,k);
    }
};
// A streak of light: offset below a guide line and width against station, with a feathered lower side.
struct Streak {Curve drop,wide,gain;V c;float glow;};
static void light(Paint& p,const Streak& k,float x,float d){
    float g=k.gain(x);if(g<=.002f)return;
    float w=std::max(.0004f,k.wide(x)),q=d-k.drop(x);
    float core=std::max(sat(.5f-(std::abs(q)-w*.5f)/p.px),.0f),haze=std::exp(-std::max(0.f,std::abs(q)-w*.5f)/(q>0?k.glow:k.glow*.35f))*.34f;
    p.soft(k.c,g*std::max(core*(.80f+.20f*sat(.5f-q/w)),haze));
}
static float hash2(int x,int y){uint32_t h=uint32_t(x)*374761393u+uint32_t(y)*668265263u;h=(h^(h>>13))*1274126177u;return ((h^(h>>16))&0xffffff)/16777215.f;}
static float noise(float x,float y){float a=std::floor(x),b=std::floor(y),u=x-a,v=y-b;int i=int(a),j=int(b);u=u*u*(3-2*u);v=v*v*(3-2*v);return lerp(lerp(hash2(i,j),hash2(i+1,j),u),lerp(hash2(i,j+1),hash2(i+1,j+1),u),v);}
// Running dirt: fine rubber specks and a faint film, heavier low down and on forward faces.
static void grime(Paint& p,float a,float b,float amount){
    float f=noise(a*9,b*31)*.6f+noise(a*27,b*90)*.4f;p.c*=1-amount*.16f*f;
    float cell=.0052f;int i=int(std::floor(a/cell)),j=int(std::floor(b/cell));float r=hash2(i+911,j-77);
    if(r<amount*.05f){float cx=(i+.25f+.5f*hash2(i,j+5))*cell,cy=(j+.25f+.5f*hash2(i+9,j))*cell,q=.00035f+.0007f*hash2(i+3,j+8);p.lay({.016f,.015f,.014f},std::hypot(a-cx,b-cy)-q,.75f);}
}
static const char* TUBMAP="assets/bh_monocoque_v1.ppm";
static const char* COVERMAP="assets/bh_cover_v1.ppm";
static const char* AIRMAP="assets/body_airbox_v3.ppm";
#ifndef BH_TEX
#define BH_TEX 4096
#endif
static const int TEX=BH_TEX,AIRTEX=4096;
static bool present(const char* f){std::ifstream i(f,std::ios::binary|std::ios::ate);return i&&i.tellg()>1000;}
// Rows are produced with v rising; the file stores the top of the picture (v=1) first.
static void writeMap(const string& file,int w,int h,const std::function<void(int,vector<V>&)>& row){
    std::ofstream o(file+".part",std::ios::binary);if(!o)return;
    o<<"P6\n"<<w<<" "<<h<<"\n255\n";vector<V> line(w);vector<uint8_t> b(w*3);
    static const vector<uint8_t> enc=[]{vector<uint8_t> e(4097);for(int i=0;i<=4096;i++){float a=(i/4096.f)*(i/4096.f);e[i]=uint8_t(std::lround(255*(a<=.0031308f?12.92f*a:1.055f*std::pow(a,1/2.4f)-.055f)));}return e;}();
    for(int y=0;y<h;y++){
        row(h-1-y,line);
        for(int x=0;x<w;x++)for(int k=0;k<3;k++)b[x*3+k]=enc[int(std::sqrt(sat(line[x][k]))*4096)];
        o.write(reinterpret_cast<char*>(b.data()),b.size());
    }
    o.close();std::rename((file+".part").c_str(),file.c_str());
}
// Height at which the silver crown gives way to black, measured down from the crown.
static const Curve tubEdge{{1.04f,.020f},{.8f,.024f},{.4f,.028f},{.1f,.036f},{-.1f,.052f},{-.3f,.082f},{-.5f,.106f},{-.8f,.126f},{-1.1f,.134f},{-1.5f,.136f},{-2.1f,.140f}};
static const vector<Streak>& noseStreaks(){
    static const vector<Streak> k{
        {{{.9f,.001f},{.5f,.003f},{.1f,.006f},{-.3f,.010f},{-.7f,.018f},{-1.1f,.040f},{-1.6f,.092f}},{{.9f,.0025f},{.4f,.0045f},{0,.0075f},{-.5f,.0125f},{-1.f,.017f},{-1.6f,.013f}},{{.92f,0},{.70f,.75f},{.3f,1},{-1.7f,1}},AQUA,.010f},
        {{{.8f,.010f},{.4f,.014f},{.05f,.021f},{-.35f,.036f},{-.7f,.054f},{-1.05f,.092f},{-1.6f,.170f}},{{.8f,.002f},{.3f,.0055f},{-.1f,.0095f},{-.6f,.018f},{-1.1f,.021f},{-1.6f,.016f}},{{.80f,0},{.55f,.8f},{.1f,1},{-1.7f,1}},AQUA,.017f},
        {{{.7f,.016f},{.3f,.021f},{0,.031f},{-.3f,.052f},{-.7f,.050f},{-1.1f,.066f},{-1.6f,.128f}},{{.7f,.0014f},{.1f,.0036f},{-.5f,.0060f},{-1.2f,.0055f},{-1.6f,.004f}},{{.66f,0},{.40f,.9f},{-1.2f,1},{-1.7f,.8f}},BLUE,.007f},
        {{{.5f,.024f},{.1f,.034f},{-.25f,.064f},{-.6f,.088f},{-1.0f,.130f},{-1.6f,.222f}},{{.5f,.0016f},{0,.0055f},{-.5f,.012f},{-1.f,.016f},{-1.6f,.012f}},{{.48f,0},{.20f,.55f},{-.4f,.85f},{-1.7f,.9f}},EMERALD,.022f},
        {{{.3f,.030f},{0,.047f},{-.3f,.083f},{-.6f,.118f},{-1.0f,.150f},{-1.6f,.205f}},{{.3f,.0010f},{-.2f,.0030f},{-.8f,.0042f},{-1.6f,.0034f}},{{.28f,0},{.05f,.8f},{-1.f,.9f},{-1.7f,.7f}},BLUE,.008f},
        {{{.1f,.055f},{-.2f,.092f},{-.6f,.140f},{-1.0f,.182f},{-1.6f,.262f}},{{.1f,.0012f},{-.4f,.0050f},{-1.f,.0080f},{-1.6f,.0070f}},{{.08f,0},{-.25f,.5f},{-.9f,.75f},{-1.7f,.6f}},AQUA,.016f}};
    return k;
}
// Shared by the flanks: car height at which the centre of a side mark sits, against arc length down the skin.
[[maybe_unused]] static void bakeTub(){
    vector<Section> sec(TEX);vector<float> xs(TEX),edge(TEX);
    for(int i=0;i<TEX;i++){
        xs[i]=lerp(TIP,TUBEND,(i+.5f)/TEX);sec[i]=tubSection(xs[i]);float z=sec[i].p[0].z-tubEdge(xs[i]);int k=1;while(k<NS&&sec[i].p[k].z>z)k++;
        edge[i]=lerp(sec[i].s[k-1],sec[i].s[k],sat((sec[i].p[k-1].z-z)/std::max(1e-6f,sec[i].p[k-1].z-sec[i].p[k].z)));
    }
    float du=std::abs(xs[1]-xs[0]);
    const float P=-.200f; // vanity panel centre
    const vector<Mark> nose{
        {"DROP_FIELD",.710f,0,.132f,WHITE},{"DROP_LINE",.710f,0,.132f,TEAL},{"DROP_DOT",.710f,0,.132f,TEAL},
        {"STAR_RING",.935f,0,.116f,BLACK,.0012f},{"STAR_LIT",.935f,0,.116f,{.20f,.21f,.22f},.0010f},{"STAR_SHADE",.935f,0,.116f,{.045f,.048f,.052f}},
        {"PIRELLI",.832f,0,.0315f,BLACK},{"PIRELLI_CUT",.832f,0,.0315f,SILVER},
        {"TOMMY",.5437f,0,.0085f,WHITE},{"HILFIGER",.5963f,0,.0085f,WHITE}};
    // No lettering ahead of the windscreen: the onboard view of the 2018 Bahrain clip shows plain silver there.
    writeMap(TUBMAP,TEX,TEX,[&](int y,vector<V>& o){
        float t=(y+.5f)/TEX*2-1,at=std::abs(t),sd=t<0?-1.f:1.f;
        for(int i=0;i<TEX;i++){
            float x=xs[i],L=sec[i].s.back(),a=at*L,d=a-edge[i],dv=2*L/TEX;V pos=along(sec[i],at);
            Paint q{SILVER,.0010f};
            float blur=lerp(.0012f,.052f,ss(.15f,-.85f,x));q.soft(BLACK,ss(-blur*.45f,blur*.55f,d));
            if(d>-.04f)for(auto&k:noseStreaks())light(q,k,x,d);
            // Fluorescent rings around the two jacking and bulkhead points on each flank.
            for(V g:{V{.050f,0,.470f},V{.066f,0,.372f}})q.lay(FLUO,std::abs(std::hypot(x-g.x,pos.z-g.z)-.0135f)-.0026f);
            // Crown marks read from ahead of the car: along +y, with their tops toward the cockpit.
            if(a<.13f&&x>-1.f){
                float s=sd*a,u;
                u=x-.570f;if(std::abs(u)<.036f&&std::abs(s)<.079f){
                    q.lay(NAVY,std::max(std::abs(u)-.0340f,std::abs(s)-.0775f));
                    q.lay(WHITE,std::max(std::abs(u)-.0180f,std::abs(s+.0388f)-.0388f));q.lay(RED,std::max(std::abs(u)-.0180f,std::abs(s-.0388f)-.0388f));}
                for(auto&m:nose)m.lay(q,s,(m.x-x)*1.035f,dv,du);
                // Race number across the vanity panel, ahead of the positioning puck.
                {const float H=.106f,W=bh::numberWidth(bh::WIDE)*H;float t1=(-.147f-x)*1.02f,s1=s+W*.5f;if(t1>-.01f&&t1<H+.01f&&std::abs(s)<W*.5f+.01f)q.lay(RACE,bh::number(bh::WIDE,s1/H,t1/H)*H);}
                // Vanity panel: oval shut line with a bright chamfer beside it.
                float e=(std::pow(std::pow(std::abs((x-P)/.118f),2.5f)+std::pow(std::abs(s/.074f),2.5f),1/2.5f)-1)*.082f;
                q.lay(WHITE,std::abs(e+.0014f)-.0005f,.45f);q.lay({.004f,.004f,.004f},std::abs(e)-.0009f,.95f);
                // Access panel ahead of the windscreen, open to the cockpit rim. Width and front edge traced from the onboard
                // view of the clip through the fitted camera; its front edge is mostly behind the halo there, so that run is inferred.
                {const float HW=.058f,FRONT=-.588f,R=.030f;float qx=x-(FRONT-R),qy=a-(HW-R);
                 float f=std::hypot(std::max(qx,0.f),std::max(qy,0.f))+std::min(std::max(qx,qy),0.f)-R;
                 q.lay({.006f,.006f,.007f},std::abs(f-.0007f)-.0005f,.80f);q.lay(WHITE,std::abs(f+.0008f)-.0009f,.75f);}
            }
            grime(q,x,sd*a,lerp(.35f,1.f,ss(.6f,1.04f,x))+.25f*ss(0,.12f,d));
            o[i]=q.c;
        }
    });
}
// Upper black airbrush on the engine cover: top and bottom heights against station.
static const Curve cloudTop{{-1.80f,.80f},{-2.00f,.865f},{-2.16f,.905f},{-2.35f,.912f},{-2.6f,.888f},{-2.9f,.824f},{-3.2f,.735f},{-3.5f,.655f},{-3.8f,.590f},{-4.03f,.57f}};
static const Curve cloudLow{{-1.80f,.690f},{-2.10f,.690f},{-2.4f,.668f},{-2.7f,.632f},{-3.0f,.592f},{-3.3f,.550f},{-3.6f,.510f},{-4.03f,.49f}};
// Strength of the graphite along the car: full to the AMG mark, thinning under the number, closing again at the hot tail.
static const Curve cloudGain{{-1.80f,1},{-2.60f,1},{-2.80f,.96f},{-2.95f,.80f},{-3.10f,.56f},{-3.24f,.50f},{-3.36f,.72f},{-3.50f,1},{-4.03f,1}};
// Net v of the silver-to-black change on the sidepod flank, and streak offsets from it.
static const Curve flankEdge{{-1.5f,10.95f},{-1.8f,11.05f},{-2.1f,11.25f},{-2.4f,11.45f},{-2.7f,11.55f},{-3.0f,11.45f},{-3.3f,11.2f},{-3.6f,11.1f},{-4.03f,11.2f}};
static const vector<Streak>& podStreaks(){
    static const vector<Streak> k{
        {{{-1.5f,-.050f},{-1.75f,-.020f},{-2.0f,.022f},{-2.3f,.050f},{-2.6f,.048f},{-2.9f,.022f},{-3.2f,-.006f},{-3.5f,-.020f}},{{-1.5f,.014f},{-1.9f,.018f},{-2.4f,.014f},{-2.9f,.008f},{-3.4f,.002f}},{{-1.45f,1},{-2.8f,1},{-3.1f,.7f},{-3.45f,0}},AQUA,.016f},
        {{{-1.5f,.005f},{-1.75f,.042f},{-2.0f,.080f},{-2.3f,.100f},{-2.6f,.092f},{-2.9f,.058f},{-3.2f,.020f},{-3.5f,-.004f}},{{-1.5f,.018f},{-1.9f,.021f},{-2.4f,.017f},{-2.9f,.010f},{-3.4f,.002f}},{{-1.45f,1},{-2.9f,1},{-3.2f,.6f},{-3.5f,0}},AQUA,.022f},
        {{{-1.5f,-.018f},{-1.8f,.030f},{-2.1f,.062f},{-2.4f,.070f},{-2.7f,.064f},{-3.0f,.030f},{-3.4f,-.010f}},{{-1.5f,.004f},{-2.0f,.0065f},{-2.6f,.005f},{-3.3f,.0015f}},{{-1.45f,.9f},{-2.8f,1},{-3.3f,0}},BLUE,.009f},
        {{{-1.5f,.048f},{-1.8f,.098f},{-2.1f,.134f},{-2.4f,.146f},{-2.7f,.128f},{-3.0f,.086f},{-3.4f,.030f}},{{-1.5f,.012f},{-2.0f,.018f},{-2.6f,.013f},{-3.3f,.004f}},{{-1.45f,.85f},{-2.7f,.95f},{-3.05f,.55f},{-3.4f,0}},EMERALD,.026f},
        {{{-1.5f,.070f},{-1.8f,.118f},{-2.1f,.158f},{-2.4f,.176f},{-2.7f,.160f},{-3.0f,.120f},{-3.3f,.070f}},{{-1.5f,.0035f},{-2.1f,.0070f},{-2.7f,.0050f},{-3.2f,.0015f}},{{-1.45f,.9f},{-2.6f,1},{-3.2f,0}},AQUA,.012f},
        {{{-1.5f,.085f},{-1.8f,.140f},{-2.1f,.186f},{-2.4f,.205f},{-2.7f,.190f},{-3.0f,.150f}},{{-1.5f,.002f},{-2.2f,.0038f},{-2.9f,.0015f}},{{-1.45f,.7f},{-2.5f,.9f},{-3.0f,0}},BLUE,.008f},
        {{{-1.5f,-.046f},{-1.75f,-.016f},{-2.0f,.026f},{-2.3f,.054f},{-2.6f,.052f},{-2.9f,.026f}},{{-1.5f,.0012f},{-2.2f,.0022f},{-2.8f,.0010f}},{{-1.45f,.6f},{-2.3f,.9f},{-2.8f,0}},WHITE,.003f}};
    return k;
}
static float cloud(float x,float z){return sat(cloudGain(x))*ss(cloudLow(x)-.045f,cloudLow(x)+.055f,z)*std::max(1-ss(cloudTop(x)-.050f,cloudTop(x)+.022f,z),ss(-3.30f,-3.50f,x));}
[[maybe_unused]] static void bakeCover(){
    const Net&n=coverNet();const int NV=1024;float U=float(n.nu-1);
    // Arc length and height tables per column, so marks keep their proportions over the compound surface.
    vector<float> arcs(size_t(TEX)*(NV+1)),high(size_t(TEX)*(NV+1)),edge(TEX),xs(TEX);
    for(int i=0;i<TEX;i++){
        float u=U*(i+.5f)/TEX;V last=n.eval(u,0);float*a=&arcs[size_t(i)*(NV+1)],*z=&high[size_t(i)*(NV+1)];z[0]=last.z;xs[i]=n.eval(u,11).x;
        for(int k=1;k<=NV;k++){V p=n.eval(u,18.f*k/NV);a[k]=a[k-1]+len(p-last);z[k]=p.z;last=p;}
    }
    auto arc=[&](int i,float v){float q=std::clamp(v/18.f*NV,0.f,NV-.001f);int k=int(q);const float*a=&arcs[size_t(i)*(NV+1)];return lerp(a[k],a[k+1],q-k);};
    // First crossing of a height at or below net line v0.
    auto level=[&](int i,float z,float v0){const float*h=&high[size_t(i)*(NV+1)],*a=&arcs[size_t(i)*(NV+1)];int k=std::max(1,int(v0/18*NV));while(k<NV&&h[k]>z)k++;return lerp(a[k-1],a[k],sat((h[k-1]-z)/std::max(1e-6f,h[k-1]-h[k])));};
    for(int i=0;i<TEX;i++)edge[i]=arc(i,flankEdge(xs[i]));
    const float SX=-2.515f,SZ=.775f;
    const vector<Mark> marks{
        {"PETRONAS_I",-2.085f,.462f,.0980f,WHITE,.0034f},
        {"STAR_RING",SX,SZ,.212f,{.74f,.78f,.79f},.0016f},{"STAR_LIT",SX,SZ,.212f,{.82f,.85f,.86f},.0010f},{"STAR_SHADE",SX,SZ,.212f,{.36f,.39f,.41f}},
        {"AMG",-2.765f,.726f,.0262f,WHITE},{"EQ",-2.668f,.682f,.0210f,{.012f,.22f,.62f}},{"POWERPLUS",-2.782f,.682f,.0155f,WHITE},
        {"PETRONAS",-3.150f,.452f,.0265f,BLACK},{"PRIMAX",-3.150f,.408f,.0330f,BLACK}};
    vector<vector<float>> base(marks.size(),vector<float>(TEX,-1.f));
    for(size_t m=0;m<marks.size();m++)for(int i=0;i<TEX;i++)if(U*(i+.5f)/TEX>4.4f&&std::abs(xs[i]-marks[m].x)<marks[m].wide*marks[m].h*.5f+.12f)base[m][i]=level(i,marks[m].z,marks[m].z>.6f?.4f:8.5f);
    const float EX=ck(-2.440f),EZ=.700f;vector<float> oval(TEX);for(int i=0;i<TEX;i++)oval[i]=level(i,EZ,.4f);
    const Mark fe("FE",EX,EZ,.034f,WHITE);
    writeMap(COVERMAP,TEX,TEX,[&](int y,vector<V>& o){
        float w=(y+.5f)/TEX*2-1,v=std::abs(w)*18;int side=w<0?-1:1;
        for(int i=0;i<TEX;i++){
            float u=U*(i+.5f)/TEX,a=arc(i,v),d=a-edge[i],dv=arcs[size_t(i)*(NV+1)+NV]*2/TEX,du=i+1<TEX?std::abs(xs[i+1]-xs[i]):.0006f;
            V p=n.eval(u,v);float x=p.x;Paint q{SILVER,.0011f};
            if(v<9.5f)q.soft(mix(GRAPHITE,BLACK,ss(-3.30f,-3.60f,x)),cloud(x,p.z)*.985f);
            q.soft(BLACK,ss(-.030f,.026f,d));
            if(d>-.10f&&v>8)for(auto&k:podStreaks())light(q,k,x,d);
            // Shut line between the engine cover and the sidepod, with its bright lower chamfer.
            if(x<-2.02f){float e=a-arc(i,8.55f);q.lay(WHITE,std::abs(e-.0013f)-.0005f,.30f);q.lay({.004f,.004f,.004f},std::abs(e)-.0008f,.9f);}
            for(size_t m=0;m<marks.size();m++)if(base[m][i]>=0){float s=-side*(x-marks[m].x),h=base[m][i]-a;marks[m].lay(q,s,h,du,dv);}
            // Red oval marking the extinguisher pull.
            {float s=-side*(x-EX),h=oval[i]-a;if(std::abs(s)<.05f&&std::abs(h)<.05f&&u>7.5f){float e=(std::hypot(s/.034f,h/.021f)-1)*.024f;q.lay(WHITE,e-.0028f);q.lay(RED,e);fe.lay(q,s,h,du,dv);}}
            grime(q,x,side*a,.25f+.75f*ss(.02f,.25f,d));
            o[i]=q.c;
        }
    });
}
// Airbox skin: u from lip to column, v around the section from keel (0) through crown (.5).
static const float AZ=.918f,AX0=-2.150f+AHEAD,AX1=-2.480f+AHEAD;
static float airRadius(float x,float th);
[[maybe_unused]] static void bakeAirbox(){
    const Mark q0("QUALCOMM",lerp(AX0,AX1,.445f),0,.0400f,BLACK);
    writeMap(AIRMAP,AIRTEX,AIRTEX,[&](int y,vector<V>& o){
        float t=(y+.5f)/AIRTEX*2-1,th=std::abs(t)*PI,side=t<0?-1.f:1.f;
        for(int i=0;i<AIRTEX;i++){
            float x=lerp(AX0,AX1,(i+.5f)/AIRTEX),r=airRadius(x,th),z=AZ+r*std::cos(th);Paint q{SILVER,.0005f};
            float low=lerp(.858f,cloudTop(AX1)-.012f,ss(AX0-.05f,AX1,x));
            q.soft(BLACK,(1-ss(low-.055f,low+.030f,z))*ss(AX0-.015f,AX0-.12f,x));
            float h=(1.26f-th)*r;if(std::abs(h)<.05f)q0.lay(q,-side*(x-q0.x),h,.00016f,.0004f);
            grime(q,x,side*th*r,.35f);o[i]=q.c;
        }
    });
}

// ---------------------------------------------------------------- assembly
struct Mats {int tub,cover,airbox,fin,red,silver,gun,teal,ink,carbon,gloss,steel,bolt,dark,exhaust,heat,lens,rubber,rain,core,tcam,lamp,numFin,numCover,letter;};
static Mats materials(Scene& s){
    Mats m;
    m.tub=s.mat({1,1,1},.25f,.92f,PAINT,1,{},s.texture(TUBMAP));
    m.cover=s.mat({1,1,1},.25f,.92f,PAINT,1,{},s.texture(COVERMAP));
    m.airbox=s.mat({1,1,1},.25f,.92f,PAINT,1,{},s.texture(AIRMAP));
    m.fin=s.mat(SATIN,.46f,.30f,PAINT,.18f);
    m.red=s.mat({.50f,.010f,.012f},.24f,.1f,PAINT,1);
    m.silver=s.mat(SILVER,.25f,.92f,PAINT,1);
    m.gun=s.mat(GUN,.28f,.72f,PAINT,1);
    m.teal=s.mat(TEAL,.26f,.62f,PAINT,1);
    m.ink=s.mat(INK,.38f,.1f,PAINT,.7f);
    m.carbon=s.mat({.021f,.022f,.024f},.34f,.05f,CARBON,.75f);
    m.gloss=s.mat({.008f,.008f,.009f},.10f,0,PLAIN,1);
    m.steel=s.mat({.55f,.54f,.52f},.26f,1,STEEL);
    m.bolt=s.mat({.36f,.36f,.37f},.32f,1,STEEL);
    m.dark=s.mat({.0035f,.0035f,.004f},.82f,0,CARBON);
    m.exhaust=s.mat({.43f,.36f,.29f},.30f,1,STEEL);
    m.heat=s.mat({.20f,.17f,.21f},.34f,1,STEEL);
    m.lens=s.mat({.010f,.012f,.018f},.03f,0,GLASS,1);
    m.rubber=s.mat({.012f,.012f,.012f},.72f,0,RUBBER);
    m.rain=s.mat({.120f,.0040f,.0030f},.14f,0,PLAIN,1); // LED domes. Unlit: the light is off in a dry session, never emissive here
    m.core=s.mat({.055f,.056f,.058f},.48f,.8f,STEEL);
    m.tcam=s.mat({.013f,.014f,.015f},.30f,0,PAINT,.8f);
    m.lamp=s.mat({.045f,.0012f,.0010f},.06f,0,PLAIN,1);                  // ruby lens window behind the LEDs, also unlit
    // Raised number: two entries, so that the part on the fin can be told from the part on the cover.
    m.numFin=s.mat(RACE,.32f,.20f,PAINT,.8f);m.numCover=s.mat(RACE,.32f,.20f,PAINT,.8f);
    m.letter=s.mat({bh::LETTER_WHITE[0],bh::LETTER_WHITE[1],bh::LETTER_WHITE[2]},.34f,0,PAINT,.8f);
    return m;
}
// Front half of the opening, agreed with cockpit.cpp: half outline in car axes from the centreline back to the parallel sides.
static const vector<V>& notchLine(){
    static const vector<V> line=[]{
        const V k[]={{-.8712f,-.055f,0},{-.8700f,0,0},{-.8712f,.055f,0},{-.8760f,.105f,0},{-.8850f,.145f,0},{-.8975f,.1615f,0},{-.9150f,.1730f,0},{-.9600f,.1930f,0},{-1.0000f,.2010f,0},{-1.0500f,.2080f,0},{-1.1000f,.2140f,0},
                     {-1.1400f,.2200f,0},{-1.2000f,.2360f,0},{-1.2400f,.2500f,0},{-1.3000f,.2720f,0},{-1.3600f,.3040f,0},{-1.4200f,.3290f,0},{-1.4800f,.3350f,0},{-1.5600f,.3350f,0},{-1.64f,.335f,0}};
        const int K=int(sizeof(k)/sizeof(k[0]));vector<V> o;
        for(int i=1;i+2<K;i++)for(int j=0;j<14;j++){ // Catmull-Rom through the agreed points
            float t=j/14.f,t2=t*t,t3=t2*t;
            o.push_back((k[i]*2.f+(k[i+1]-k[i-1])*t+(k[i-1]*2.f-k[i]*5.f+k[i+1]*4.f-k[i+2])*t2+(k[i]*3.f-k[i-1]-k[i+1]*3.f+k[i+2])*t3)*.5f);
        }
        o.push_back(k[K-2]);return o;
    }();
    return line;
}
static float notch(float x,float y){ // signed distance, positive outside
    y=std::abs(y);
    const auto&l=notchLine();float d=1e9f;bool in=false;
    for(size_t i=0;i+1<l.size();i++){
        V a=l[i],e=l[i+1]-a,q=V{x,y,0}-a;float t=sat(dot(q,e)/dot(e,e));d=std::min(d,len(q-e*t));
        if((a.x>x)!=(l[i+1].x>x)&&y<lerp(a.y,l[i+1].y,(x-a.x)/(l[i+1].x-a.x)))in=true;
    }
    return in?-d:d;
}
static float opening(float x,float y){ // positive outside the cockpit cut
    float hx=.455f,cx=ck(-1.785f),k=x>cx?4.2f:7.f;
    float q=std::pow(std::abs((x-cx)/hx),k)+std::pow(std::abs(y/.335f),k);
    float rear=(std::pow(q,1/k)-1)*.33f;if(x<-1.50f)return rear;
    return lerp(notch(x,y),rear,ss(-1.40f,-1.50f,x)); // both lines run at |y| .33 where they are blended
}
static void buildTub(Scene& s,const Mats& m){
    const vector<float> seam{.045f};
    vector<float> xs;for(int i=0;i<26;i++){float a=i/26.f;xs.push_back(TIP-.075f*(1-std::cos(a*PI*.5f))-1e-5f);}
    for(float x:samples(TIP-.075f,TUBEND,480,seam,.0016f))xs.push_back(x);
    vector<float> ts;for(float t:samples(0,1,150,{},.001f))ts.push_back(t);
    Grid g;g.nu=int(xs.size());g.nv=int(ts.size())*2-1;g.v.resize(size_t(g.nu)*g.nv);
    int h=int(ts.size())-1;
    for(int i=0;i<g.nu;i++){
        Section q=tubSection(xs[i]);
        for(int j=0;j<g.nv;j++){
            float t=ts[std::abs(j-h)]*(j<h?-1:1);V p=along(q,t);if(j<h)p.y=-p.y;
            g.at(i,j).p=p;g.at(i,j).uv={(TIP-xs[i])/(TIP-TUBEND),(t+1)*.5f};
        }
    }
    normals(g,{});
    V probe=g.at(g.nu/2,h).n;orient(g,probe.z<0);
    vector<V> disp(g.v.size());
    for(int i=0;i<g.nu;i++)for(float q:seam){float k=groove(xs[i]-q,.0016f);if(k>0)for(int j=0;j<g.nv;j++)disp[size_t(i)*g.nv+j]=g.at(i,j).n*(-.0022f*k);}
    bool up=probe.z>0;for(size_t i=0;i<disp.size();i++)g.v[i].p+=disp[i];
    normals(g,{});orient(g,!up);
    Field keep=[](V p){
        float a=p.z>.52f&&p.x<-.82f?opening(p.x,p.y):1.f;
        if(p.x<ck(-2.0f)&&p.z>.52f)a=std::min(a,std::abs(p.y)-.335f);
        return a;
    };
    mesh(s,g,[&](int,int){return m.tub;},&keep);
    // Twin cooling mouths low on the blunt tip.
    for(int q:{-1,1})s.sphere({TIP-.0035f,q*.024f,.2585f},{.0062f,.0165f,.0060f},m.dark,36,18);
}
static void buildCover(Scene& s,const Mats& m){
    const Net&n=coverNet();
    const float seamX=coverU(-3.06f);const vector<float> su{seamX},sv{9.55f};
    float w=.0018f;
    vector<float> us;
    for(float u:samples(0,9,170,{},.004f))us.push_back(u);
    for(float u:samples(9,float(n.nu-1),330,su,.0105f))if(u>us.back()+1e-4f)us.push_back(u);
    vector<float> vs=samples(0,18,190,{},.004f);
    for(int side:{1,-1}){
        Grid g;g.nu=int(us.size());g.nv=int(vs.size());g.v.resize(size_t(g.nu)*g.nv);
        for(int i=0;i<g.nu;i++)for(int j=0;j<g.nv;j++){
            V p=coverPoint(us[i],vs[j],side);
            float k=groove((us[i]-seamX)/.0105f,1.f);
            if(k>0)p-=coverNormal(us[i],vs[j],side)*(.0024f*k);
            g.at(i,j).p=p;g.at(i,j).uv={us[i]/float(n.nu-1),(1+side*vs[j]/18)*.5f};
        }
        normals(g,{});
        // Orientation from a point known to be on the outer flank.
        int a=int(std::lower_bound(us.begin(),us.end(),9.5f)-us.begin()),b=int(std::lower_bound(vs.begin(),vs.end(),11.f)-vs.begin());
        orient(g,g.at(a,b).n.y*side<0);
        Field keep=[](V p){
            float a=1;
            if(p.x>ck(-2.30f)&&p.z<.665f&&p.z>.45f)a=std::max(ck(-2.238f)-p.x,std::abs(p.y)-.337f);
            return a;
        };
        mesh(s,g,[&](int i,int){return us[i]<3.6f?m.carbon:m.cover;},&keep);
    }
    (void)w;
}
static float columnRadius(float x,float zc,float th){ // polar radius of the cover column about (0,zc)
    float u=coverU(x),lo=0,hi=7;V d{0,std::sin(th),std::cos(th)};
    for(int i=0;i<30;i++){float k=(lo+hi)*.5f;V p=coverPoint(u,k,1);float a=std::atan2(p.y,p.z-zc);(a<th?lo:hi)=k;}
    V p=coverPoint(u,lo,1);(void)d;return std::hypot(p.y,p.z-zc);
}
// Intake outline about (0,AZ): flat crown, rounded shoulders, sides drawn in toward the keel.
static float intake(float th,float grow){
    float c=std::cos(th),t=std::abs(std::sin(th)),b=(c>0?.092f:.086f)+grow,n=3.1f,lo=0,hi=.3f;
    for(int i=0;i<24;i++){float r=(lo+hi)*.5f,z=r*c,a=(.138f-.030f*ss(.03f,-.09f,z))+grow;(std::pow(r*t/a,n)+std::pow(std::abs(z)/b,n)<1?lo:hi)=r;}
    return lo;
}
static const int AN=180;
static float airRadius(float x,float th){
    static const vector<float> col=[]{vector<float> c(AN+1);for(int j=0;j<=AN;j++){float a=PI*j/AN;c[j]=a<1.85f?columnRadius(AX1,AZ,std::max(a,1e-3f)):0;}return c;}();
    static const vector<std::array<float,2>> lip=[]{vector<std::array<float,2>> c(AN+1);for(int j=0;j<=AN;j++)c[j]={intake(PI*j/AN,0),intake(PI*j/AN,.009f)};return c;}();
    float q=std::clamp(th/PI*AN,0.f,AN-.001f);int j=int(q);float f=q-j;
    auto inner=[&](int i){float a=PI*i/AN;return lerp(a<1.85f?col[i]+.0016f:.060f,.060f,ss(1.35f,1.85f,a));};
    float k=ss(AX0-.05f,AX1,x);
    return lerp(lerp(lerp(lip[j][0],lip[j+1][0],f),lerp(lip[j][1],lip[j+1][1],f),ss(AX0,AX0-.10f,x)),lerp(inner(j),inner(j+1),f),k);
}
static void buildAirbox(Scene& s,const Mats& m){
    const int N=AN;
    vector<std::array<float,2>> prof; // x and radial offset: throat, lip, skin
    for(int i=0;i<=10;i++)prof.push_back({lerp(AX0-.21f,AX0-.014f,i/10.f),-.014f-.014f*(1-i/10.f)});
    for(int i=1;i<14;i++){float a=PI*i/14.f;prof.push_back({AX0-.014f+.014f*std::sin(a),-.0070f-.0070f*std::cos(a)});}
    const int skin=int(prof.size());
    for(int i=0;i<=90;i++)prof.push_back({lerp(AX0-.014f,AX1,i/90.f),0});
    Grid g;g.nu=int(prof.size());g.nv=2*N+1;g.v.resize(size_t(g.nu)*g.nv);
    for(int i=0;i<g.nu;i++)for(int j=0;j<g.nv;j++){
        int k=std::abs(j-N);float px=prof[i][0],th=PI*k/N,r=airRadius(std::max(px,AX1),th)+prof[i][1];
        // The lip leans: its crown leads its lower edge.
        float x=px-.030f*(1-std::cos(th))*.5f*(1-ss(AX0,AX1,px));
        g.at(i,j)={{x,r*std::sin(th)*(j<N?-1:1),AZ+r*std::cos(th)},{},{sat((AX0-px)/(AX0-AX1)),(1+(j<N?-1:1)*k/float(N))*.5f}};
    }
    normals(g,{});orient(g,g.at(g.nu-20,N).n.z<0);
    mesh(s,g,[&](int i,int){return i<11?m.dark:i<skin?m.silver:m.airbox;});
    // Two converging blades in the throat split the engine feed from the cooler feeds.
    for(int q:{-1,1}){
        vector<Vert> a,b;V nq=unit(V{0,float(q),.42f});
        for(int i=0;i<=16;i++){float f=i/16.f,z=lerp(AZ-.074f,AZ+.079f,f),y=q*lerp(.066f,.022f,f);a.push_back({{AX0-.052f,y,z},nq,{0,f}});b.push_back({{AX0-.19f,y*.9f,z},nq,{1,f}});}
        for(int i=0;i<16;i++){s.smooth(a[i],b[i],b[i+1],m.carbon);s.smooth(a[i],b[i+1],a[i+1],m.carbon);}
        vector<V> edge;for(auto&v:a)edge.push_back(v.p);s.tube(edge,.0028f,m.carbon,10);
    }
    s.obox({AX0-.202f,0,AZ+.002f},{.002f,0,0},{0,.092f,0},{0,0,.070f},m.dark);
    // Side cooler ears below the shoulder: open flattened ducts that fair into the cover.
    for(int side:{1,-1}){
        const int A=46,B=64;Grid e;e.nu=A+1;e.nv=B+1;e.v.resize(size_t(A+1)*(B+1));
        for(int i=0;i<=A;i++)for(int j=0;j<=B;j++){
            float a=i/float(A),t=TAU*j/B,f=a<.12f?0:(a-.12f)/.88f; // 0..12% is the throat returning inside
            float x=a<.12f?AX0-.075f-.055f*(1-a/.12f):lerp(AX0-.075f,AX0-.330f,f),shut=1-.94f*std::pow(f,2.6f),in=a<.12f?.0045f+.004f*(1-a/.12f):0;
            float hw=.054f*shut-in*shut,hh=.0225f*lerp(1.f,shut,.8f)-in*shut,cy=lerp(.166f,.120f,f*f),c=std::cos(t),d=std::sin(t);
            e.at(i,j)={{x-.012f*(c+1)*(1-f),side*(cy+hw*std::copysign(std::pow(std::abs(c),.62f),c)),AZ-.052f-.012f*f+hh*std::copysign(std::pow(std::abs(d),.62f),d)},{},{a,j/float(B)}};
        }
        normals(e,{});for(int i=0;i<=A;i++)e.at(i,0).n=e.at(i,B).n=unit(e.at(i,0).n+e.at(i,B).n);
        orient(e,e.at(A/2,B/4).n.z<0);mesh(s,e,[&](int i,int){return i<A*.12f?m.dark:m.gun;});
        s.obox({AX0-.128f,side*.160f,AZ-.053f},{.0015f,0,0},{0,.046f,0},{0,0,.016f},m.dark);
    }
}
// Fin crown: level with the airbox, then a straight fall to a short trailing edge.
static float finTop(float x){float a=1.006f,b=1.006f+.545f*(x+2.965f),h=.030f,d=b-a;return a+(d>h?0:d<-h?d:-(h-d)*(h-d)/(4*h));}
static void buildFin(Scene& s,const Mats& m){
    const float X0=-2.30f,X1=-3.610f;
    const int N=230,K=34;Grid g[2];
    for(int q=0;q<2;q++){
        g[q].nu=N+1;g[q].nv=K+1;g[q].v.resize(size_t(N+1)*(K+1));
        for(int i=0;i<=N;i++){
            float x=lerp(X0,X1,i/float(N)),z0=coverPoint(coverU(x),0,1).z-.010f,h=std::max(.004f,finTop(x)-z0);
            for(int j=0;j<=K;j++){
                float f=std::sin(j/float(K)*PI*.5f),thick=.0034f*std::sqrt(std::max(0.f,1-std::pow(f,14.f)))*std::min(1.f,i/8.f)*std::sqrt(std::min(1.f,(N-i)/4.f));
                g[q].at(i,j)={{x-.022f*f*ss(-3.4f,X1,x),(q?-1:1)*thick,z0+h*f},{},{i/float(N),j/float(K)}};
            }
        }
        normals(g[q],{});orient(g[q],g[q].at(N/2,K/3).n.y*(q?-1:1)<0);
        mesh(s,g[q],[&](int,int){return m.fin;});
    }
    // Rounded fillet where the fin leaves the spine.
    for(int side:{1,-1}){
        const int B=10;Grid f;f.nu=N+1;f.nv=B+1;f.v.resize(size_t(N+1)*(B+1));
        for(int i=0;i<=N;i++){
            float x=lerp(X0+.01f,X1+.02f,i/float(N)),u=coverU(x),k=std::min(1.f,std::min(i,N-i)/14.f);V top=coverPoint(u,0,1);
            V foot=coverPoint(u,.75f,side)+coverNormal(u,.75f,side)*.0003f;float lift=std::min(.020f*k+.0004f,std::max(.0004f,finTop(x)-top.z-.002f));V wall{x,side*.0036f,top.z+lift},knee{x,side*.0060f,top.z+.0006f};
            for(int j=0;j<=B;j++){float t=j/float(B),r=1-t;f.at(i,j)={foot*(r*r)+knee*(2*r*t)+wall*(t*t),{},{i/float(N),t}};}
        }
        normals(f,{});orient(f,f.at(N/2,B/2).n.y*side<0);mesh(s,f,[&](int,int){return m.fin;});
    }
}
// Raised paint: a grid laid on the skin and trimmed by a field, negative inside. low marks points on the cover itself.
static void raised(Scene& s,Grid& g,const vector<float>& d,const vector<char>& low,int side,int onFin,int onCover){
    const float LIFT=.0004f;
    normals(g,{});
    {size_t k=size_t(g.nu/2)*g.nv+g.nv/2;orient(g,g.v[k].n.y*side<0);}
    for(Vert&v:g.v)v.p+=v.n*LIFT;
    for(int i=0;i+1<g.nu;i++)for(int j=0;j+1<g.nv;j++){
        size_t q[4]={size_t(i)*g.nv+j,size_t(i+1)*g.nv+j,size_t(i+1)*g.nv+j+1,size_t(i)*g.nv+j+1};int paint=low[q[0]]?onCover:onFin;
        for(int k=0;k<2;k++){
            size_t c[3]={q[0],q[k+1],q[k+2]};Vert poly[6];int n=0;
            for(int e=0;e<3;e++){size_t a=c[e],b=c[(e+1)%3];if(d[a]<0)poly[n++]=g.v[a];if((d[a]<0)!=(d[b]<0))poly[n++]=cut(g.v[a],g.v[b],d[a],d[b]);}
            for(int e=2;e<n;e++){Vert a=poly[0],b=poly[e-1],w=poly[e];if(dot(cross(b.p-a.p,w.p-a.p),a.n)<0)std::swap(b,w);emit(s,a,b,w,paint);}
        }
    }
}
// Race number on each side of the spine, upright when seen from the side. Below the spine its height is
// NARC parts skin length to 1-NARC parts drop, which keeps the crown from stretching it when seen from behind.
static constexpr float NH=.200f,NX=-3.060f,NTOP=.900f,NARC=.70f;
static void buildNumber(Scene& s,const Mats& m){
    const float H=NH,W=bh::numberWidth(bh::TALL)*H,XC=NX,STEP=.0024f;
    const int A=int(W/STEP)+3,B=int(H/STEP)+3;
    for(int side:{1,-1}){
        Grid g;g.nu=A+1;g.nv=B+1;g.v.resize(size_t(A+1)*(B+1));vector<float> d(g.v.size());vector<char> low(g.v.size());
        for(int i=0;i<=A;i++){
            float x=XC+W*.5f+STEP-i*(W+2*STEP)/A,u=coverU(x);V top=coverPoint(u,0,1),foot=coverPoint(u,.75f,side)+coverNormal(u,.75f,side)*.0003f;
            float lift=std::min(.0204f,std::max(.0004f,finTop(x)-top.z-.002f));V wall{x,side*.0036f,top.z+lift},knee{x,side*.0060f,top.z+.0006f};
            vector<V> line;for(int k=0;k<=24;k++){float t=1-k/24.f,r=1-t;line.push_back(foot*(r*r)+knee*(2*r*t)+wall*(t*t));}const int join=int(line.size())-1;
            for(int k=1;k<=300;k++)line.push_back(coverPoint(u,.75f+k*.025f,side));
            // Distance down the skin, part drop in height and part length along the surface.
            vector<float> run(line.size(),0.f);for(size_t k=1;k<line.size();k++)run[k]=run[k-1]+lerp(std::max(1e-6f,line[k-1].z-line[k].z),len(line[k]-line[k-1]),NARC);
            const float head=NTOP+STEP;
            for(int j=0;j<=B;j++){
                float t=j*(H+2*STEP)/B,z=head-t;size_t q=size_t(i)*g.nv+j;V p;
                if(z>=wall.z)p={x,side*.0036f,z};
                else{float a=wall.z-z;size_t k=size_t(std::upper_bound(run.begin(),run.end(),a)-run.begin());k=std::clamp<size_t>(k,1,line.size()-1);p=mix(line[k-1],line[k],sat((a-run[k-1])/std::max(1e-7f,run[k]-run[k-1])));low[q]=int(k)>join;}
                float along=(side>0?i*(W+2*STEP)/A-STEP:W+STEP-i*(W+2*STEP)/A);
                g.v[q].p=p;g.v[q].uv={along/H,1-(t-STEP)/H};d[q]=bh::number(bh::TALL,along/H,1-(t-STEP)/H);
            }
        }
        raised(s,g,d,low,side,m.numFin,m.numCover);
    }
}
// Nose number in the same solid red, laid over the red of the map, which the metallic silver base washes out at low angles.
static void buildNoseNumber(Scene& s,const Mats& m){
    const float H=.106f,W=bh::numberWidth(bh::WIDE)*H,STEP=.0016f;const int A=int(H/STEP)+3,B=int(W/STEP)+3;
    Grid g;g.nu=A+1;g.nv=B+1;g.v.resize(size_t(A+1)*(B+1));vector<float> d(g.v.size());vector<char> low(g.v.size(),1);
    for(int i=0;i<=A;i++){
        float t=H+STEP-i*(H+2*STEP)/A,x=-.147f-t/1.02f;Section q=tubSection(x);
        for(int j=0;j<=B;j++){
            float a=-W*.5f-STEP+j*(W+2*STEP)/B;V p=along(q,std::abs(a)/q.s.back());if(a<0)p.y=-p.y;
            size_t k=size_t(i)*g.nv+j;g.v[k].p=p;g.v[k].uv={(a+W*.5f)/H,t/H};d[k]=bh::number(bh::WIDE,(a+W*.5f)/H,t/H);
        }
    }
    raised(s,g,d,low,0,m.numCover,m.numCover); // rows run rearward to forward, so the normals already face up
}
// Large sidepod lettering in plain white paint over the outlined letters of the map, so it stays white in dark surroundings.
static void buildLettering(Scene& s,const Mats& m){
    const Mark k("PETRONAS_I",-2.085f,.462f,.0980f,WHITE);const float STEP=.0020f,W=k.wide*k.h+.004f,H=k.h+.004f;
    const int A=int(W/STEP)+1,B=int(H/STEP)+1;
    for(int side:{1,-1}){
        Grid g;g.nu=A+1;g.nv=B+1;g.v.resize(size_t(A+1)*(B+1));vector<float> d(g.v.size());vector<char> low(g.v.size(),1);
        for(int i=0;i<=A;i++){
            // Columns follow the net, as the map does; the station of a column is read at the widest point. The outer skin starts behind the inlet lip.
            float x=k.x+W*.5f-i*W/A,lo=4.4f,hi=float(coverNet().nu-1);for(int n=0;n<32;n++){float c=(lo+hi)*.5f;(coverNet().eval(c,11).x>x?lo:hi)=c;}float u=(lo+hi)*.5f;
            vector<V> line;vector<float> run;for(int n=0;n<=400;n++){line.push_back(coverPoint(u,7.f+n*.02f,side));run.push_back(n?run.back()+len(line[n]-line[n-1]):0);}
            int c=75;while(c<400&&line[c].z>k.z)c++;float base=lerp(run[c-1],run[c],sat((line[c-1].z-k.z)/std::max(1e-6f,line[c-1].z-line[c].z)));
            for(int j=0;j<=B;j++){
                float t=H*.5f-j*H/B,a=base-t;size_t e=size_t(std::upper_bound(run.begin(),run.end(),a)-run.begin());e=std::clamp<size_t>(e,1,line.size()-1);
                V p=mix(line[e-1],line[e],sat((a-run[e-1])/std::max(1e-7f,run[e]-run[e-1])));float w=-side*(p.x-k.x),q=0;
                for(int y=-2;y<=2;y++)for(int z=-2;z<=2;z++)q+=k.ink.at((w+y*.0006f)/k.h+k.wide*.5f,(t+z*.0006f)/k.h+.5f);
                size_t o=size_t(i)*g.nv+j;g.v[o].p=p;g.v[o].uv={w/k.h,t/k.h};d[o]=x>coverNet().eval(4.4f,11).x?1.f:.5f-q/25; // nothing ahead of the lip
            }
        }
        raised(s,g,d,low,side,m.letter,m.letter);
    }
}
static void fastener(Scene& s,const Mats& m,V p,V n,float r){
    V a=unit(cross(n,V{1,0,0})),b=cross(n,a);p+=n*.0003f;const int N=20;
    for(int i=0;i<N;i++){
        float f=TAU*i/N,g=TAU*(i+1)/N;V d0=a*std::cos(f)+b*std::sin(f),d1=a*std::cos(g)+b*std::sin(g);
        s.smooth({p+n*.0005f,n,{}},{p+d0*r*.82f+n*.0004f,n,{}},{p+d1*r*.82f+n*.0004f,n,{}},m.bolt);
        Vert x{p+d0*r*.82f+n*.0004f,unit(n+d0),{}},y{p+d1*r*.82f+n*.0004f,unit(n+d1),{}},z{p+d1*r-n*.0004f,unit(n+d1*2),{}},w{p+d0*r-n*.0004f,unit(n+d0*2),{}};
        s.smooth(x,y,z,m.dark);s.smooth(x,z,w,m.dark);
    }
    s.obox(p+n*.0006f,a*r*.55f,b*r*.10f,n*.0002f,m.dark);
}
static void buildFasteners(Scene& s,const Mats& m){
    auto tub=[&](float x,float t){
        V p=tubPoint(x,t),a=tubPoint(x-.004f,t)-tubPoint(x+.004f,t),b=tubPoint(x,t+.004f)-tubPoint(x,t-.004f),n=unit(cross(a,b));
        V c{x,0,(tubTop(x)+tubLow(x))*.5f};if(dot(n,p-c)<0)n=-n;fastener(s,m,p,n,.0052f);
    };
    for(int side:{1,-1}){
        for(float t:{.16f,.44f,.62f,.80f}){tub(.063f,t*side);tub(.027f,t*side);}
        float u=coverU(-3.040f);
        for(float v:{3.2f,5.2f,8.8f,10.2f,11.6f,13.2f,15.0f})fastener(s,m,coverPoint(u,v,side),coverNormal(u,v,side),.0055f);
        for(float x:{-2.10f,-2.24f,-2.38f,-2.52f,-2.66f,-2.80f,-2.94f,-3.08f,-3.22f,-3.36f,-3.50f,-3.64f}){float q=coverU(x);fastener(s,m,coverPoint(q,8.36f,side),coverNormal(q,8.36f,side),.0044f);}
    }
}
static void buildInlets(Scene& s,const Mats& m){
    // Cooler face and a swept divider inside each sidepod duct.
    for(int side:{1,-1}){
        s.obox({-1.955f,side*.515f,.445f},{.004f,0,0},{0,.165f,0},{0,0,.125f},m.dark);
        for(int i=0;i<29;i++){float z=.332f+i*.0080f;s.obox({-1.944f,side*.515f,z},{.004f,0,0},{0,.160f,0},{0,0,.0011f},m.core);}
        for(int i=0;i<11;i++)s.obox({-1.941f,side*(.36f+i*.031f),.445f},{.004f,0,0},{0,.0016f,0},{0,0,.116f},m.core);
        const int A=22,B=14;Grid g[2];
        for(int q=0;q<2;q++){
            g[q].nu=A+1;g[q].nv=B+1;g[q].v.resize((A+1)*(B+1));
            for(int i=0;i<=A;i++)for(int j=0;j<=B;j++){
                float a=i/float(A),b=j/float(B),t=.0045f*std::sqrt(std::max(0.f,1-std::pow(1-a*.98f,6.f)))*(1-.45f*a);
                g[q].at(i,j)={{lerp(-1.665f,-1.905f,a)-.30f*b*.34f*(1-a),side*lerp(.345f,.725f,b),.475f+.012f*std::sin(PI*b)-.012f*a+(q?-t:t)},{},{a,b}};
            }
            normals(g[q],{});orient(g[q],g[q].at(A/2,B/2).n.z*(q?-1:1)<0);mesh(s,g[q],[&](int,int){return m.carbon;});
        }
    }
}
static void buildTail(Scene& s,const Mats& m){
    // Main exhaust: outer wall, rolled lip and inner bore turned about its axis.
    auto turned=[&](V a,V d,const vector<std::array<float,2>>& prof,std::function<int(int)> mat,int N){
        d=unit(d);V u=unit(cross(d,V{0,0,1})),v=cross(d,u);Grid g;g.nu=int(prof.size());g.nv=N+1;g.v.resize(size_t(g.nu)*(N+1));
        for(int i=0;i<g.nu;i++)for(int j=0;j<=N;j++){float t=TAU*j/N;g.at(i,j)={a+d*prof[i][0]+(u*std::cos(t)+v*std::sin(t))*prof[i][1],{},{j/float(N),prof[i][0]*4}};}
        normals(g,{});for(int i=0;i<g.nu;i++)g.at(i,N).n=g.at(i,0).n=unit(g.at(i,0).n+g.at(i,N).n);
        orient(g,dot(g.at(0,0).n,u)<0);mesh(s,g,[&](int i,int){return mat(i);});
    };
    vector<std::array<float,2>> pipe;
    for(int i=0;i<=20;i++)pipe.push_back({.30f*i/20,.060f+.006f*ss(0,.30f,.30f*i/20)});
    for(int i=1;i<8;i++){float a=PI*i/8;pipe.push_back({.30f+.0014f*std::sin(a),.0660f-.0012f*(1-std::cos(a))});}
    for(int i=0;i<=20;i++)pipe.push_back({.30f-.29f*i/20,.0636f-.006f*i/20});
    turned({-3.785f,0,.488f},{-1,0,.04f},pipe,[&](int i){return i<13?m.exhaust:i<28?m.heat:m.dark;},72);
    s.cyl({-3.80f,0,.489f},{-3.81f,0,.489f},.0585f,m.dark,48);
    for(int side:{1,-1}){
        vector<std::array<float,2>> w;for(int i=0;i<=12;i++)w.push_back({.26f*i/12,.0195f});for(int i=1;i<6;i++){float a=PI*i/6;w.push_back({.26f+.001f*std::sin(a),.0195f-.0009f*(1-std::cos(a))});}for(int i=0;i<=12;i++)w.push_back({.26f-.25f*i/12,.0177f});
        turned({-3.80f,side*.052f,.408f},{-1,side*-.03f,.05f},w,[&](int i){return i<16?m.heat:m.dark;},40);
    }
    // Dark closing panel inside the cover exit.
    s.obox({-3.93f,0,.41f},{.003f,0,0},{0,.120f,0},{0,0,.075f},m.dark);
    // Rear impact structure: tapered superellipse with a closed rounded end.
    const int A=70,B=96;Grid g;g.nu=A+1;g.nv=B+1;g.v.resize(size_t(A+1)*(B+1));
    for(int i=0;i<=A;i++)for(int j=0;j<=B;j++){
        float a=i/float(A),x=lerp(-3.70f,-4.42f,a),q=sat((-4.385f-x)/.035f),cap=std::pow(std::max(0.f,1-std::pow(q,2.4f)),1/2.4f),t=TAU*j/B;
        float hw=lerp(.092f,.054f,ss(0,1,a))*cap,hh=lerp(.062f,.046f,a)*cap,zc=lerp(.338f,.352f,a)+(LAMP_Z-.352f)*ss(.25f,1,a),c=std::cos(t),d=std::sin(t);
        g.at(i,j)={{x,hw*std::copysign(std::pow(std::abs(c),.56f),c),zc+hh*std::copysign(std::pow(std::abs(d),.56f),d)},{},{a*3,j/float(B)}};
    }
    normals(g,{});for(int i=0;i<=A;i++)g.at(i,0).n=g.at(i,B).n=unit(g.at(i,0).n+g.at(i,B).n);
    orient(g,g.at(A/2,B/4).n.z<0);mesh(s,g,[&](int,int){return m.carbon;});
    // Rear light, the car's only lamp: one housing, one lens window and a 3x5 LED array on the centreline.
    s.box({LAMP_X+.0110f,0,LAMP_Z},{.0105f,.047f,.033f},m.gloss,.004f);
    s.box({LAMP_X+.0020f,0,LAMP_Z},{.0020f,.0400f,.0275f},m.lamp,.0012f);
    for(int r=0;r<5;r++)for(int c=0;c<3;c++)s.sphere({LAMP_X+.0004f,(c-1)*.026f,LAMP_Z+(r-2)*.0112f},{.0016f,.0095f,.0042f},m.rain,18,10);
}
float tubTopAt(float x,float y);
static void buildInstruments(Scene& s,const Mats& m){
    // Roll-hoop camera pod, neutral dark. Its front face is x=-2.336 plus the cabin offset.
    auto bar=[&](V c,float hx,float hy,float hz,int mat){ // streamlined spanwise pod, closed ends
        const int A=72,B=40;Grid g;g.nu=A+1;g.nv=B+1;g.v.resize(size_t(A+1)*(B+1));
        for(int i=0;i<=A;i++)for(int j=0;j<=B;j++){
            float t=TAU*i/A,b=j/float(B)*2-1,e=std::pow(std::max(0.f,1-std::pow(std::abs(b),5.f)),1/5.f),q=std::cos(t),r=std::sin(t);
            float x=q>0?hx*.42f*std::pow(q,.62f):hx*1.58f*q,z=hz*std::copysign(std::pow(std::abs(r),q>0?.62f:1.05f),r);
            g.at(i,j)={{c.x+x*lerp(.55f,1,e),c.y+hy*b,c.z+z*e},{},{i/float(A),j/float(B)}};
        }
        normals(g,{});for(int j=0;j<=B;j++)g.at(0,j).n=g.at(A,j).n=unit(g.at(0,j).n+g.at(A,j).n);
        orient(g,dot(g.at(A/4,B/2).n,V{0,0,1})<0);mesh(s,g,[&](int,int){return mat;});
    };
    const float px=ck(-2.362f),pz=1.100f;
    bar({px,0,pz},.056f,.150f,.0200f,m.tcam);
    bar({px-.012f,0,pz-.056f},.030f,.0115f,.044f,m.tcam);
    for(float y:{-.045f,.045f}){s.cyl({px+.021f,y,pz},{px+.0268f,y,pz},.0135f,m.gloss,40);s.sphere({px+.0258f,y,pz},{.0016f,.0105f,.0105f},m.lens,36,18);}
    for(int side:{1,-1}){
        // Nose camera wings: short silver aerofoils standing off the flank just ahead of the axle.
        const float x=.300f,z=.392f,y=tubPoint(x,.55f).y;
        bar({x,side*(y+.058f),z},.046f,.064f,.0125f,m.silver);
        s.sphere({x+.0185f,side*(y+.092f),z},{.0030f,.0085f,.0085f},m.lens,28,14);
    }
    // Vanity panel latches: flush red quarter-turns with a machined slot.
    for(int side:{1,-1}){
        const float x=-.286f,y=side*.036f;Section q=tubSection(x);float t=0;for(int i=1;i<=NS;i++)if(q.p[i].y>=.036f){t=q.s[i]/q.s.back();break;}
        V p=tubPoint(x,t*side),n=unit(cross(tubPoint(x+.004f,t*side)-tubPoint(x-.004f,t*side),tubPoint(x,t*side+.004f)-tubPoint(x,t*side-.004f)));if(n.z<0)n=-n;(void)y;
        V a=unit(cross(V{0,1,0},n)),b=cross(n,a);const int N=40;
        for(int i=0;i<N;i++){float f=TAU*i/N,h=TAU*(i+1)/N;V d0=a*std::cos(f)+b*std::sin(f),d1=a*std::cos(h)+b*std::sin(h);const float r=.0095f;
            s.smooth({p+n*.0013f,n,{}},{p+d0*r*.88f+n*.0012f,n,{}},{p+d1*r*.88f+n*.0012f,n,{}},m.red);
            Vert v0{p+d0*r*.88f+n*.0012f,unit(n+d0),{}},v1{p+d1*r*.88f+n*.0012f,unit(n+d1),{}},v2{p+d1*r-n*.0003f,unit(n+d1*2),{}},v3{p+d0*r-n*.0003f,unit(n+d0*2),{}};
            s.smooth(v0,v1,v2,m.red);s.smooth(v0,v2,v3,m.red);}
        s.obox(p+n*.0015f,b*.0052f,a*.0010f,n*.0003f,m.dark);
    }
    // Tall swept antenna blade above the axle.
    {
        const int A=40,B=26;Grid g[2];const float x0=.018f,zb=tubTop(station(-.02f))-.004f;
        for(int q=0;q<2;q++){
            g[q].nu=A+1;g[q].nv=B+1;g[q].v.resize(size_t(A+1)*(B+1));
            for(int i=0;i<=A;i++)for(int j=0;j<=B;j++){
                float a=i/float(A),f=j/float(B),c=lerp(.088f,.030f,std::pow(f,.82f)),lead=x0-.062f*f,w=(.0052f-.0024f*f)*std::pow(std::max(0.f,std::sin(PI*std::pow(a,.62f))),.6f)*std::sqrt(std::max(0.f,1-std::pow(f,16.f)));
                g[q].at(i,j)={{lead-c*a,(q?-1:1)*w,zb+.236f*f-.030f*a*(1-f)},{},{a,f}};
            }
            normals(g[q],{});orient(g[q],g[q].at(A/2,B/3).n.y*(q?-1:1)<0);mesh(s,g[q],[&](int,int){return m.ink;});
        }
        // Slim whip on the centreline behind the vanity panel, with a moulded tip.
        const float wx=-.430f,wy=.006f,wz=tubTopAt(wx,wy);
        s.cyl({wx,wy,wz-.002f},{wx-.010f,wy,wz+.300f},.0011f,m.rubber,14);
        s.cyl({wx-.0092f,wy,wz+.276f},{wx-.0102f,wy,wz+.305f},.0023f,m.rubber,18);
        s.cyl({wx,wy,wz-.002f},{wx-.0005f,wy,wz+.010f},.0042f,m.bolt,20);
    }
    // Positioning puck on the crown.
    const float X=-.352f,z=tubTop(station(X));
    for(int i=0;i<48;i++){float a=TAU*i/48,b=TAU*(i+1)/48;const float R=.024f;
        for(int k=0;k<8;k++){float p=PI*.5f*k/8,q=PI*.5f*(k+1)/8;auto f=[&](float t,float e){V n{std::cos(t)*std::cos(e),std::sin(t)*std::cos(e),std::sin(e)};return Vert{{X+R*n.x,R*n.y,z-.001f+.0075f*n.z},unit(V{n.x,n.y,n.z*3.2f}),{}};};
            s.smooth(f(a,p),f(b,p),f(b,q),m.rubber);s.smooth(f(a,p),f(b,q),f(a,q),m.rubber);}}
}
// Capped upright vane on each shoulder of the monocoque, just ahead of the mirror mounts. Its position comes from the onboard view of
// the clip: the right one shows beside the mirror arm, and only the leading edge of the left one clears the halo. The foot is behind
// the mirror mounts there, so the lowest 90 mm are inferred, as is the vane standing fore and aft.
static void buildShoulderVanes(Scene& s,const Mats& m){
    const float Y=.315f,NOSE=-.994f,TAIL=-1.0785f;
    auto crest=[&](float x){return .7153f+(NOSE-x)*.243f;};
    auto skin=[&](float x){Section q=tubSection(x);int k=1;while(k<NS&&q.p[k].y<Y)k++;return lerp(q.p[k-1].z,q.p[k].z,sat((Y-q.p[k-1].y)/std::max(1e-6f,q.p[k].y-q.p[k-1].y)));};
    auto taper=[](float u){return 10*(.2969f*std::sqrt(u)-.1260f*u-.3516f*u*u+.2843f*u*u*u-.1036f*u*u*u*u);}; // 1 at its widest, 0 at both ends
    for(int side:{1,-1}){
        {   // vane: rounded leading edge, thin trailing edge, foot sunk into the skin
            const int A=36,J=48;Grid g;g.nu=A+1;g.nv=J+1;g.v.resize(size_t(A+1)*(J+1));
            for(int j=0;j<=J;j++){
                float t=TAU*j/J,a=.5f-.5f*std::cos(t),w=.0026f*std::pow(std::abs(std::sin(t)),.8f)*(t>PI?-1.f:1.f)*(1-.45f*a),foot=skin(lerp(-1.028f,-1.067f,a))-.006f;
                for(int i=0;i<=A;i++){float f=i/float(A),x=lerp(lerp(-1.028f,-1.024f,f),lerp(-1.067f,-1.0825f,ss(.680f,.722f,lerp(.575f,.735f,f))),a); // stays ahead of the mirror brace in cockpit.cpp
                    g.at(i,j)={{x,side*Y+w,lerp(foot,crest(x),f)},{},{a,f}};}
            }
            normals(g,{});for(int i=0;i<=A;i++){V n=unit(g.at(i,0).n+g.at(i,J).n);g.at(i,0).n=g.at(i,J).n=n;}
            orient(g,g.at(A/2,J/4).n.y<0);mesh(s,g,[&](int,int){return m.silver;});
        }
        {   // cap: flat teardrop, blunt end forward
            const int A=48,J=40;Grid g;g.nu=A+1;g.nv=J+1;g.v.resize(size_t(A+1)*(J+1));
            for(int i=0;i<=A;i++){
                float c=.5f-.5f*std::cos(PI*i/A),u=c*c*.35f+c*.65f,x=lerp(NOSE,TAIL,u),k=std::max(0.f,taper(u));
                for(int j=0;j<=J;j++){float t=TAU*j/J;g.at(i,j)={{x,side*Y+.0150f*k*std::cos(t),crest(x)+.0021f*std::sqrt(k)*std::sin(t)},{},{u,j/float(J)}};}
            }
            normals(g,{});for(int i=0;i<=A;i++){V n=unit(g.at(i,0).n+g.at(i,J).n);g.at(i,0).n=g.at(i,J).n=n;}
            orient(g,g.at(A/2,J/4).n.z<0);mesh(s,g,[&](int,int){return m.silver;});
        }
    }
}
// Pointed tips have no slope to take a normal from. Such a corner gets its face normal, on the side its valid neighbours face.
static void repairNormals(Scene& s){
    auto good=[](V n){return std::abs(len(n)-1)<=.01f;};
    for(auto&t:s.tris){
        if(good(t.a.n)&&good(t.b.n)&&good(t.c.n))continue;
        V f=cross(t.b.p-t.a.p,t.c.p-t.a.p),o{};if(!(len(f)>1e-15f))continue;
        for(Vert*v:{&t.a,&t.b,&t.c})if(good(v->n))o+=v->n;
        f=unit(f);if(dot(f,o)<0)f=-f;
        for(Vert*v:{&t.a,&t.b,&t.c})if(!good(v->n))v->n=f;
    }
}
static Scene build(){
    // Maps are written only by analysis/bh_body_bake.cpp, never as a side effect of building the car.
    for(const char* f:{TUBMAP,COVERMAP,AIRMAP})if(!present(f))std::fprintf(stderr,"[body] %s is missing, run bh_body_bake\n",f);
    Scene s;Mats m=materials(s);
    buildTub(s,m);buildCover(s,m);buildAirbox(s,m);buildFin(s,m);buildNumber(s,m);buildNoseNumber(s,m);buildLettering(s,m);buildShoulderVanes(s,m);buildFasteners(s,m);
    buildInlets(s,m);buildTail(s,m);buildInstruments(s,m);
    repairNormals(s);
    return s;
}
// Widest y of the monocoque skin at a given station and height, for parts that attach to it.
float tubHalfAt(float x,float z){
    Section q=tubSection(x);float best=0;
    for(size_t i=1;i<q.p.size();i++){float a=q.p[i-1].z,b=q.p[i].z;if((a-z)*(b-z)<=0&&std::abs(a-b)>1e-9f)best=std::max(best,lerp(q.p[i-1].y,q.p[i].y,(z-a)/(b-a)));}
    return best;
}
float tubTopAt(float x,float y){
    Section q=tubSection(x);
    for(size_t i=1;i<q.p.size();i++)if(q.p[i].y>=std::abs(y)&&q.p[i].y>q.p[i-1].y)return lerp(q.p[i-1].z,q.p[i].z,(std::abs(y)-q.p[i-1].y)/(q.p[i].y-q.p[i-1].y));
    return -1;
}
float tubLowAt(float x){return tubPoint(x,1).z;}
float coverSpine(float x){return coverPoint(coverU(x),0,1).z;}
float coverHalfAt(float x,float z){
    float u=coverU(x),best=0;V a=coverPoint(u,0,1);
    for(int i=1;i<=720;i++){V b=coverPoint(u,i/40.f,1);if((a.z-z)*(b.z-z)<=0&&std::abs(a.z-b.z)>1e-9f)best=std::max(best,lerp(a.y,b.y,(z-a.z)/(b.z-a.z)));a=b;}
    return best;
}
} // namespace vehicle

void body(Scene& s,const Pose&){
    // The bodywork is rigid, so it is lofted once and then instanced into each frame's scene.
    static const Scene part=vehicle::build();
    int base=int(s.mats.size());
    for(Mat m:part.mats){if(m.tex>=0)m.tex=s.texture(part.textures[m.tex]);s.mats.push_back(m);}
    s.tris.reserve(s.tris.size()+part.tris.size());
    for(Tri t:part.tris){t.mat+=base;s.tris.push_back(t);}
}
