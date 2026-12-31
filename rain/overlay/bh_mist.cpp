// Tyre spray as a volume. Every plume node is a real release: the pose of that wheel when it passed, then drag, lift and spread.
// Eddies are carried by the released air, so they stay with it in the world and never change at random between frames.
// Release speed, drag, spread, water load and droplet scattering are authored to look right; none of them is measured.
// The view volume is integrated front to back, and each pixel reads it at its own depth. That is what cuts the spray at halo and cars.
#include "bh_mist.h"
#include "bh_motion.h"
#include "bh_track.h"
#include "bh_light.h"
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <stdexcept>
#include <thread>
#include <vector>

namespace bh{
namespace{
constexpr float WHEELBASE=3.70f,HALF_TRACK=.80f,TAU_=6.2831853f;
constexpr int CELL=4;                       // pixels per column at 1920 wide; scaled with the picture
constexpr int SLICES=92;                    // depth steps, evenly spaced in log depth
constexpr float NEAR_=1.1f,FAR_=130.f;
constexpr float CEILING=6.5f;               // no spray above this height

float smooth(float a,float b,float x){x=std::clamp((x-a)/(b-a),0.f,1.f);return x*x*(3-2*x);}

// ---- tiling gradient noise, with copies averaged along x: that is both the shutter streak and the depth filter ----
constexpr int N=64,LAT=8,PER=N/LAT,LEVELS=6;     // PER cells per feature; small enough to stay in cache
constexpr int WIDTH[LEVELS]={1,3,7,15,31,61};
struct Noise{
    std::vector<int16_t> v;                 // [z][y][x][level], 1 = 12000
    Noise():v(size_t(N)*N*N*LEVELS){
        std::vector<V> g(LAT*LAT*LAT);unsigned s=0x5bd1e995u;
        auto next=[&]{s^=s<<13;s^=s>>17;s^=s<<5;return s*(1.f/4294967296.f);};
        for(V& e:g){const float z=2*next()-1,a=TAU_*next(),r=std::sqrt(std::max(0.f,1-z*z));e={r*std::cos(a),r*std::sin(a),z};}
        auto fade=[](float x){return x*x*x*(x*(x*6-15)+10);};
        std::vector<float> line(N);
        for(int z=0;z<N;z++)for(int y=0;y<N;y++){
            for(int x=0;x<N;x++){
                const int i=x/PER,j=y/PER,k=z/PER;const float a=(x%PER+.5f)/PER,b=(y%PER+.5f)/PER,c=(z%PER+.5f)/PER;
                float sum=0;
                for(int q=0;q<8;q++){
                    const int dx=q&1,dy=q>>1&1,dz=q>>2;const V& e=g[((k+dz)%LAT*LAT+(j+dy)%LAT)*LAT+(i+dx)%LAT];
                    const float w=(dx?fade(a):1-fade(a))*(dy?fade(b):1-fade(b))*(dz?fade(c):1-fade(c));
                    sum+=w*(e.x*(a-dx)+e.y*(b-dy)+e.z*(c-dz));
                }
                line[x]=sum*2.4f;           // about +-1
            }
            for(int l=0;l<LEVELS;l++){
                const int h=WIDTH[l]/2;double sum=0;for(int i=-h;i<=h;i++)sum+=line[(i+N*2)%N];
                for(int x=0;x<N;x++){v[((size_t(z)*N+y)*N+x)*LEVELS+l]=int16_t(std::lround(std::clamp(sum/WIDTH[l],-2.6,2.6)*12000));sum+=line[(x+h+1)%N]-line[(x-h+N*2)%N];}
            }
        }
    }
    static float level(float cells){        // fractional copy whose average is this many cells long
        if(cells<=1)return 0;
        for(int l=1;l<LEVELS;l++)if(cells<=WIDTH[l])return l-1+(cells-WIDTH[l-1])/float(WIDTH[l]-WIDTH[l-1]);
        return LEVELS-1.001f;
    }
    float at(float x,float y,float z,float lev)const{
        auto low=[](float f){const int i=int(f);return i-(f<float(i));};
        const int ix=low(x),iy=low(y),iz=low(z),l=int(lev);const float a=x-ix,b=y-iy,c=z-iz,m=lev-l;
        const int x0=(ix&(N-1))*LEVELS+l,x1=((ix+1)&(N-1))*LEVELS+l,y0=iy&(N-1),y1=(iy+1)&(N-1),z0=iz&(N-1),z1=(iz+1)&(N-1);
        const float a1=a/12000,a0=(1-a)/12000;
        auto row=[&](int yy,int zz){
            const int16_t*r=&v[size_t((zz*N+yy)*N)*LEVELS],*p=r+x0,*q=r+x1;
            return (p[0]+(p[1]-p[0])*m)*a0+(q[0]+(q[1]-q[0])*m)*a1;
        };
        return (row(y0,z0)*(1-b)+row(y1,z0)*b)*(1-c)+(row(y0,z1)*(1-b)+row(y1,z1)*b)*c;
    }
};
const Noise& noise(){static const Noise n;return n;}

// ---- plumes ----
struct Node{float yc,zc,ry,rz,load,x0,age,co,si;};    // centre, half widths, extinction per metre, release x, age, roll
Node mix(const Node& a,const Node& b,float k){
    Node r;const float*p=&a.yc,*q=&b.yc;float*o=&r.yc;for(int i=0;i<9;i++)o[i]=p[i]+(q[i]-p[i])*k;return r;
}
struct Plume{
    static constexpr int COUNT=150;static constexpr float SCALE=14.f;    // index = SCALE*sqrt(metres behind the wheel)
    float wheelX=0,seed=0;std::vector<Node> n;
    bool find(float x,Node& r)const{
        const float d=wheelX-x;if(d<=0)return false;
        const float i=SCALE*std::sqrt(d);const int k=int(i);if(k+1>=int(n.size()))return false;
        r=mix(n[k],n[k+1],i-k);return true;
    }
};
float wave(float x){                         // smooth 1D value noise, about +-1, fixed to the road
    const float f=std::floor(x),a=x-f,k=a*a*(3-2*a);
    auto h=[](int i){unsigned q=unsigned(i)*374761393u+668265263u;q=(q^(q>>13))*1274126177u;q^=q>>16;return q*(2.f/4294967296.f)-1;};
    return h(int(f))*(1-k)+h(int(f)+1)*k;
}
struct Wheel{int car;bool rear;float side,gain;};
Plume plume(const Wheel& w,double t,float wet){
    // Release times are spaced finely near the wheel. Then the nodes are put back on even steps of sqrt(distance).
    struct Shot{float d;Node n;};std::vector<Shot> shots;
    Plume out;out.seed=w.car*3.37f+(w.side>0?17.3f:0)+(w.rear?0:41.9f);
    const auto range=motionRange();constexpr int M=120;const float LIFE=w.rear?1.05f:.38f;     // later than this it is thin haze: left out
    const float back=w.rear?WHEELBASE+.16f:.16f;
    for(int i=0;i<M;i++){
        const float age=LIFE*float(i*i)/((M-1)*(M-1));const double tr=t-age;if(tr<range.first)break;
        const Pose p=pose(w.car,tr);const float c=std::cos(p.yaw),s=std::sin(p.yaw),y=w.side*HALF_TRACK;
        const V at{float(p.pos.x)-back*c-y*s,float(p.pos.y)-back*s+y*c,0};
        if(i==0)out.wheelX=at.x;
        // The film leaves the tyre well below car speed and drag stops it in a few metres.
        const float speed=p.speed,drift=.24f*speed*.16f*(1-std::exp(-age/.16f)),x=at.x+drift*c,run=speed*age;
        const float d=out.wheelX-x;if(!shots.empty()&&d<=shots.back().d+1e-4f)break;       // only while x falls: the straights
        Node n;const float grow=1-std::exp(-run/17.f),late=std::sqrt(run);
        const float lift=(w.rear?1.85f:.62f)*(.55f+.45f*wet);
        n.ry=(w.rear?.23f:.19f)+(w.rear?.235f:.155f)*late;n.rz=.20f+(w.rear?.205f:.105f)*late*(.6f+.4f*wet);
        n.ry=std::min(n.ry,2.6f);n.rz=std::min(n.rz,2.0f);
        // Rear fans open outwards at first; further back the upwash draws them in again. Front spray is pushed outside the car.
        const float open=w.rear?.62f*(1-std::exp(-run/6.f))-.35f*smooth(16,60,run):.95f*(1-std::exp(-run/7.f));
        n.yc=at.y+drift*s+w.side*open+.35f*age;
        n.zc=ground(x,n.yc)+.20f+lift*grow-.28f*std::max(0.f,age-.7f);
        // Water is conserved as the fan spreads, less what falls out; wetter patches of road give thicker puffs.
        const float thin=std::pow(.23f*.20f/(n.ry*n.rz),.98f),patch=1+.20f*wave(at.x/17.f+out.seed)+.10f*wave(at.x/7.f+out.seed*2);
        n.load=w.gain*wet*1.95f*thin*patch*std::exp(-age/.62f)*smooth(-.05f,.75f,run)*(1-smooth(.45f*LIFE,.96f*LIFE,age))*(active(w.car,tr)?1:0);
        n.x0=at.x;n.age=age;const float roll=w.side*(w.rear?1.9f:-1.2f)*(1-std::exp(-age/.42f));n.co=std::cos(roll);n.si=std::sin(roll);
        shots.push_back({d,n});
    }
    if(shots.size()<2)return out;
    size_t j=0;
    for(int i=0;i<Plume::COUNT;i++){
        const float d=float(i)*i/(Plume::SCALE*Plume::SCALE);while(j+2<shots.size()&&shots[j+1].d<d)j++;
        if(d>shots.back().d)break;
        out.n.push_back(mix(shots[j].n,shots[j+1].n,std::clamp((d-shots[j].d)/(shots[j+1].d-shots[j].d),0.f,1.f)));
    }
    return out;
}

// ---- eye: the same rays as optix_device.cu ----
struct Eye{
    V o,r,u,f;float tanHalf,aspect,k1,k2;
    Eye(const Camera& c,const Xform& m,float asp):tanHalf(std::tan(c.vfov*.5f)),aspect(asp),k1(c.k1),k2(c.k2){
        auto at=[&](V p,float w){V q;for(int i=0;i<3;i++)q[i]=float(m.m[4*i]*p.x+m.m[4*i+1]*p.y+m.m[4*i+2]*p.z+m.m[4*i+3]*w);return q;};
        const V e=c.moving?(c.eye+c.eyeClose)*.5f:c.eye,g=c.moving?(c.target+c.targetClose)*.5f:c.target;
        o=at(e,1);f=unit(at(g-e,0));r=unit(cross(f,at(c.up,0)));u=cross(r,f);
    }
    V ray(float sx,float sy)const{           // sx, sy in 0..1 of the picture
        float x=(sx*2-1)*aspect,y=1-sy*2;const float rd=std::sqrt(x*x+y*y);
        if(rd>1e-6f&&(k1!=0||k2!=0)){
            float s=rd;for(int i=0;i<6;i++){const float q=s*s;s=std::max(0.f,s-(s*(1+q*(k1+q*k2))-rd)/std::max(1+q*(3*k1+q*5*k2),.05f));}
            x*=s/rd;y*=s/rd;
        }
        return unit(r*(x*tanHalf)+u*(y*tanHalf)+f);
    }
};

// ---- floodlights: whole lamp heads, inverse square, the renderer's beam averaged over each head's spread of aims ----
struct Head{V p;V aim[3];float power;};
std::vector<Head> heads(V eye){
    std::vector<Head> r;
    auto add=[&](V p,float power,float y,float reach){
        if(std::abs(p.x-eye.x)>330)return;
        Head h;h.p=p;h.power=power*(1-smooth(240,330,std::abs(p.x-eye.x)));
        for(int i=0;i<3;i++){const float x=p.x+reach*(i-1);h.aim[i]=unit(V{x,y,ground(x,y)}-p);}
        r.push_back(h);
    };
    constexpr float LAMP=LAMP_RADIANCE*4*LAMP_HALF*LAMP_HALF;
    for(const Mast& m:masts()){const float g=ground(m.x,m.y);add({m.x,m.y,g+m.head},LAMP*m.gain*(m.rows*m.cols+m.extra),m.y>0?-4.f:-5.f,20);}
    for(const RoofArm& a:roofArms())add(a.tip,LAMP*a.gain*1.07f*a.rows*a.cols,-8,11);
    return r;
}
float lobe(float c,float g){const float d=1+g*g-2*g*c;return (1-g*g)/(4*3.14159265f*d*std::sqrt(d));}
float glow(const std::vector<Head>& hs,V p,V ray){   // radiance scattered towards the eye per unit optical depth
    float sum=0;
    for(const Head& h:hs){
        const V d=p-h.p;const float q=dot(d,d),l=std::sqrt(q);const V w=d/l;float beam=0;
        for(const V& a:h.aim){float c=std::max(0.f,dot(w,a));c*=c;c*=c;beam+=c*c;}
        // Drops throw most light forwards; the even part stands for light scattered more than once and off the road.
        const float c=-dot(w,ray),phase=.34f*lobe(c,.80f)+.22f*lobe(c,.30f)+.86f/(4*3.14159265f);
        sum+=h.power*(.065f+1.40f*beam/3)/(q+60)*phase;
    }
    return sum;
}

template<class F> void crew(int jobs,F&& job){
    const char*e=std::getenv("BH_MIST_THREADS");int n=e?std::atoi(e):8;n=std::clamp(n,1,std::min(8,std::max(1,int(std::thread::hardware_concurrency()))));
    std::atomic<int> next{0};auto work=[&]{for(int k;(k=next.fetch_add(1))<jobs;)job(k);};
    std::vector<std::thread> pool;for(int i=1;i<n;i++)pool.emplace_back(work);work();for(auto& p:pool)p.join();
}
}

void mist(Film& film,const Camera& lens,double t,double shutter,float wetness){
    if(!(wetness>0))return;
    const float wet=std::min(wetness,1.f);const int W=film.width,H=film.height;const size_t count=size_t(W)*H;
    if(W<16||H<16||film.hdr.size()!=3*count||film.depth.size()!=count)throw std::runtime_error("bh::mist needs keepHdr");
    if(lens.parent>1)throw std::invalid_argument("bh::mist: the lens rides on car 44 or stands in the world");
    if(!std::isfinite(t)||!(shutter>=0))throw std::invalid_argument("bh::mist: bad time");
    const bool rides=lens.parent==1;const Pose self=pose(44,t);
    const Eye eye(lens,rides?onRoad(self):Xform{},float(W)/H);
    const Noise& tex=noise();

    std::vector<Plume> plumes;
    for(int car:cars()){
        const Pose p=pose(car,t);const float ahead=float(p.pos.x)-eye.o.x;
        if(!active(car,t)||ahead<-1||ahead>330)continue;
        const float far=1-.6f*smooth(45,100,ahead);      // seen end on, a distant wake is one bright spot
        for(float side:{-1.f,1.f}){
            if(car==44&&rides){plumes.push_back(plume({44,false,side,.50f},t,wet));continue;}
            plumes.push_back(plume({car,true,side,far},t,wet));plumes.push_back(plume({car,false,side,.52f*far},t,wet));
        }
    }
    plumes.erase(std::remove_if(plumes.begin(),plumes.end(),[](const Plume& p){return p.n.size()<2;}),plumes.end());
    if(plumes.empty())return;
    // Which plumes can reach each metre of road, with a box around their section: most of the view is clear air.
    struct Span{const Plume* q;float y0,y1,z0,z1;};constexpr int METRES=int(FAR_)+4;const float first=std::floor(eye.o.x)-1;
    std::vector<std::vector<Span>> near(METRES);std::vector<float> roof(METRES,-1e9f);
    for(const Plume& q:plumes)for(int i=0;i<METRES;i++){
        Span b{&q,1e9f,-1e9f,1e9f,-1e9f};float most=0;
        auto cover=[&](const Node& n){b.y0=std::min(b.y0,n.yc-2.35f*n.ry);b.y1=std::max(b.y1,n.yc+2.35f*n.ry);b.z0=std::min(b.z0,n.zc-2.35f*n.rz);b.z1=std::max(b.z1,n.zc+2.35f*n.rz);most=std::max(most,n.load);};
        for(int e=0;e<=8;e++){Node n;if(q.find(std::min(first+i+e/8.f,q.wheelX-1e-3f),n)&&first+i<q.wheelX)cover(n);}
        if(most>1e-4f){near[i].push_back(b);roof[i]=std::max(roof[i],b.z1);}
    }

    // columns of the view volume, one per block of pixels, sampled at the block corners
    const int px=std::max(2,int(std::lround(CELL*W/1920.f))),CW=(W+px-1)/px+1,CH=(H+px-1)/px+1;
    const float logStep=std::log(FAR_/NEAR_)/SLICES,inv=1/logStep;
    std::array<float,SLICES> hush;std::array<float,SLICES+1> edge;for(int k=0;k<=SLICES;k++)edge[k]=NEAR_*std::exp(logStep*k);
    for(int k=0;k<SLICES;k++){const float mid=std::sqrt(edge[k]*edge[k+1]);hush[k]=.22f*smooth(1.1f,2.6f,mid)+.78f*smooth(2.5f,9.f,mid);}
    // deepest pixel around each corner: nothing behind it is needed
    std::vector<float> reach(size_t(CW)*CH,0.f);
    for(int y=0;y<H;y++)for(int x=0;x<W;x++){
        const float d=film.depth[size_t(y)*W+x],q=d>0?d:1e9f;const int i=x/px,j=y/px;
        for(int e=0;e<4;e++){float& r=reach[size_t(j+(e>>1))*CW+i+(e&1)];r=std::max(r,q);}
    }
    // light on a coarse grid
    constexpr int LX=33,LY=19,LZ=22;const std::vector<Head> lamps=heads(eye.o);std::vector<float> lit(LX*LY*LZ);
    crew(LY,[&](int j){for(int i=0;i<LX;i++){const V ray=eye.ray(i/float(LX-1),j/float(LY-1));
        for(int k=0;k<LZ;k++){const float d=NEAR_*std::exp(logStep*SLICES*k/(LZ-1));lit[(j*LX+i)*LZ+k]=glow(lamps,eye.o+ray*d,ray);}}});

    // Eddy sizes. Long averages come from the shutter (the lens overtakes the spray) and from the depth of a slice.
    constexpr int OCT=5;constexpr float SIZE[OCT]={2.6f,1.25f,.62f,.31f,.155f},AMP[OCT]={.50f,.58f,.52f,.39f,.27f};
    constexpr float DRAWN[OCT]={.17f,.17f,.16f,.15f,.13f};      // wake eddies are drawn out along the flow, small ones most
    const float smear=rides?float(self.speed*.90*shutter):float(.1*self.speed*shutter);
    std::array<std::array<float,OCT>,SLICES> level,weight;std::array<float,OCT> perMetre,co,si;
    for(int o=0;o<OCT;o++){perMetre[o]=PER/SIZE[o];co[o]=std::cos(.7f+1.9f*o);si[o]=std::sin(.7f+1.9f*o);}
    for(int k=0;k<SLICES;k++){
        const float mid=std::sqrt(edge[k]*edge[k+1]),span=std::sqrt(smear*smear+std::pow(edge[k+1]-edge[k],2.f)),across=2*eye.tanHalf*mid*px/H;
        for(int o=0;o<OCT;o++){level[k][o]=Noise::level(span*DRAWN[o]*perMetre[o]);weight[k][o]=AMP[o]*(1-smooth(.22f,.5f,across/SIZE[o]));}
    }
    auto extinction=[&](V p,int k,float& shade)->float{
        float sum=0,dark=0;
        const int metre=int(p.x-first);if(metre<0||metre>=METRES||p.z>roof[metre])return 0;
        for(const Span& b0:near[metre]){
            if(p.y<b0.y0||p.y>b0.y1||p.z<b0.z0||p.z>b0.z1)continue;
            const Plume& q=*b0.q;Node n;if(!q.find(p.x,n)||n.load<1e-5f)continue;
            const float dy=p.y-n.yc,dz=p.z-n.zc,a=dy/n.ry,b=dz/n.rz,e=a*a+b*b;if(e>5.5f)continue;
            const float body=std::exp(-.95f*e)*(1-smooth(3.6f,5.5f,e)),root=std::sqrt(body),torn=2.5f*(.40f+.60f*root),base=1.45f*body-1.02f;
            if(base+1.4f*torn<=0||n.load*root<2e-5f)continue;
            // the air's own frame: where it was released, turned with the roll of the wake and stretched as it grows
            const float g=1/(1+.30f*(n.ry-.25f)),y=(dy*n.co-dz*n.si)*g+q.seed*5.1f,z=(dy*n.si+dz*n.co)*g+q.seed*2.3f,x=n.x0;
           
            const float stir=std::min(n.age*1.4f,.55f);
            const float wy=tex.at(x*.45f+7.7f*n.age,y*2.1f+31,z*2.1f,level[k][0]),wz=tex.at(x*.45f+53,y*2.1f,z*2.1f-6.1f*n.age+11,level[k][0]);
            const float Y=y+stir*wy,Z=z+stir*wz;float f=0,low=0,left=0;const float young=std::exp(-n.age/.35f);
            std::array<float,OCT> w;for(int o=0;o<OCT;o++){w[o]=weight[k][o]*(o==0?1.15f-.45f*young:o<3?1.f:.55f+.75f*young);left+=w[o];}
            for(int o=0;o<OCT;o++){
                if(w[o]<.004f)continue;
                if(base+torn*(f+.95f*left)<=0)break;         // nothing the finer eddies add can bring it back
                left-=w[o];
                const float s=perMetre[o];f+=w[o]*tex.at(x*s*DRAWN[o]+o*23.7f,(Y*co[o]-Z*si[o])*s+o*11.3f,(Y*si[o]+Z*co[o])*s,level[k][o]);
                if(o==1)low=f;
            }
            // torn edges: thin parts break up first, the core stays joined
            const float v=base+torn*f,d=n.load*root*(v>0?v*v/(v+.30f):0.f);
            sum+=d;dark+=d*std::exp(-.55f*b)*(1.15f-.55f*std::clamp(low,-1.f,1.f))*std::min(n.rz,1.4f);
        }
        if(sum>0)shade=std::exp(-1.25f*dark);
        return sum;
    };

    constexpr int BAND=8;const int bands=(CH-1+BAND-1)/BAND;
    crew(bands,[&](int band){
        const int j0=band*BAND,j1=std::min(CH-1,j0+BAND);
        std::vector<float> vol(size_t(CW)*2*(SLICES+1)*2);              // two rows of columns; per edge: scattered light, transmission
        auto column=[&](int i,int j){return &vol[(size_t(j&1)*CW+i)*(SLICES+1)*2];};
        auto fill=[&](int j){
            for(int i=0;i<CW;i++){
                float*c=column(i,j);const float sx=float(i*px)/W,sy=float(j*px)/H,far=reach[size_t(j)*CW+i];const V ray=eye.ray(sx,sy);
                const float gx=std::min(sx,1.f)*(LX-1),gy=std::min(sy,1.f)*(LY-1);const int lx=std::min(int(gx),LX-2),ly=std::min(int(gy),LY-2);const float ax=gx-lx,ay=gy-ly;
                float T=1,L=0;c[0]=0;c[1]=1;
                for(int k=0;k<SLICES;k++){
                    if(edge[k]<far&&T>.004f){
                        const float mid=std::sqrt(edge[k]*edge[k+1]);const V p=eye.o+ray*mid;
                        if(p.z<CEILING){
                            float shade=1;const float over=p.z-ground(p.x,p.y);
                            float s=over>-.35f?extinction(p,k,shade):0.f;
                            if(s>0){
                                if(rides)s*=std::max(hush[k],.85f*smooth(1.3f,2.9f,std::abs(dot(p-eye.o,eye.r)))*smooth(1.5f,3.f,mid));     // the car pushes air aside; puffs straight ahead and this close would also pulse over the whole view
                                const float gz=mid<=NEAR_?0:std::log(mid/NEAR_)/(logStep*SLICES)*(LZ-1);const int lz=std::min(int(gz),LZ-2);const float az=gz-lz;
                                auto pick=[&](int a,int b){const float*q=&lit[((ly+b)*LX+lx+a)*LZ+lz];return q[0]+(q[1]-q[0])*az;};
                                const float light=(pick(0,0)*(1-ax)+pick(1,0)*ax)*(1-ay)+(pick(0,1)*(1-ax)+pick(1,1)*ax)*ay;
                                const float a=std::exp(-s*(edge[k+1]-edge[k]));
                                L+=T*(1-a)*light*(.30f+.70f*shade);T*=a;
                            }
                        }
                    }
                    c[2*k+2]=L;c[2*k+3]=T;
                }
            }
        };
        fill(j0);
        for(int j=j0;j<j1;j++){
            fill(j+1);
            for(int y=j*px;y<std::min(H,(j+1)*px);y++){
                const float fy=(y+.5f)/px-j;
                for(int x=0;x<W;x++){
                    const int i=x/px;const float fx=(x+.5f)/px-i;const float*c[4]={column(i,j),column(i+1,j),column(i,j+1),column(i+1,j+1)};
                    const float w[4]={(1-fx)*(1-fy),fx*(1-fy),(1-fx)*fy,fx*fy};
                    auto read=[&](float d,float& L,float& T){
                        const float s=std::clamp(d>NEAR_?std::log(d/NEAR_)*inv:0.f,0.f,SLICES-.001f);const int k=int(s);const float m=s-k;L=T=0;
                        for(int e=0;e<4;e++){const float*q=c[e]+2*k;L+=w[e]*(q[0]+(q[2]-q[0])*m);T+=w[e]*(q[1]+(q[3]-q[1])*m);}
                    };
                    const size_t at=size_t(y)*W+x;const float d=film.depth[at];float L,T;read(d>0?d:FAR_,L,T);
                    // An edge pixel shared with the sky has a depth that is too short. Give half of it the full path.
                    if(d>0&&((x>0&&film.depth[at-1]<=0)||(x+1<W&&film.depth[at+1]<=0)||(y>0&&film.depth[at-W]<=0)||(y+1<H&&film.depth[at+W]<=0))){
                        float l,m;read(FAR_,l,m);L=.5f*(L+l);T=.5f*(T+m);
                    }
                    float*h=&film.hdr[3*at];h[0]=h[0]*T+L*LAMP_COLOR.x;h[1]=h[1]*T+L*LAMP_COLOR.y;h[2]=h[2]*T+L*LAMP_COLOR.z;
                }
            }
        }
    });
}
}
