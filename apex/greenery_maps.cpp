// Writes the authored albedo maps used by greenery.cpp. Procedural, tileable, P6 sRGB.
//   g++ -std=c++17 -O3 -march=native -pthread greenery_maps.cpp -o /tmp/gmaps && /tmp/gmaps assets [grass|bark]
// rain_tree_bark.ppm  4096x4096, 1 m around by 2 m along
// verge_grass.ppm     4096x4096, 3 m square
// Each map is written to <dir>/.veg_tmp and renamed into place, so readers never see a partial file.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <string>
#include <thread>
#include <vector>
static uint32_t hsh(int x,int y,int s){uint32_t h=uint32_t(x)*374761393u+uint32_t(y)*668265263u+uint32_t(s)*3266489917u;h=(h^(h>>13))*1274126177u;h^=h>>16;h*=2246822519u;return h^(h>>13);}
static float r01(int x,int y,int s){return (hsh(x,y,s)>>8)*(1.f/16777216.f);}
static int md(int a,int n){a%=n;return a<0?a+n:a;}
static float sm(float a,float b,float x){x=std::clamp((x-a)/(b-a),0.f,1.f);return x*x*(3-2*x);}
struct Dirs {float c[4096],s[4096];Dirs(){for(int i=0;i<4096;i++){c[i]=std::cos(i*6.2831853f/4096);s[i]=std::sin(i*6.2831853f/4096);}}};
static const Dirs DIR;
// Periodic gradient noise on an nx by ny lattice, u,v in 0-1. Range about -1 to 1.
static float gn(float u,float v,int nx,int ny,int s){
    float x=u*nx,y=v*ny;int i=int(std::floor(x)),j=int(std::floor(y));x-=i;y-=j;
    auto g=[&](int a,int b){uint32_t t=hsh(md(i+a,nx),md(j+b,ny),s)>>20;return DIR.c[t]*(x-a)+DIR.s[t]*(y-b);};
    float p=x*x*x*(x*(x*6-15)+10),q=y*y*y*(y*(y*6-15)+10);
    float a=g(0,0)+(g(1,0)-g(0,0))*p,b=g(0,1)+(g(1,1)-g(0,1))*p;return 1.5f*(a+(b-a)*q);
}
static float fbm(float u,float v,int nx,int ny,int s,int o){float a=.5f,t=0;for(int i=0;i<o;i++){t+=a*gn(u,v,nx<<i,ny<<i,s+i);a*=.5f;}return t;}
struct Cell {float edge;int id;};
static Cell plates(float u,float v,int nx,int ny,int s){ // jittered cells: distance to the cell border
    float x=u*nx,y=v*ny;int i=int(std::floor(x)),j=int(std::floor(y));float a=9,b=9;int id=0;
    for(int q=-1;q<=1;q++)for(int p=-1;p<=1;p++){int cx=md(i+p,nx),cy=md(j+q,ny);
        float dx=i+p+.5f+.8f*(r01(cx,cy,s)-.5f)-x,dy=j+q+.5f+.8f*(r01(cx,cy,s+1)-.5f)-y,d=dx*dx+dy*dy;if(d<a){b=a;a=d;id=cy*nx+cx;}else b=std::min(b,d);}
    return {std::sqrt(b)-std::sqrt(a),id};
}
struct C3 {float r,g,b;};
static C3 mx(C3 a,C3 b,float t){return {a.r+(b.r-a.r)*t,a.g+(b.g-a.g)*t,a.b+(b.b-a.b)*t};}
static C3 hex(unsigned h){return {float(h>>16&255),float(h>>8&255),float(h&255)};}
static bool save(const std::string& f,int w,int h,const std::vector<uint8_t>& p){FILE* o=fopen(f.c_str(),"wb");if(!o)return false;fprintf(o,"P6\n%d %d\n255\n",w,h);bool ok=fwrite(p.data(),1,p.size(),o)==p.size();return fclose(o)==0&&ok;}
static constexpr int N=4096;
struct Image {
    std::vector<uint8_t> p=std::vector<uint8_t>(size_t(N)*N*3);
    uint8_t* at(int x,int y){return &p[(size_t(y&(N-1))*N+(x&(N-1)))*3];}
    void set(int x,int y,C3 c){uint8_t* q=at(x,y);q[0]=uint8_t(std::clamp(c.r,0.f,255.f));q[1]=uint8_t(std::clamp(c.g,0.f,255.f));q[2]=uint8_t(std::clamp(c.b,0.f,255.f));}
    void over(int x,int y,C3 c,float a){uint8_t* q=at(x,y);set(x,y,mx({float(q[0]),float(q[1]),float(q[2])},c,a));}
};
template<class F> static void rows(F fn){ // fn(x,y,u,v) on every pixel, two threads
    auto run=[&](int first){for(int y=first;y<N;y+=2)for(int x=0;x<N;x++)fn(x,y,(x+.5f)/N,(y+.5f)/N);};
    std::thread other(run,1);run(0);other.join();
}
static bool publish(const std::string& dir,const std::string& name,const Image& m){
    namespace fs=std::filesystem;std::error_code e;fs::path t=fs::path(dir)/".veg_tmp";fs::create_directories(t,e);
    if(!save((t/name).string(),N,N,m.p))return false;
    fs::rename(t/name,fs::path(dir)/name,e);bool ok=!e;fs::remove(t,e); // removes the directory only when empty
    printf("%s %s %dx%d\n",ok?"wrote":"FAILED",name.c_str(),N,N);fflush(stdout);return ok;
}
struct Rnd {uint32_t n=0;int s;explicit Rnd(int s):s(s){}float f(){return r01(int(n++),17,s);}float f(float a,float b){return a+(b-a)*f();}};

// Every blade and fallen leaflet is drawn as its own tapered stroke. 1365 pixels per metre.
static bool grass(const std::string& dir){
    Image m;constexpr float M=N/3.f;
    auto bare=[](float u,float v){return sm(.20f,.36f,fbm(u,v,7,7,37,5));};
    auto dry=[](float u,float v){return sm(.05f,.45f,fbm(u,v,4,4,7,5));};
    rows([&](int x,int y,float u,float v){ // soil, crumbs and thatch under the blades
        Cell crumb=plates(u+.0012f*gn(u,v,300,300,5),v+.0012f*gn(u,v,300,300,6),420,420,53);float k=.62f+.55f*r01(crumb.id,2,8);k*=.55f+.45f*sm(.02f,.30f,crumb.edge);
        C3 c=mx(hex(0x3b2d20),hex(0x5b4834),std::clamp(.5f+.9f*fbm(u,v,40,40,9,4),0.f,1.f));k*=.94f+.12f*r01(x,y,4);m.set(x,y,{c.r*k,c.g*k,c.b*k});});
    // Tapered stroke along a bent line. shade(t along, w across -1..1) gives the colour.
    auto stroke=[&](float x,float y,float a,float L,float w,float bend,auto width,auto shade,float shadow){
        constexpr int K=7;float px=x,py=y;
        for(int k=0;k<K;k++){float t0=k/float(K),t1=(k+1)/float(K),d=a+bend*(t0+.5f/K),qx=px+std::cos(d)*L/K,qy=py+std::sin(d)*L/K,ex=qx-px,ey=qy-py,l2=ex*ex+ey*ey,r=w+3;
            for(int j=int(std::floor(std::min(py,qy)-r));j<=int(std::max(py,qy)+r);j++)for(int i=int(std::floor(std::min(px,qx)-r));i<=int(std::max(px,qx)+r);i++){
                float dx=i+.5f-px,dy=j+.5f-py,f=(dx*ex+dy*ey)/l2;if((f<0&&k>0)||(f>1&&k<K-1))continue;f=std::clamp(f,0.f,1.f);
                float ox=dx-ex*f,oy=dy-ey*f,o=std::sqrt(ox*ox+oy*oy),t=t0+(t1-t0)*f,h=w*width(t),side=ex*oy-ey*ox<0?-1.f:1.f,cov=std::clamp(h-o+.5f,0.f,1.f);
                if(cov>0)m.over(i,j,shade(t,h>.1f?side*std::min(1.f,o/h):0.f),cov);else if(shadow>0&&o<h+2.2f)m.over(i,j,{8,11,5},shadow*(1-(o-h)/2.2f));}
            px=qx;py=qy;}
    };
    Rnd g(71);const int blades=330000;
    for(int b=0;b<blades;b++){float depth=b/float(blades),x=g.f()*N,y=g.f()*N,u=x/N,v=y/N,B=bare(u,v),D=dry(u,v),keep=g.f(),tone=g.f(),old=g.f();
        float a=g.f(0,6.2831853f)*.55f+3.f*gn(u,v,24,24,83),L=M*g.f(.028f,.085f)*(1-.45f*B),w=M*g.f(.0011f,.0021f),bend=g.f(-.9f,.9f);if(keep<.93f*B)continue;
        C3 c=mx(hex(0x2c4418),hex(0x587a30),std::clamp(.15f+.55f*depth+.45f*(tone-.35f),0.f,1.f));c=mx(c,hex(0x8a8f4a),.45f*D*tone);if(old<.07f+.12f*D)c=mx(c,hex(0xa39259),.75f);
        float lit=.62f+.38f*depth;
        stroke(x,y,a,L,w,bend,[](float t){return t<.12f?.6f+3.3f*t:std::sqrt(std::max(0.f,1-(t-.12f)/.88f));},
            [&](float t,float o){float k=lit*(.70f+.36f*t)*(o<0?.90f:1.06f)*(std::abs(o)<.16f?1.12f:1.f);C3 q=t>.9f?mx(c,hex(0x9a8d52),.35f):c;return C3{q.r*k,q.g*k,q.b*k};},.30f);}
    for(int b=0;b<520;b++){float x=g.f()*N,y=g.f()*N,a=g.f(0,6.2831853f),L=M*g.f(.020f,.040f),w=L*g.f(.21f,.27f),age=g.f(),spot=g.f(0,90);
        C3 c=mx(hex(0xa8933f),hex(0x6e5230),age);if(g.f()<.18f)c=hex(0x6c7a34);
        stroke(x,y,a,L,w,g.f(-.35f,.35f),[](float t){return std::pow(std::sin(3.14159f*std::clamp(.04f+.92f*t,0.f,1.f)),.62f);},
            [&](float t,float o){float vein=std::abs(std::sin((t*9-std::abs(o)*1.6f)*3.14159f)),k=.90f+.12f*(o<0)+(std::abs(o)<.07f?.22f:0.f)-(vein<.10f?.10f:0.f)-.22f*sm(.25f,.5f,gn(t*.31f+spot*.01f,o*.17f+.5f,31,37,int(spot)));return C3{c.r*k,c.g*k,c.b*k};},.45f);}
    return publish(dir,"verge_grass.ppm",m);
}

// Old rain tree bark: long furrows that wander and die out, flaking plates between them, grit, lichen.
// The height field also darkens hollows and lightens edges, so detail holds up close to the trunk.
static bool bark(const std::string& dir){
    Image m;std::vector<float> H(size_t(N)*N);
    rows([&](int x,int y,float u,float v){
        float e1=fbm(u,v,48,40,33,4),wu=u+.030f*fbm(u,v,4,5,11,3)+.0042f*e1,wv=v+.040f*fbm(u,v,5,7,21,3)+.0035f*fbm(u,v,52,60,37,3);
        float a=std::abs(gn(wu,wv,11,4,31)+.35f*gn(wu,wv,23,9,32)),b=std::abs(gn(wu,wv,19,6,41)+.3f*gn(wu,wv,37,15,42)),live=sm(-.35f,.25f,gn(u,v,7,6,43)),cross=std::abs(gn(wu,wv,9,17,45)+.4f*gn(wu,wv,21,30,46)),brk=sm(.05f,.45f,gn(u,v,10,9,47));
        float rough=.05f*fbm(u,v,170,110,39,3),deep=1-sm(.035f,.115f,a+rough),mid=(1-sm(.02f,.075f,b+rough))*live,cut=(1-sm(.010f,.075f,cross))*brk,fur=std::max(deep,std::max(.72f*mid,.60f*cut));
        float scale=fbm(wu,wv,16,14,61,4)*5.5f,layer=scale-std::floor(scale),step=(1-sm(.0f,.10f,layer))*sm(-.12f,.30f,gn(u,v,29,21,65));                // stacked flakes with a thin broken lip
        float fib=fbm(u+.003f*e1,v,210,18,63,4),grit=fbm(u,v,330,660,71,3),dust=r01(x,y,73)-.5f;
        float h=(1-fur)*(.62f+.10f*std::floor(scale)*.35f+.14f*layer)-.10f*step*(1-fur)+.13f*fib+.07f*grit;H[size_t(y)*N+x]=h;
        C3 c=mx(hex(0x5b4e42),hex(0x7d7061),std::clamp(.5f+.8f*fbm(u,v,5,7,81,4)+.28f*std::sin(std::floor(scale)*2.4f),0.f,1.f));
        c=mx(c,hex(0x92887a),std::clamp(.55f*fib+.05f,0.f,.45f));c=mx(c,hex(0x2e251d),.50f*step*(1-fur));c=mx(c,hex(0x1c1611),.90f*fur);
        float crust=fbm(u,v,8,16,91,6)+.20f*gn(u,v,190,380,92),li=sm(.235f,.275f,crust)*(1-.9f*fur);c=mx(c,mx(hex(0x8a9280),hex(0xa3a793),r01(int(u*900),int(v*1800),5)),.62f*li);
        float moss=sm(.20f,.40f,fbm(u,v,4,6,101,5)+.12f*grit)*(.35f+.65f*fur);c=mx(c,hex(0x46502c),.55f*moss);
        float k=1+.24f*grit+.10f*dust;m.set(x,y,{c.r*k,c.g*k,c.b*k});});
    // Cavity: height against its local mean at two sizes, by wrapped running box sums.
    std::vector<float> A(H.size()),T(H.size());std::vector<float> gain(H.size(),1.f);
    for(auto [r,amount]:{std::pair<int,float>{3,.95f},{18,.55f}}){float w=1.f/(2*r+1);
        for(int y=0;y<N;y++){const float* q=&H[size_t(y)*N];float s=0;for(int i=-r;i<=r;i++)s+=q[i&(N-1)];for(int x=0;x<N;x++){T[size_t(y)*N+x]=s*w;s+=q[(x+r+1)&(N-1)]-q[(x-r)&(N-1)];}}
        std::vector<float> s(N,0.f);for(int i=-r;i<=r;i++)for(int x=0;x<N;x++)s[x]+=T[size_t(i&(N-1))*N+x];
        for(int y=0;y<N;y++){for(int x=0;x<N;x++)A[size_t(y)*N+x]=s[x]*w;const float *in=&T[size_t((y+r+1)&(N-1))*N],*out=&T[size_t((y-r)&(N-1))*N];for(int x=0;x<N;x++)s[x]+=in[x]-out[x];}
        for(size_t i=0;i<H.size();i++)gain[i]*=std::clamp(1+amount*(H[i]-A[i])*2.f,.55f,1.45f);}
    for(size_t i=0;i<H.size();i++)for(int c=0;c<3;c++)m.p[i*3+c]=uint8_t(std::clamp(m.p[i*3+c]*gain[i],0.f,255.f));
    return publish(dir,"rain_tree_bark.ppm",m);
}
int main(int argc,char** argv){
    std::string d=argc>1?argv[1]:"assets",only=argc>2?argv[2]:"";bool ok=true;
    if(only!="grass")ok&=bark(d);
    if(only!="bark")ok&=grass(d);
    return ok?0:1;
}
