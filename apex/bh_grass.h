#pragma once
// Close-cut turf for the Bahrain circuit: real blades in tufts, placed as copies of a few patches. Owner: city_artist.
// Included by bh_env.cpp only. bh::plants(gpu) adds the result, so callers change nothing. BH_NO_GRASS=1 leaves it out.
//
// Where it grows is read at start-up from track_artist's own mesh: every triangle with the TURF finish and
// assets/verge_grass.ppm, less whatever the other modules lay on top. No outline is copied here. Colour comes from the same texture and the same ground tints.
// Built once, one detail level at every distance, same places in every frame.
// Authored: blade sizes, density and lean. The clip shows short even turf but resolves no single blade.
#include "bh_track.h"
#include "optix_api.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <unordered_map>
#include <vector>
namespace bh{
void track(Scene&);void surface(Scene&);void barrier(Scene&);void sign(Scene&);void pit(Scene&);
namespace grass{
constexpr float PER_M2=14000;        // blades per square metre
constexpr float MARGIN=.028f;        // no root closer than this to the edge of the mapped grass
constexpr float DEPTH=.40f;          // width of the strips that follow the edge
constexpr float LEVEL=-.004f;        // track_artist's grass sheet, relative to ground()
constexpr int TONES=4,SHAPES=5,PIX=64;
constexpr float SIDE[3]={1,.5f,.25f},RUN[2]={1,.25f};   // square patches, then edge strips
// Blade colour over flat ground colour that gives the same brightness from the clip's low viewpoints. Traced on the CPU.
constexpr float LEAF_GAIN=2.62f;
constexpr V TURF_MEAN{.490f,.482f,.483f};   // average of the TURF finish over its own base colour

struct Rng{uint32_t s;float operator()(){s=s*1664525u+1013904223u;uint32_t h=(s^(s>>16))*2246822519u;h^=h>>13;return float(h>>8)/16777216.f;}
    float in(float a,float b){return a+(b-a)*(*this)();}};
inline uint32_t mixBits(int a,int b,int c=0){uint32_t h=uint32_t(a)*374761393u+uint32_t(b)*668265263u+uint32_t(c)*2147483647u;h=(h^(h>>13))*1274126177u;return h^(h>>16);}
struct P2{float x,y;};

// ---- where the mapped grass is: 64 x 64 points per metre cell
struct Cell{uint64_t row[PIX]={};V tint{};float weight=0;int group=-1;};
struct Field{
    std::unordered_map<int64_t,Cell> cells;
    static int64_t key(int i,int j){return (int64_t(i)<<32)^uint32_t(j);}
    static int div(int a){return a>=0?a/PIX:-((-a+PIX-1)/PIX);}
    const Cell* cell(float x,float y)const{auto it=cells.find(key(int(std::floor(x)),int(std::floor(y))));return it==cells.end()?nullptr:&it->second;}
    bool pixel(int i,int j)const{int a=div(i),b=div(j);auto it=cells.find(key(a,b));return it!=cells.end()&&(it->second.row[j-b*PIX]>>(i-a*PIX)&1);}
    bool at(float x,float y)const{return pixel(int(std::floor(x*PIX)),int(std::floor(y*PIX)));}
    template<class F>static void raster(const Tri& t,const F& f){
        double x[3]={t.a.p.x*double(PIX),t.b.p.x*double(PIX),t.c.p.x*double(PIX)},y[3]={t.a.p.y*double(PIX),t.b.p.y*double(PIX),t.c.p.y*double(PIX)};
        double lo=std::min({y[0],y[1],y[2]}),hi=std::max({y[0],y[1],y[2]});
        for(int j=int(std::ceil(lo-.5));j+.5<=hi;j++){
            double a=1e18,b=-1e18,m=j+.5;
            for(int k=0;k<3;k++){double x0=x[k],y0=y[k],x1=x[(k+1)%3],y1=y[(k+1)%3];if((y0<=m)==(y1<=m))continue;double u=x0+(x1-x0)*(m-y0)/(y1-y0);a=std::min(a,u);b=std::max(b,u);}
            for(int i=int(std::ceil(a-.5));i+.5<=b;i++)f(i,j);
        }
    }
    void add(const Tri& t,V tint){
        raster(t,[&](int i,int j){int a=div(i),b=div(j);Cell& c=cells[key(a,b)];c.row[j-b*PIX]|=uint64_t(1)<<(i-a*PIX);c.tint+=tint;c.weight+=1;});
    }
    void remove(const Tri& t){
        raster(t,[&](int i,int j){int a=div(i),b=div(j);auto it=cells.find(key(a,b));if(it!=cells.end())it->second.row[j-b*PIX]&=~(uint64_t(1)<<(i-a*PIX));});
    }
};
// TURF grows blades. RUNOFF (14) uses the same texture for the worn flat mats at Turn 1, which get none.
inline bool isGrass(const Scene& S,const Tri& t){const Mat& m=S.mats[t.mat];return m.finish==TURF&&m.tex>=0&&S.textures[m.tex].find("verge_grass")!=std::string::npos;}

// The road is the one sheet track() lays exactly on ground(); run-off, sand and turf are all lower.
inline bool isRoad(const Scene& S,const Tri& t){
    if(S.mats[t.mat].finish!=ASPHALT)return false;
    for(const Vert* v:{&t.a,&t.b,&t.c})if(std::abs(v->p.z-ground(v->p.x,v->p.y))>.002f)return false;
    return true;
}

// ---- outline of the field as closed runs with the grass on the left, thinned to straight pieces
inline void thin(const std::vector<P2>& p,size_t a,size_t b,std::vector<P2>& out){
    std::vector<std::pair<size_t,size_t>> todo{{a,b}};std::vector<size_t> keep;
    while(!todo.empty()){
        auto [i,j]=todo.back();todo.pop_back();float dx=p[j].x-p[i].x,dy=p[j].y-p[i].y,l=std::hypot(dx,dy),worst=0;size_t at=i;
        for(size_t k=i+1;k<j;k++){float e=l>1e-6f?std::abs((p[k].x-p[i].x)*dy-(p[k].y-p[i].y)*dx)/l:std::hypot(p[k].x-p[i].x,p[k].y-p[i].y);if(e>worst){worst=e;at=k;}}
        if(worst>.95f/PIX&&at>i){todo.push_back({at,j});todo.push_back({i,at});}else keep.push_back(i);
    }
    for(size_t k:keep)out.push_back(p[k]);
    out.push_back(p[b]);
}
inline std::vector<std::vector<P2>> outline(const Field& f){
    struct E{int x0,y0,x1,y1;bool used;};std::vector<E> e;
    std::vector<int64_t> order;for(auto& c:f.cells)order.push_back(c.first);
    std::sort(order.begin(),order.end());
    for(int64_t k:order){
        const Cell& c=f.cells.at(k);const int j0=int(int32_t(uint32_t(k)))*PIX,i0=int((k^int64_t(uint32_t(k)))>>32)*PIX;
        for(int j=0;j<PIX;j++)if(c.row[j])for(int i=0;i<PIX;i++)if(c.row[j]>>i&1){
            const int x=i0+i,y=j0+j;auto in=[&](int a,int b){return a>=0&&a<PIX&&b>=0&&b<PIX?bool(c.row[b]>>a&1):f.pixel(i0+a,j0+b);};
            if(!in(i,j-1))e.push_back({x,y,x+1,y,false});
            if(!in(i+1,j))e.push_back({x+1,y,x+1,y+1,false});
            if(!in(i,j+1))e.push_back({x+1,y+1,x,y+1,false});
            if(!in(i-1,j))e.push_back({x,y+1,x,y,false});
        }
    }
    auto before=[](const E& a,const E& b){return a.x0!=b.x0?a.x0<b.x0:a.y0<b.y0;};
    std::stable_sort(e.begin(),e.end(),before);
    std::vector<std::vector<P2>> out;
    for(size_t s=0;s<e.size();s++){
        if(e[s].used)continue;
        std::vector<P2> p;size_t at=s;
        while(at<e.size()&&!e[at].used){
            e[at].used=true;p.push_back({(e[at].x0+e[at].x1)*.5f/PIX,(e[at].y0+e[at].y1)*.5f/PIX});
            E want{e[at].x1,e[at].y1,0,0,false};auto it=std::lower_bound(e.begin(),e.end(),want,before);
            while(it!=e.end()&&it->x0==want.x0&&it->y0==want.y0&&it->used)++it;
            at=it!=e.end()&&it->x0==want.x0&&it->y0==want.y0?size_t(it-e.begin()):e.size();
        }
        if(p.size()<24)continue;
        p.push_back(p.front());
        // Split at the point farthest from the start, so a closed run has two ends to thin between.
        size_t far=0;float d=0;for(size_t k=0;k<p.size();k++){float q=std::hypot(p[k].x-p[0].x,p[k].y-p[0].y);if(q>d){d=q;far=k;}}
        std::vector<P2> r;thin(p,0,far,r);r.pop_back();thin(p,far,p.size()-1,r);out.push_back(std::move(r));
    }
    return out;
}

// ---- the patches
// One blade: a curved ribbon with rounded normals, 2 to 3 lengths. Most ends are mown square, a few are whole and pointed.
inline void blade(Scene& S,Rng& r,V root,float height,float width,float lean,float az,int mat,bool whole,float edge){
    const V side0{-std::sin(az),std::cos(az),0};V out{std::cos(az),std::sin(az),0};
    const float curl=r.in(.25f,.95f);const int n=whole||height>.036f?3:2;
    // At the edge of the lawn no tip may hang over it: lean is turned inwards when its reach would cross y = 0.
    if(edge>0&&out.y<0&&root.y+out.y*height*std::sin(std::min(1.45f,lean+curl))<edge)out.y=-out.y;
    const V side=unit(V{-out.y,out.x,0}*(dot(side0,V{-out.y,out.x,0})<0?-1.f:1.f)+V{0,0,r.in(-.22f,.22f)});
    V p=root;Vert L[4],R[4];const float u=r(),v=r();
    for(int k=0;k<=n;k++){
        const float t=float(k)/n,a=std::min(1.45f,lean+curl*t*t),w=width*.5f*(k==n?(whole?.06f:.42f):k==0?.72f:1.f);
        const V dir=unit(out*std::sin(a)+V{0,0,std::cos(a)}),face=unit(cross(dir,side));
        if(k)p=p+dir*(height/n);
        const UV q{u+t*height/3,v};   // the ground repeats this texture every 3 m
        L[k]={p-side*w,unit(face-side*.42f),{q.u,q.v-w/3}};R[k]={p+side*w,unit(face+side*.42f),{q.u,q.v+w/3}};
    }
    for(int k=0;k<n;k++){
        auto put=[&](Vert a,Vert b,Vert c){V g=cross(b.p-a.p,c.p-a.p);if(dot(g,a.n+b.n+c.n)<0)std::swap(b,c);S.smooth(a,b,c,mat);};
        put(L[k],R[k],R[k+1]);if(k+1<n||!whole)put(L[k],R[k+1],L[k+1]);
    }
}
// Slow change in length across a patch. It repeats at the patch side, so neighbours join without a step.
inline float swell(float x,float y,uint32_t seed){
    float a=0;for(int k=0;k<4;k++){uint32_t h=mixBits(int(seed),k,7);int i=int(h%5)-2,j=int((h>>8)%5)-2;if(!i&&!j)i=3;a+=std::sin(TAU*(i*x+j*y)+float(h>>16)*1e-4f*TAU);}
    return a*.25f;
}
inline Scene patch(int shape,V tint,uint32_t seed){
    Scene S;const int tex=S.texture("assets/verge_grass.ppm");Rng r{seed*7919u+17u};
    // Fresh, darker, yellower and dry blades. Their weights average to the tint itself.
    struct Kind{V c;float share;};const Kind kind[]={{{.96f,1.02f,.95f},.46f},{{.80f,.86f,.86f},.28f},{{1.24f,1.12f,1.02f},.20f},{{1.72f,1.30f,1.75f},.06f}};
    V mean{};for(auto& k:kind)mean+=k.c*k.share;
    int mat[4];for(int k=0;k<4;k++)mat[k]=S.mat({tint.x*kind[k].c.x/mean.x,tint.y*kind[k].c.y/mean.y,tint.z*kind[k].c.z/mean.z},1,1,BLADE,0,{},tex);
    const bool strip=shape>=3;const float w=strip?RUN[shape-3]:SIDE[shape],d=strip?DEPTH:w;
    const int total=int(PER_M2*w*d+.5f);S.tris.reserve(size_t(total)*(strip?3:5));
    struct Tuft{float x,y,size,az,tall;int kind;};std::vector<Tuft> tuft(std::max(4,total/11));
    auto pick=[&]{float q=r();int k=0;while(k<3&&q>kind[k].share)q-=kind[k++].share;return k;};
    for(auto& t:tuft)t={r()*w,r()*d,r.in(.006f,.019f),r()*TAU,r.in(.82f,1.2f),pick()};
    for(int i=0;i<total;i++){
        const Tuft& t=tuft[size_t(r()*tuft.size())%tuft.size()];const bool loose=r()<.24f;float x,y;
        if(loose){x=r()*w;y=r()*d;}else{float a=r()*TAU,q=t.size*std::sqrt(r());x=t.x+q*std::cos(a);y=t.y+q*std::sin(a);x-=std::floor(x/w)*w;if(!strip)y-=std::floor(y/d)*d;}
        float edge=0;
        if(strip){   // full at the edge, thinning to nothing where the square patches take over
            if(y<MARGIN||y>d||r()>std::clamp((d-y)/(d-.06f),0.f,1.f))continue;
            edge=.006f;
        }
        const bool whole=r()<.13f;const float h=(whole?r.in(.030f,.055f):r.in(.021f,.038f))*(loose?1.f:t.tall)*(1+.13f*swell(x/w,y/d,seed));
        const float out=loose?r()*TAU:std::atan2(y-t.y,x-t.x)+r.in(-.7f,.7f),lean=(loose?.12f:.10f+.30f*std::min(1.f,std::hypot(x-t.x,y-t.y)/t.size))+.5f*r()*r();
        blade(S,r,{x,y,-.003f},h,r.in(.0024f,.0042f)*(whole?.9f:1.f),lean,out,mat[loose||r()<.35f?pick():t.kind],whole,edge);
    }
    return S;
}

// ---- everything together
struct Part{int model;Xform at;};
// How far flat w by d metre ground, laid on the slope at its centre, strays from the real ground.
inline float bend(P2 c,P2 ax,float w,float d){
    const V n=groundNormal(c.x,c.y);const float z=ground(c.x,c.y);float worst=0;
    for(int i=-2;i<=2;i++)for(int j=-2;j<=2;j++){const float u=w*i/4,v=d*j/4,x=u*ax.x-v*ax.y,y=u*ax.y+v*ax.x;worst=std::max(worst,std::abs(ground(c.x+x,c.y+y)-z+(n.x*x+n.y*y)/n.z));}
    return worst;
}
constexpr float BEND=.003f;   // patches that would stray further are split into smaller ones
struct Lawn{std::vector<V> palette;std::vector<Scene> models;std::vector<Part> parts;size_t squares=0,strips=0;};
inline Lawn build(){
    Lawn out;Field f;
    {
        Scene S;track(S);
        for(auto& t:S.tris)if(isGrass(S,t)){const Mat& m=S.mats[t.mat];f.add(t,m.color*TURF_MEAN);}
        for(auto& t:S.tris)if(isRoad(S,t))f.remove(t);   // the road overlaps the turf by 10 cm and lies on top of it
    }
    for(auto module:{surface,barrier,sign,pit}){   // paint, kerbs, boards, footings and paving that lie on the grass
        Scene S;module(S);for(auto& t:S.tris){const float z=std::min({t.a.p.z,t.b.p.z,t.c.p.z})-ground(t.a.p.x,t.a.p.y);if(z>-.03f&&z<.12f)f.remove(t);}
    }
    std::vector<int64_t> order;for(auto& c:f.cells)order.push_back(c.first);
    std::sort(order.begin(),order.end());
    // Ground colours: one hue per family of tints, each split into TONES brightness steps.
    auto lum=[](V c){return .2126f*c.x+.7152f*c.y+.0722f*c.z;};
    struct Hue{V c;std::vector<float> l;float lo=0,hi=0;};std::vector<Hue> hue;
    auto family=[&](V c){V q=c/lum(c);int best=-1;float d=1e9f;for(size_t k=0;k<hue.size();k++){float e=len(hue[k].c-q);if(e<d){d=e;best=int(k);}}return std::pair<int,float>{best,d};};
    for(int64_t k:order){Cell& c=f.cells[k];if(c.weight<=0)continue;c.tint=c.tint/c.weight;auto [h,d]=family(c.tint);if(d>.05f&&hue.size()<3){h=int(hue.size());hue.push_back({c.tint/lum(c.tint),{}});}hue[h].l.push_back(lum(c.tint));}
    for(auto& h:hue){std::sort(h.l.begin(),h.l.end());h.lo=h.l[h.l.size()/50];h.hi=h.l[h.l.size()-1-h.l.size()/50];}
    for(size_t h=0;h<hue.size();h++)for(int t=0;t<TONES;t++){
        V c=hue[h].c*(hue[h].lo+(hue[h].hi-hue[h].lo)*t/(TONES-1))*LEAF_GAIN;out.palette.push_back(c);
        for(int s=0;s<SHAPES;s++)out.models.push_back(patch(s,c,uint32_t(1+h*64+t*8+s)));
    }
    auto place=[&](int shape,P2 o,P2 ax,P2 centre,uint32_t seed){
        const Cell* c=f.cell(centre.x,centre.y);if(!c||c->weight<=0)return;
        const int h=family(c->tint).first;Rng r{seed};
        const float q=hue[h].hi>hue[h].lo?std::clamp((lum(c->tint)-hue[h].lo)/(hue[h].hi-hue[h].lo),0.f,1.f)*(TONES-1):0;
        const int t=std::min(TONES-1,int(q+r()));   // chance picks between the two nearest steps, so no step shows
        const V n=groundNormal(centre.x,centre.y);const float gx=-n.x/n.z,gy=-n.y/n.z;Part p{(h*TONES+t)*SHAPES+shape,{}};
        const double m[12]={ax.x,-ax.y,0,o.x,ax.y,ax.x,0,o.y,ax.x*gx+ax.y*gy,-ax.y*gx+ax.x*gy,1,ground(centre.x,centre.y)+LEVEL+(o.x-centre.x)*gx+(o.y-centre.y)*gy};
        std::copy(m,m+12,p.at.m);out.parts.push_back(p);(shape>=3?out.strips:out.squares)++;
    };
    const auto runs=outline(f);
    // Joined cells form one lawn. Its square patches line up with its longest straight edge.
    int groups=0;for(int64_t k:order)if(f.cells[k].group<0){
        std::vector<int64_t> todo{k};f.cells[k].group=groups;
        while(!todo.empty()){
            int64_t q=todo.back();todo.pop_back();const int j=int(int32_t(uint32_t(q))),i=int((q^int64_t(uint32_t(q)))>>32);
            for(int a=-1;a<=1;a++)for(int b=-1;b<=1;b++){auto it=f.cells.find(Field::key(i+a,j+b));if(it!=f.cells.end()&&it->second.group<0){it->second.group=groups;todo.push_back(it->first);}}
        }
        groups++;
    }
    struct Frame{float l=0;P2 o{0,0},ax{1,0};float x0=1e9f,x1=-1e9f,y0=1e9f,y1=-1e9f;};std::vector<Frame> frame(groups);
    for(auto& r:runs)for(size_t k=0;k+1<r.size();k++){
        const float dx=r[k+1].x-r[k].x,dy=r[k+1].y-r[k].y,l=std::hypot(dx,dy);if(l<.05f)continue;
        const Cell* c=f.cell(r[k].x+dx*.5f-dy/l*.02f,r[k].y+dy*.5f+dx/l*.02f);if(!c)continue;
        Frame& g=frame[c->group];if(l>g.l){g.l=l;g.ax={dx/l,dy/l};g.o={r[k].x-dy/l*MARGIN,r[k].y+dx/l*MARGIN};}
    }
    for(int64_t k:order){
        const int j=int(int32_t(uint32_t(k))),i=int((k^int64_t(uint32_t(k)))>>32);Frame& g=frame[f.cells[k].group];
        for(int c=0;c<4;c++){float x=i+(c&1)-g.o.x,y=j+(c>>1)-g.o.y,u=x*g.ax.x+y*g.ax.y,v=-x*g.ax.y+y*g.ax.x;g.x0=std::min(g.x0,u);g.x1=std::max(g.x1,u);g.y0=std::min(g.y0,v);g.y1=std::max(g.y1,v);}
    }
    for(int gi=0;gi<groups;gi++){
        const Frame& g=frame[gi];auto world=[&](float u,float v){return P2{g.o.x+u*g.ax.x-v*g.ax.y,g.o.y+u*g.ax.y+v*g.ax.x};};
        auto in=[&](float u,float v){P2 p=world(u,v);return f.at(p.x,p.y);};
        auto fit=[&](auto& self,int shape,float u,float v)->void{
            const float s=SIDE[shape],e=.018f;bool all=true,any=false;const int n=int(s/.02f)+2,m=int(s/.11f)+1;
            for(int a=0;a<=m;a++)for(int b=0;b<=m;b++){bool q=in(u+s*a/m,v+s*b/m);all&=q;any|=q;}
            for(int k=0;all&&k<=n;k++){float t=-e+(s+2*e)*k/n;all=in(u+t,v-e)&&in(u+t,v+s+e)&&in(u-e,v+t)&&in(u+s+e,v+t);}
            if(all&&(shape==2||bend(world(u+s/2,v+s/2),g.ax,s,s)<BEND)){
                const uint32_t h=mixBits(int(std::lround(u*4)),int(std::lround(v*4)),gi*3+shape);const int q=h>>5&3;   // quarter turns
                const P2 c=world(u+s/2,v+s/2),ax=q==0?g.ax:q==1?P2{-g.ax.y,g.ax.x}:q==2?P2{-g.ax.x,-g.ax.y}:P2{g.ax.y,-g.ax.x};
                place(shape,{c.x-(ax.x-ax.y)*s/2,c.y-(ax.y+ax.x)*s/2},ax,c,h);
            }else if(any&&shape<2)for(int c=0;c<4;c++)self(self,shape+1,u+(c&1)*s/2,v+(c>>1)*s/2);
        };
        for(int a=int(std::floor(g.x0));a<g.x1;a++)for(int b=int(std::floor(g.y0));b<g.y1;b++)fit(fit,0,float(a),float(b));
    }
    // Strips along the outline, laid end to end; short ones where a long one would not stay inside.
    for(size_t ri=0;ri<runs.size();ri++){
        const auto& r=runs[ri];std::vector<float> at(1,0);for(size_t k=0;k+1<r.size();k++)at.push_back(at.back()+std::hypot(r[k+1].x-r[k].x,r[k+1].y-r[k].y));
        size_t seg=0;auto point=[&](float s){while(seg+2<r.size()&&at[seg+1]<s)seg++;while(seg&&at[seg]>s)seg--;float t=at[seg+1]>at[seg]?std::min(1.f,(s-at[seg])/(at[seg+1]-at[seg])):0;return P2{r[seg].x+(r[seg+1].x-r[seg].x)*t,r[seg].y+(r[seg+1].y-r[seg].y)*t};};
        for(float s=0;s<at.back()-.05f;){
            float step=.125f;
            for(int k=0;k<2;k++){
                const float l=RUN[k];const P2 a=point(s),b=point(std::min(s+l,at.back()));const float c=std::hypot(b.x-a.x,b.y-a.y);if(c<l*.97f)continue;
                const P2 ax{(b.x-a.x)/c,(b.y-a.y)/c};bool ok=true;const int n=int(l/.03f)+1;
                for(int j=0;ok&&j<=8;j++)for(int i=0;ok&&i<=n;i++){float u=l*i/n,v=.020f+(DEPTH-.020f)*j/8;ok=f.at(a.x+u*ax.x-v*ax.y,a.y+u*ax.y+v*ax.x);}
                if(ok&&k==0)ok=bend({a.x+ax.x*l/2-ax.y*DEPTH/2,a.y+ax.y*l/2+ax.x*DEPTH/2},ax,l,DEPTH)<BEND;
                if(!ok)continue;
                place(3+k,a,ax,{a.x+ax.x*l/2-ax.y*.12f,a.y+ax.y*l/2+ax.x*.12f},mixBits(int(ri),int(s*8),91));step=l;break;
            }
            s+=step;
        }
    }
    return out;
}
// One line in the log: what was built and what it adds. Blades are counted from the patches, not estimated.
inline Lawn report(Lawn l){
    size_t own=0,placed=0,blades=0;std::vector<size_t> n(l.models.size());for(size_t i=0;i<n.size();i++){own+=l.models[i].tris.size();for(auto& t:l.models[i].tris)n[i]+=(t.a.p.z<-.002f)+(t.b.p.z<-.002f)+(t.c.p.z<-.002f)==2;}
    for(auto& p:l.parts){placed+=l.models[p.model].tris.size();blades+=n[p.model];}
    std::printf("SET turf models %zu unique_tris %zu copies %zu squares %zu strips %zu blades %zu placed_tris %zu\n",l.models.size(),own,l.parts.size(),l.squares,l.strips,blades,placed);std::fflush(stdout);return l;
}
inline const Lawn& lawn(){static const Lawn L=std::getenv("BH_NO_GRASS")?Lawn{}:report(build());return L;}
}
}
