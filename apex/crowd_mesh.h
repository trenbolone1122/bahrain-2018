#pragma once
// Mesh tools for crowd.cpp: solid fields, a sparse surface-net polygoniser, crisp colour cuts and swept details.
#include "scene.h"
#include <functional>
namespace crowdgeo{
inline uint32_t scramble(uint32_t h){h^=h>>16;h*=0x7feb352du;h^=h>>15;h*=0x846ca68bu;h^=h>>16;return h;}
inline uint32_t cellHash(int x,int y,int z,uint32_t s){
    return scramble(uint32_t(x)*0x8da6b343u^uint32_t(y)*0xd8163841u^uint32_t(z)*0xcb1ab31fu^s*0x9e3779b9u);
}
struct Rng{
    uint32_t s;
    explicit Rng(uint32_t seed):s(scramble(seed+0x3c6ef372u)){}
    uint32_t bits(){s+=0x9e3779b9u;return scramble(s);}
    float u(){return float(bits()>>8)*(1.f/16777216.f);}
    float in(float a,float b){return a+(b-a)*u();}
    int pick(int n){return int(bits()%uint32_t(n));}
};
inline float ease01(float a,float b,float x){x=std::clamp((x-a)/(b-a),0.f,1.f);return x*x*(3-2*x);}
inline float lerp(float a,float b,float t){return a+(b-a)*t;}
inline float noise(V p,uint32_t seed){
    int xi=int(std::floor(p.x)),yi=int(std::floor(p.y)),zi=int(std::floor(p.z));
    float x=p.x-xi,y=p.y-yi,z=p.z-zi;
    auto fade=[](float t){return t*t*t*(t*(t*6-15)+10);};
    auto corner=[&](int i,int j,int k){
        static constexpr float g[12][3]={{1,1,0},{-1,1,0},{1,-1,0},{-1,-1,0},{1,0,1},{-1,0,1},{1,0,-1},{-1,0,-1},{0,1,1},{0,-1,1},{0,1,-1},{0,-1,-1}};
        const float* a=g[cellHash(xi+i,yi+j,zi+k,seed)%12u];
        return a[0]*(x-i)+a[1]*(y-j)+a[2]*(z-k);
    };
    float u=fade(x),v=fade(y),w=fade(z);
    return lerp(lerp(lerp(corner(0,0,0),corner(1,0,0),u),lerp(corner(0,1,0),corner(1,1,0),u),v),
                lerp(lerp(corner(0,0,1),corner(1,0,1),u),lerp(corner(0,1,1),corner(1,1,1),u),v),w);
}

// ---- Solids. Negative inside, metres. ----
inline float smin(float a,float b,float k){float h=std::max(k-std::abs(a-b),0.f)/k;return std::min(a,b)-h*h*k*.25f;}
inline float smax(float a,float b,float k){return -smin(-a,-b,k);}
inline float ball(V p,V c,V r){                                 // ellipsoid
    V q=p-c,a{q.x/r.x,q.y/r.y,q.z/r.z},b{a.x/r.x,a.y/r.y,a.z/r.z};
    float k0=len(a),k1=len(b);
    return k1>1e-5f?k0*(k0-1)/k1:-std::min({r.x,r.y,r.z});
}
inline float along(V p,V a,V b){V d=b-a;return std::clamp(dot(p-a,d)/std::max(dot(d,d),1e-12f),0.f,1.f);}
inline float limb(V p,V a,V b,float ra,float rb){               // round-ended taper
    float t=along(p,a,b);return len(p-mix(a,b,t))-lerp(ra,rb,t);
}
inline float groove(float dist,float width,float depth){float q=dist/width;return q>3?0.f:depth*std::exp(-q*q);}
// Cloth folds across `axis`: rounded swells and hollows, about 0 to 1, .42 on average. wave = spacing, run = length of a fold.
// Never build folds from |noise|: that puts thin ridges on closed contour lines, which catch low light and look like marble veins.
inline float crease(V p,V axis,float wave,float run,uint32_t seed){
    float u=dot(p,axis);V q=(p-axis*u)/run+axis*(u/wave);
    float n=noise(q,seed)+.45f*noise(q*1.93f+V{5.2f,1.3f,7.7f},seed+1);
    return .42f+.70f*n;
}
template<class F>V slope(const F& f,V p,float h){
    static const V k[4]={{1,-1,-1},{-1,-1,1},{-1,1,-1},{1,1,1}};
    V g;for(V e:k)g+=e*f(p+e*h);
    return unit(g);
}
template<class F>V press(const F& f,V p,float off=0,int steps=5){      // nearest point `off` above the surface
    for(int i=0;i<steps;i++){float d=f(p)-off;if(std::abs(d)<2e-5f)break;p-=slope(f,p,.0008f)*(d*.92f);}
    return p;
}

// ---- Polygoniser ----
inline std::vector<float> axis(float lo,float hi,float step,float from=1,float to=-1,float fine=0){
    std::vector<float> x;
    for(float v=lo;;){
        x.push_back(v);if(v>=hi)break;
        float s=step;
        if(from<to){float out=std::max({from-v,v-to,0.f});s=std::min(step,fine+.22f*out);}
        v+=s;
    }
    return x;
}
struct Mesh{std::vector<Vert> v;std::vector<std::array<uint32_t,3>> t;};
template<class F>Mesh solid(const F& f,const std::vector<float>& X,const std::vector<float>& Y,const std::vector<float>& Z,
                            float blur=.0011f,float steep=1.7f){
    constexpr int B=8;
    const int nx=int(X.size()),ny=int(Y.size()),nz=int(Z.size());
    const size_t sy=size_t(nx),sz=sy*size_t(ny);
    std::vector<float> val(sz*size_t(nz));
    struct Block{int i,j,k;};std::vector<Block> live;
    for(int k0=0;k0<nz;k0+=B)for(int j0=0;j0<ny;j0+=B)for(int i0=0;i0<nx;i0+=B){
        int i1=std::min(i0+B,nx),j1=std::min(j0+B,ny),k1=std::min(k0+B,nz);
        V lo{X[std::max(i0-1,0)],Y[std::max(j0-1,0)],Z[std::max(k0-1,0)]},hi{X[std::min(i1,nx-1)],Y[std::min(j1,ny-1)],Z[std::min(k1,nz-1)]};
        float d=f((lo+hi)*.5f);
        bool near=std::abs(d)<=steep*.5f*len(hi-lo);
        if(near)live.push_back({i0,j0,k0});
        for(int k=k0;k<k1;k++)for(int j=j0;j<j1;j++)for(int i=i0;i<i1;i++)
            val[i+j*sy+k*sz]=near?f({X[i],Y[j],Z[k]}):d;
    }
    Mesh m;
    constexpr uint32_t none=~0u;
    std::vector<uint32_t> id(val.size(),none);
    for(auto b:live)for(int k=b.k;k<std::min(b.k+B,nz-1);k++)for(int j=b.j;j<std::min(b.j+B,ny-1);j++)for(int i=b.i;i<std::min(b.i+B,nx-1);i++){
        size_t c=i+j*sy+k*sz;
        float q[8];int in=0;
        for(int e=0;e<8;e++){q[e]=val[c+(e&1)+((e>>1)&1)*sy+((e>>2)&1)*sz];in+=q[e]<0;}
        if(in==0||in==8)continue;
        auto at=[&](int e){return V{X[i+(e&1)],Y[j+((e>>1)&1)],Z[k+((e>>2)&1)]};};
        V sum;int n=0;
        for(int e=0;e<8;e++)for(int a=1;a<8;a<<=1)if(!(e&a)&&(q[e]<0)!=(q[e|a]<0)){
            sum+=mix(at(e),at(e|a),q[e]/(q[e]-q[e|a]));n++;
        }
        V p=sum/float(n),start=p;
        float cell=std::min({X[i+1]-X[i],Y[j+1]-Y[j],Z[k+1]-Z[k]});
        for(int it=0;it<3;it++){
            float d=f(p);if(std::abs(d)<1e-5f)break;
            p-=slope(f,p,.25f*cell)*std::clamp(d*.9f,-.5f*cell,.5f*cell);
            V move=p-start;float l=len(move);if(l>.8f*cell)p=start+move*(.8f*cell/l);
        }
        id[c]=uint32_t(m.v.size());
        m.v.push_back({p,slope(f,p,blur),{}});
    }
    auto face=[&](size_t a,size_t b,size_t c,size_t d){
        uint32_t w[4]={id[a],id[b],id[c],id[d]};
        for(uint32_t q:w)if(q==none)return;
        if(len(m.v[w[0]].p-m.v[w[2]].p)<=len(m.v[w[1]].p-m.v[w[3]].p)){m.t.push_back({w[0],w[1],w[2]});m.t.push_back({w[0],w[2],w[3]});}
        else{m.t.push_back({w[0],w[1],w[3]});m.t.push_back({w[1],w[2],w[3]});}
    };
    for(auto b:live)for(int k=b.k;k<std::min(b.k+B,nz-1);k++)for(int j=b.j;j<std::min(b.j+B,ny-1);j++)for(int i=b.i;i<std::min(b.i+B,nx-1);i++){
        size_t c=i+j*sy+k*sz;bool s=val[c]<0;
        if(j&&k&&s!=(val[c+1]<0))face(c-sy-sz,c-sz,c,c-sy);
        if(i&&k&&s!=(val[c+sy]<0))face(c-1-sz,c-sz,c,c-1);
        if(i&&j&&s!=(val[c+sz]<0))face(c-1-sy,c-sy,c,c-1);
    }
    return m;
}

// ---- Colour. Triangles are split along f=0, so a stripe has a clean edge at any mesh size. ----
struct Paint{std::function<float(V)> f;int mat;};               // applies where f<0; later entries win
inline void lay(Scene& s,const Mesh& m,const std::function<int(V)>& base,const std::vector<Paint>& paint={}){
    constexpr size_t MAX=10;
    const size_t n=std::min(paint.size(),MAX);
    std::vector<float> val(n*m.v.size());
    for(size_t a=0;a<n;a++)for(size_t i=0;i<m.v.size();i++){
        float d=paint[a].f(m.v[i].p);val[a*m.v.size()+i]=std::abs(d)<1e-6f?1e-6f:d;
    }
    struct Corner{Vert v;float f[MAX];};
    struct Piece{Corner c[3];int mat;};
    auto cut=[&](const Corner& a,const Corner& b,size_t k){
        float t=a.f[k]/(a.f[k]-b.f[k]);
        Corner c;c.v={mix(a.v.p,b.v.p,t),unit(mix(a.v.n,b.v.n,t)),{}};
        for(size_t i=0;i<n;i++)c.f[i]=lerp(a.f[i],b.f[i],t);
        return c;
    };
    std::vector<Piece> now,next;
    s.tris.reserve(s.tris.size()+m.t.size()+m.t.size()/6);
    for(auto& t:m.t){
        Piece p;
        for(int c=0;c<3;c++){p.c[c].v=m.v[t[c]];for(size_t a=0;a<n;a++)p.c[c].f[a]=val[a*m.v.size()+t[c]];}
        p.mat=base((p.c[0].v.p+p.c[1].v.p+p.c[2].v.p)/3.f);
        now.assign(1,p);
        for(size_t a=0;a<n;a++){
            next.clear();
            for(auto& q:now){
                bool in[3]={q.c[0].f[a]<0,q.c[1].f[a]<0,q.c[2].f[a]<0};
                int count=in[0]+in[1]+in[2];
                if(count==0||count==3){if(count)q.mat=paint[a].mat;next.push_back(q);continue;}
                int o=in[0]!=in[1]?(in[0]!=in[2]?0:1):2;            // the corner on its own side
                const Corner &x=q.c[o],&y=q.c[(o+1)%3],&z=q.c[(o+2)%3];
                Corner u=cut(x,y,a),w=cut(x,z,a);
                int inside=paint[a].mat,mx=in[o]?inside:q.mat,my=in[o]?q.mat:inside;
                u.f[a]=w.f[a]=1e-6f;
                next.push_back({{x,u,w},mx});next.push_back({{u,y,z},my});next.push_back({{u,z,w},my});
            }
            now.swap(next);
        }
        for(auto& q:now)s.smooth(q.c[0].v,q.c[1].v,q.c[2].v,q.mat);
    }
}
inline std::function<int(V)> flat(int m){return [m](V){return m;};}

// ---- Details ----
// Elliptical section along a line. n = direction of the thin half axis at each point.
inline void sweep(Scene& s,const std::vector<V>& p,const std::vector<V>& n,float wide,float thin,int m,int sides=8,bool closed=false){
    const int c=int(p.size());if(c<2)return;
    auto ring=[&](int i,int j){
        int a=closed?(i%c+c)%c:i,prev=closed?(a+c-1)%c:std::max(a-1,0),after=closed?(a+1)%c:std::min(a+1,c-1);
        V t=unit(p[after]-p[prev]),u=unit(n[a]-t*dot(n[a],t)),w=cross(t,u);
        float h=TAU*(j%sides)/sides,x=std::cos(h),y=std::sin(h);
        return Vert{p[a]+w*(x*wide)+u*(y*thin),unit(w*(x/wide)+u*(y/thin)),{}};
    };
    int runs=closed?c:c-1;
    for(int i=0;i<runs;i++)for(int j=0;j<sides;j++){
        Vert a=ring(i,j),b=ring(i+1,j),d=ring(i+1,j+1),e=ring(i,j+1);
        s.smooth(a,b,d,m);s.smooth(a,d,e,m);
    }
    if(!closed)for(int end:{0,c-1}){
        V t=unit(p[end?end:1]-p[end?end-1:0])*(end?1.f:-1.f);
        for(int j=0;j<sides;j++)s.smooth({p[end],t,{}},{ring(end,j).p,t,{}},{ring(end,j+1).p,t,{}},m);
    }
}
// A lock of hair: thickest at a third of its length, closed to a point.
inline void lock(Scene& s,const std::vector<V>& p,V up,float r,int m,int sides=3){
    const int c=int(p.size());if(c<2)return;
    auto ring=[&](int i,int j){
        V t=unit(p[std::min(i+1,c-1)]-p[std::max(i-1,0)]),a=unit(cross(t,up));
        if(len(a)<.5f)a=unit(cross(t,V{.31f,.83f,.46f}));
        V b=cross(a,t);float h=TAU*(j%sides)/sides,f=float(i)/(c-1),w=r*(f<.33f?.55f+1.36f*f:1.f-.93f*(f-.33f)/.67f);
        V d=a*std::cos(h)+b*std::sin(h);
        return Vert{p[i]+d*w,d,{}};
    };
    for(int i=0;i+2<c;i++)for(int j=0;j<sides;j++){
        Vert a=ring(i,j),b=ring(i+1,j),d=ring(i+1,j+1),e=ring(i,j+1);
        s.smooth(a,b,d,m);s.smooth(a,d,e,m);
    }
    V t=unit(p[c-1]-p[c-2]);
    for(int j=0;j<sides;j++)s.smooth(ring(c-2,j),ring(c-2,j+1),{p[c-1],t,{}},m);
}
// Turned part: profile points {radius, height} from the axis start.
inline void lathe(Scene& s,V o,V dir,const std::vector<UV>& prof,int m,int sides=32){
    dir=unit(dir);V a=unit(cross(dir,std::abs(dir.z)<.9f?V{0,0,1}:V{1,0,0})),b=cross(dir,a);
    for(size_t i=0;i+1<prof.size();i++){
        float dr=prof[i+1].u-prof[i].u,dh=prof[i+1].v-prof[i].v,l=std::max(std::sqrt(dr*dr+dh*dh),1e-9f);
        auto at=[&](size_t q,int j){
            float h=TAU*(j%sides)/sides;V r=a*std::cos(h)+b*std::sin(h);
            return Vert{o+r*prof[q].u+dir*prof[q].v,unit(r*(dh/l)-dir*(dr/l)),{}};
        };
        for(int j=0;j<sides;j++){
            Vert p=at(i,j),q=at(i,j+1),r=at(i+1,j+1),t=at(i+1,j);
            s.smooth(p,q,r,m);s.smooth(p,r,t,m);
        }
    }
}
// Copies a local part into place. A mirrored basis is fine: smooth() fixes the winding from the normals.
inline void place(Scene& to,const Scene& part,V o,V x,V y,V z){
    auto put=[&](Vert a){return Vert{o+x*a.p.x+y*a.p.y+z*a.p.z,unit(x*a.n.x+y*a.n.y+z*a.n.z),a.uv};};
    for(auto& t:part.tris)to.smooth(put(t.a),put(t.b),put(t.c),t.mat);
}
inline std::vector<V> curve(const std::vector<V>& k,int per){    // Catmull-Rom through the points
    std::vector<V> r;int n=int(k.size());
    for(int i=0;i+1<n;i++)for(int j=0;j<per;j++){
        V a=k[std::max(i-1,0)],b=k[i],c=k[i+1],d=k[std::min(i+2,n-1)];float t=float(j)/per;
        r.push_back((b*2+(c-a)*t+(a*2-b*5+c*4-d)*(t*t)+(b*3-a-c*3+d)*(t*t*t))*.5f);
    }
    r.push_back(k.back());return r;
}
}
