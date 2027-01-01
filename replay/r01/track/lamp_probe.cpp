// CPU-only line-of-sight check; no rendering, exports, renderer, or USD needed.
// g++ -O2 -std=c++17 -ffp-contract=off -pipe -Iapex replay/r01/track/lamp_probe.cpp apex/scene.cpp -o lamp_probe
// Pass world-space eye XYZ. Each bank is built in isolation; this is a local
// housing/visor obstruction estimate, not a whole-environment visibility test.
#include "bh_light.cpp"
#include <iostream>
#include <iomanip>

static bool blocked(V origin, V eye, const std::vector<Tri>& tris){
    // Ignore invisible bridge emitter proxies, and stop just short of the eye.
    const V ray=unit(eye-origin);
    const float limit=len(eye-origin);
    for(const Tri& t:tris){
        if(t.mat!=0)continue;
        const V a=t.b.p-t.a.p,b=t.c.p-t.a.p,p=cross(ray,b);
        const float det=dot(a,p);
        if(std::abs(det)<1.e-9f)continue;
        const V v=origin-t.a.p;
        const float u=dot(v,p)/det;
        if(u<0||u>1)continue;
        const V q=cross(v,a);
        const float w=dot(ray,q)/det;
        if(w<0||u+w>1)continue;
        const float d=dot(b,q)/det;
        if(d>.0001f&&d<limit)return true;
    }
    return false;
}

int main(int argc,char** argv){
    if(argc!=4){std::cerr<<"usage: lamp_probe eye_x eye_y eye_z\n";return 2;}
    const V eye{std::stof(argv[1]),std::stof(argv[2]),std::stof(argv[3])};
    const bh::Kit kit{}; // all non-light solids use material zero
    std::cout<<std::setprecision(9)<<"bank,x,y,z,facing,open,width,height\n";
    auto survey=[&](const std::string& name,auto build){
        Scene s;
        s.mat({.5f,.5f,.5f});
        build(s);
        for(const Light& lamp:s.lights){
            const V p=lamp.p;
            const float facing=dot(unit(cross(lamp.u,lamp.v)),unit(eye-p));
            int count=0;
            constexpr int N=5;
            if(facing>0)for(int x=0;x<N;++x)for(int y=0;y<N;++y){
                V q=p+lamp.u*((2*x+1.f)/N-1)+lamp.v*((2*y+1.f)/N-1);
                count+=!blocked(q,eye,s.tris);
            }
            std::cout<<name<<','<<p.x<<','<<p.y<<','<<p.z<<','<<facing<<','
                     <<float(count)/(N*N)<<','<<2*len(lamp.u)<<','<<2*len(lamp.v)<<'\n';
        }
    };
    for(const auto& m:bh::masts())survey(m.id,[&](Scene& s){bh::mast(s,kit,m);});
    int i=0;
    for(const auto& arm:bh::roofArms()){
        survey("PitRoof"+std::to_string(i+1),[&](Scene& s){bh::roofArm(s,kit,arm,i);});
        ++i;
    }
}
