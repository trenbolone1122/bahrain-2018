// CPU geometry check only. Sample which sightlines to a proposed screen
// intersect the source solids; no image, material evaluation or ray renderer.
// Build with g++ -std=c++17 -O1 -ffp-contract=off -ffunction-sections -pipe
// -Iapex -Isetup/bridge replay/r01/track/board_probe.cpp apex/scene.cpp
// apex/bh_barrier.cpp apex/bh_light.cpp apex/bh_env.cpp -Wl,--gc-sections -o probe
#include "bridge.h"
#include "bh_sign.cpp"   // access the actual private editionFace()
#include "bh_light.h"
#include <array>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <stdexcept>

namespace bh { void environment(Scene&); }

struct Screen {
    V c, right, normal;
    float width, height;
};

struct Sightlines {
    static constexpr int W = 960, H = 80;
    V eye;
    Screen screen;
    const float span, x0, z0;
    std::array<unsigned char,W*H> mask{}, total{};
    Sightlines(V e, Screen s) : eye(e), screen(s), span(dot(s.c-e,s.normal)),
        x0(dot(e-s.c,s.right)+s.width*.5f), z0(e.z-s.c.z+s.height*.5f) {}
    V project(V p) const {
        const V r = p-eye;
        float z = dot(r,screen.normal)/span;
        return {(x0*z+dot(r,screen.right))*(W/screen.width),
                (z0*z+r.z)*(H/screen.height), z};
    }
    static int clip(V *in, int n, V *out, float edge, float sign) {
        int m = 0;
        for (int i=0; i<n; ++i) {
            V a=in[i], b=in[(i+1)%n];
            bool ai=(a.z-edge)*sign>=0, bi=(b.z-edge)*sign>=0;
            if (ai) out[m++]=a;
            if (ai!=bi) out[m++]=mix(a,b,(edge-a.z)/(b.z-a.z));
        }
        return m;
    }
    void cover(V a, V b, V c) {
        a=a/a.z; b=b/b.z; c=c/c.z;
        const int u0=std::max(0,int(std::floor(std::min({a.x,b.x,c.x}))));
        const int u1=std::min(W-1,int(std::floor(std::max({a.x,b.x,c.x}))));
        const int v0=std::max(0,int(std::floor(std::min({a.y,b.y,c.y}))));
        const int v1=std::min(H-1,int(std::floor(std::max({a.y,b.y,c.y}))));
        b=b-a; c=c-a;
        const float det=b.x*c.y-c.x*b.y;
        if (std::abs(det)<1e-8f) return;
        for (int v=v0; v<=v1; ++v) for (int u=u0; u<=u1; ++u) {
            float x=u+.5f-a.x, y=v+.5f-a.y;
            float r=(x*c.y-y*c.x)/det, s=(b.x*y-b.y*x)/det;
            if (r>=0 && s>=0 && r+s<=1) total[v*W+u]=mask[v*W+u]=1;
        }
    }
    void check(const Tri& t) {
        V a=project(t.a.p), b=project(t.b.p), c=project(t.c.p);
        if ((a.z>=1 && b.z>=1 && c.z>=1) || (a.z<=0 && b.z<=0 && c.z<=0) ||
            (a.x<0 && b.x<0 && c.x<0) || (a.y<0 && b.y<0 && c.y<0) ||
            (a.x>W*a.z && b.x>W*b.z && c.x>W*c.z) ||
            (a.y>H*a.z && b.y>H*b.z && c.y>H*c.z)) return;
        V q[8]={a,b,c}, temp[8];
        int m=clip(q,3,temp,.00001f,1);
        m=clip(temp,m,q,.999995f,-1);
        for (int j=1;j+1<m;++j) cover(q[0],q[j],q[j+1]);
    }
    void report() {
        auto fraction=[](const auto& t, int u0, int u1, int v0, int v1) {
            int hit=0;
            for(int j=v0;j<v1;++j)for(int i=u0;i<u1;++i)hit+=t[j*W+i];
            return hit*100./((u1-u0)*(v1-v0));
        };
        std::cout<<" obstructed_pct="<<fraction(mask,0,W,0,H)
                 <<" all_pct="<<fraction(total,0,W,0,H)
                 <<" all_text_pct="<<fraction(total,510,910,24,56)
                 <<" all_wheels_pct="<<fraction(total,75,464,6,75);
        mask.fill(0);
    }
};

int main(int argc, char** argv) try {
    if (argc!=7 && argc!=8) throw std::runtime_error("probe X Y Z yaw width height [scratch]");
    const float angle=std::stof(argv[4])*PI/180;
    Screen dest{{std::stof(argv[1]),std::stof(argv[2]),std::stof(argv[3])},
                {std::cos(angle),std::sin(angle),0},{std::sin(angle),-std::cos(angle),0},
                std::stof(argv[5]),std::stof(argv[6])};
    Sightlines s4({636.523987f,-131.914001f,5.106f},dest);
    Sightlines s5({603.713989f,-875.942017f,25.534f},dest);
    const auto q=bh::sg::editionFace();
    const V center=bh::lift(q.o);
    std::cout<<std::setprecision(10)<<"source "<<center.x<<" "<<center.y<<" "<<center.z
             <<" right "<<q.r.x<<" "<<q.r.y<<" facing "<<q.n.x<<" "<<q.n.y<<"\n";
    auto onBoard=[&](const V& v) {
        V a=v-center;
        return std::abs(dot(a,q.r))<=11.126f && a.z>=-1.141f && a.z<=.791f &&
               dot(a,q.n)>=-.154f && dot(a,q.n)<=.001f;
    };
    for (auto make : {bh::sign, bh::barrier, bh::environment, bh::light}) {
        const char* name=make==bh::sign?"Signage":make==bh::barrier?"Barriers":
                         make==bh::environment?"Environment":"Floodlights";
        Scene scene;
        make(scene);
        Scene cut;
        cut.mats=scene.mats;
        cut.textures=scene.textures;
        std::map<int,int> matches;
        for (auto& t:scene.tris) {
            if (make==bh::sign && onBoard(t.a.p) && onBoard(t.b.p) && onBoard(t.c.p)) {
                matches[t.mat]++;
                cut.tris.push_back(t);
            } else {
                s4.check(t); s5.check(t);
            }
        }
        if (make==bh::sign) {
            std::cout<<"Selected "<<cut.tris.size()<<" triangles";
            for (auto [id,n]:matches) std::cout<<" material "<<id<<":"<<n;
            std::cout<<"\n";
            if (argc==8) {
                // Include two unrelated triangles per batched material as a
                // control for the non-destructive USD split. Never export the set.
                for (auto& [id,n]:matches) {
                    int k=0;
                    for (auto& t:scene.tris) if(t.mat==id && !onBoard(t.a.p)) {
                        cut.tris.push_back(t);
                        if (++k==2) break;
                    }
                }
                namespace fs = std::filesystem;
                fs::path root=argv[7];
                auto save=[&](const Scene& s,const char* file) {
                    if (fs::exists(root/file)) throw std::runtime_error("Existing output");
                    bridge::write(s,(root/file).string());
                };
                save(cut,"Signage.bhs");
                Scene display;
                bh::display(display,8.9);
                save(display,"Display.bhs");
            }
        }
        std::cout<<std::setprecision(5)<<name<<" S4"; s4.report();
        std::cout<<" S5"; s5.report();
        std::cout<<"\n";
    }
    return 0;
} catch (const std::exception& e) {
    std::cerr<<e.what()<<"\n";
    return 1;
}
