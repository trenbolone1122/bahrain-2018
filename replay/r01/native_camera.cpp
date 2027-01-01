// The two original Apex entry points. OVRTX traces the scene and supplies
// float32 HDR. There is no image lookup, pre-tonemapped input or second LUT.
#include "bh_optics.h"
#include "bh_onboard.h"
#include "bh_camera.h"
#include <iostream>

namespace optics {
using sh::F2;
#define FN static inline
#include "lens_only.h"
#undef FN
// The OVRTX sensor is 40% larger in each dimension at unchanged pixel
// density. Project the extra field into the original 1920 x 1080 gate.
// Use only HDR samples traced by OVRTX, not borders or reflected pixels.
void resolve(Film& dst, int frame) {
    const auto cam=bh::onboard(frame,0,.0095);
    constexpr int W=2688,H=1512;
    std::vector<float> hdr(3*W*H);
    if(!std::cin.read(reinterpret_cast<char*>(hdr.data()),hdr.size()*sizeof(float)))
        throw std::runtime_error("short OVRTX overscan");
    const float aspect=1920.f/1080.f;
    for(int y=0;y<1080;y++)for(int x=0;x<1920;x++){
        auto local=[&](float dx,float dy) {
            auto q=undistort(f2(((x+dx)/1920*2-1)*aspect,1-(y+dy)/1080*2),cam.k1,cam.k2);
            return f2(W*.5f-.5f+540*q.x,H*.5f-.5f-540*q.y);
        };
        auto c=local(.5f,.5f);
        // Increase quadrature only where the old gate compresses a
        // progressively larger source pixel footprint into one pixel.
        const float r2=(c.x-W*.5f)*(c.x-W*.5f)+(c.y-H*.5f)*(c.y-H*.5f);
        const int N=r2<250000?1:(r2<1100000?2:4);
        float* rgb=&dst.hdr[3*(1920*y+x)];
        for(int v=0;v<N;v++)for(int u=0;u<N;u++){
            F2 s=N==1?c:local((u+.5f)/N,(v+.5f)/N);
            int i=int(floorf(s.x)),j=int(floorf(s.y));
            if(i<0||j<0||i+1>=W||j+1>=H)throw std::runtime_error("undersized gate");
            float a=s.x-i,b=s.y-j;
            const float* p=hdr.data()+3*(W*j+i);
            for(int k=0;k<3;k++)
                rgb[k]+=((1-b)*((1-a)*p[k]+a*p[3+k])+b*((1-a)*p[3*W+k]+a*p[3*W+3+k]))/(N*N);
        }
    }
}
}

// Evaluate only the unobstructed environment: no surfaces, texture lookups
// or secondary paths. Foreground occlusion is handled by the renderer.
struct OpenAir {
    bool closest(sh::F3,sh::F3,float,float,sh::Hit&)const{return false;}
    sh::F3 texture(int,sh::F2,float)const{throw std::logic_error("surface");}
    sh::F3 visible(sh::F3,sh::F3,float)const{throw std::logic_error("shadow");}
    float lapTime()const{return 0.f;}
};

int main(int argc,char** argv) try {
    std::ios::sync_with_stdio(false);
    if(argc==3 && std::string(argv[1])=="carbon"){
        // Evaluate the original CARBON_ surface on a metric patch, rather
        // than painting a diagonal pattern or resampling the broadcast.
        int n=std::stoi(argv[2]);
        if(n!=4096) throw std::runtime_error("4K patch required");
        sh::Material m{};
        m.finish=sh::CARBON_;m.color={1,1,1};m.rough=.54f;m.coat=.08f;m.tex=-2;
        sh::Hit h{};h.Ng=h.Ns={0,0,1};h.dPdu={1,0,0};
        sh::Sampler sampler(0,0,0,0);
        OpenAir air;
        std::vector<uint8_t> scan(n*6);
        auto byte=[](float v){return uint8_t(std::clamp(v*255.f+.5f,0.f,255.f));};
        for(int y=0;y<n;y++){
            for(int x=0;x<n;++x){
                h.uv={.128f*(x+.5f)/n,.128f*(n-y-.5f)/n};
                auto q=sh::prepare(m,h,{0,0,1},.128f/n,0,air,sampler);
                auto a=scan.data()+x*6;
                a[0]=byte(q.N.x*.5f+.5f);a[1]=byte(q.N.y*.5f+.5f);a[2]=byte(q.N.z*.5f+.5f);
                // UsdPreviewSurface has no independent warp/weft roughness.
                // Sample the original two-axis lobe along the hoop.
                a[3]=byte(sh::lobeRough(q,{0,1,0}));
                a[4]=byte(q.diff.x);
                a[5]=byte(q.f0.x/.05f);
            }
            std::cout.write((const char*)scan.data(),scan.size());
        }
        return !std::cout;
    }
    if(argc==3 && std::string(argv[1])=="dome"){
        int h=std::stoi(argv[2]);
        if(h<64||h>8192) throw std::runtime_error("invalid dome resolution");
        sh::World w{};
        w.skyHorizon={.0023f,.0045f,.0078f};
        w.skyZenith={.0006f,.0011f,.0023f};
        sh::Sampler sampler(0,0,0,0);
        OpenAir air;
        for(int y=0;y<h;++y){
            float a=PI*(y+.5f)/h;
            auto L=sh::tracePath(w,air,{0,0,1.119851f},{std::sin(a),0,std::cos(a)},0,sampler).L;
            std::cout.write((const char*)&L,3*sizeof(float));
        }
        return !std::cout;
    }
    if(argc!=4 || (std::string(argv[1])!="expose" && std::string(argv[1])!="gate")) throw std::runtime_error("expected optical operation");
    int f=std::stoi(argv[2]);
    if(f<0||(f>1060&&f<1114)||f>1552)throw std::runtime_error("outside dry race edit");
    Film film;
    film.exposure=std::stof(argv[3]);film.width=1920;film.height=1080;
    size_t cells=film.width*film.height;
    // glass::expose validates Film buffer sizes but reads only HDR, not depth.
    film.hdr.resize(cells*3);film.rgb.resize(cells*3);film.depth.resize(cells);
    if(std::string(argv[1])=="gate")optics::resolve(film,f);
    else if(!std::cin.read((char*)film.hdr.data(),cells*3*sizeof(float)))
        throw std::runtime_error("incomplete shutter average");
    glass::expose(film,bh::shot(f),f);
    std::cout.write((const char*)film.rgb.data(),film.rgb.size());
    return !std::cout;
} catch(const std::exception& e) {
    std::cerr<<e.what()<<'\n';return 1;
}
