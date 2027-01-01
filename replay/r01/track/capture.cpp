// CPU geometry only. No OptiX/CUDA/renderer implementation is compiled or linked.
// Keep bh_director.cpp's static assembly, including its architecture, plant and
// three-part spectator dictionaries, and capture the Scene additions instead.
#include "bridge.h"
#include "optix_api.h" // POD definitions: Instance and the 3x4 Xform
#include "bh_light.h"
#include "bh_sign.h"
#include "bh_motion.h"
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
constexpr double SNAPSHOT = 8.9; // t in the existing front-axle timing-line frame

// This is the geometry builders' Rz(yaw) Ry(-pitch) Rx(roll) convention.
Xform Xform::rigid(double x, double y, double z, double yaw, double pitch, double roll) {
    const double a=std::cos(yaw), b=std::sin(yaw), c=std::cos(pitch);
    const double d=std::sin(pitch), e=std::cos(roll), f=std::sin(roll);
    return {{a*c, -b*e-a*d*f,  b*f-a*d*e, x,
             b*c,  a*e-b*d*f, -a*f-b*d*e, y,
               d,        c*f,        c*e, z}};
}

static std::ofstream output(const fs::path& p) {
    std::ofstream f;
    f.exceptions(std::ios::failbit | std::ios::badbit);
    f.open(p, std::ios::binary | std::ios::trunc);
    return f;
}

struct SceneArchive {
    fs::path dir;
    std::ofstream catalog;
    std::string section;
    int next=0;
    std::uint64_t triangles=0, lights=0, placements=0;
    explicit SceneArchive(const fs::path& path) : dir(path), catalog(output(dir/"index.tmp")) {
        catalog<<"section\tmodel\tfile\ttriangles\tmaterials\tlights\n";
    }
    void begin(const std::string& name) { section=name; next=0; }
    int addScene(const Scene& scene) {
        if(scene.tris.empty() && scene.lights.empty()) throw std::runtime_error("Empty section "+section);
        int model=next++;
        const std::string file=section+"_"+std::to_string(model)+".bhs";
        // No palette binning, including far stands and plant colours.
        bridge::Options options;
        options.palette_threshold=0;
        bridge::write(scene, (dir/file).string(), options);
        triangles+=scene.tris.size();
        lights+=scene.lights.size();
        catalog<<section<<'\t'<<model<<'\t'<<file<<'\t'<<scene.tris.size()<<'\t'
               <<scene.mats.size()<<'\t'<<scene.lights.size()<<'\n';
        return model;
    }
    void instances(const std::vector<Instance>& set) {
        static_assert(sizeof(int)==4 && sizeof(double)==8);
        auto f=output(dir/(section+".xforms"));
        if(set.empty() || !next)throw std::runtime_error("Empty instance group "+section);
        for(const auto& i:set) {
            if(i.scene<0 || i.scene>=next || i.moving) throw std::runtime_error("Unexpected dynamic instance");
            for(double v:i.open.m) if(!std::isfinite(v))throw std::runtime_error("Nonfinite transform");
            // No struct padding: signed int32 model followed by twelve float64 values.
            f.write(reinterpret_cast<const char*>(&i.scene),4);
            f.write(reinterpret_cast<const char*>(i.open.m),12*8);
        }
        f.close();
        placements+=set.size();
        std::cout<<"ARCHIVE "<<section<<" models="<<next<<" instances="<<set.size()<<'\n';
    }
    void finish() {
        catalog.close();
        fs::rename(dir/"index.tmp",dir/"index.tsv");
        std::cout<<"ARCHIVE triangles="<<triangles<<" lights="<<lights<<" instances="<<placements<<'\n';
    }
};

// Only these three inline legacy iterators specify the sink's concrete type.
// optix_api.h was already included; adapt their argument, not the scene builders.
#define OptixRenderer SceneArchive
#include "bh_backlot.h"
#include "bh_env.h"
#undef OptixRenderer

namespace bh {
void track(Scene&);
void surface(Scene&);
void pit(Scene&);
void barrier(Scene&);
}

// Every head is identified in exactly the order of bh_light.cpp::light.
// Record ground intersections and directions independently of the USD writer.
static void floodSurvey(const Scene& bank, const fs::path& out) {
    auto f=output(out/"headings.tsv");
    f<<std::setprecision(10)
     <<"index\tmast\tx\ty\tz\tdx\tdy\tdz\tyaw_deg\tdown_deg\tground_x\tground_y\tground_z"
       "\twidth\theight\tr\tg\tb\n";
    size_t i=0;
    auto group=[&](const std::string& name,int n) {
        for(int j=0;j<n;j++,i++) {
            const Light& lamp=bank.lights.at(i);
            V p=lamp.p, d=unit(cross(lamp.u,lamp.v)), e=lamp.emission;
            if(!(d.z<-.02f && std::abs(len(d)-1)<1e-5f && len(lamp.u)>0 &&
                 len(lamp.v)>0 && std::min({e.x,e.y,e.z})>0))
                throw std::runtime_error("Invalid floodlight "+name);
            float t=(bh::ground(p.x,p.y)-p.z)/d.z;
            for(int step=0;step<8;step++) {
                V q=p+d*t;
                t+=(bh::ground(q.x,q.y)-q.z)/d.z;
            }
            const V q=p+d*t;
            if(!(t>0 && std::abs(q.z-bh::ground(q.x,q.y))<.003f))
                throw std::runtime_error("Floodlight misses terrain: "+name);
            f<<i<<'\t'<<name<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<p.z<<'\t'
             <<d.x<<'\t'<<d.y<<'\t'<<d.z<<'\t'<<std::atan2(d.y,d.x)*180/PI<<'\t'
             <<std::asin(std::clamp(-d.z,0.f,1.f))*180/PI<<'\t'
             <<q.x<<'\t'<<q.y<<'\t'<<q.z<<'\t'<<2*len(lamp.u)<<'\t'<<2*len(lamp.v)<<'\t'
             <<e.x<<'\t'<<e.y<<'\t'<<e.z<<'\n';
        }
    };
    for(const auto& m:bh::masts())group(m.id,m.rows*m.cols+m.extra);
    int k=0;
    for(const auto& a:bh::roofArms())group("PitRoof"+std::to_string(++k),a.rows*a.cols);
    if(i!=bank.lights.size())throw std::runtime_error("Unidentified lamp heads");
    f.close();

    // A repeatable *unoccluded* irradiance check, not a render or a lux reading.
    // Use the source floodlight angular model and the actual geometric areas.
    auto scan=output(out/"photometry.tsv");
    scan<<"station_m\tx\ty\tz\trelative_irradiance\n"<<std::setprecision(10);
    for(int station=-320;station<=1000;station+=5) {
        const V p=bh::road(station).p, normal=bh::groundNormal(p.x,p.y);
        double E=0;
        for(const auto& lamp:bank.lights) {
            V ray=p-lamp.p, A=cross(lamp.u,lamp.v);
            double cost=std::max(0.f,dot(unit(A),unit(ray)));
            double cosr=std::max(0.f,dot(normal,-unit(ray)));
            V e=lamp.emission;
            double Y=.2126*e.x+.7152*e.y+.0722*e.z;
            E+=Y*(.065+1.40*std::pow(cost,8))*4*len(A)*cost*cosr/dot(ray,ray);
        }
        if(!(std::isfinite(E) && E>0)) throw std::runtime_error("Unlit road station");
        scan<<station<<'\t'<<p.x<<'\t'<<p.y<<'\t'<<p.z<<'\t'<<E<<'\n';
    }
    scan.close();
    std::cout<<"SURVEY masts="<<bh::masts().size()<<" roof_arms="<<bh::roofArms().size()
             <<" lamp_heads="<<i<<" stations=265\n";
}

int main(int argc,char** argv) try {
    std::cout<<std::unitbuf;
    if(argc!=2)throw std::runtime_error("usage: capture output_directory");
    fs::path dir=argv[1];
    fs::create_directories(dir);
    SceneArchive archive(dir);
    auto assemble=[&](const std::string& name,void(*build)(Scene&)) {
        auto start=Clock::now();
        Scene s;
        build(s);
        archive.begin(name);
        if(name=="Floodlights")floodSurvey(s,dir);
        archive.addScene(s);
        std::cout<<"ARCHIVE "<<name<<" triangles="<<s.tris.size()<<" lights="<<s.lights.size()
                 <<" seconds="<<std::chrono::duration<double>(Clock::now()-start).count()<<'\n';
    };
    assemble("Circuit",bh::track);
    assemble("Pavement",bh::surface);
    assemble("Pits",bh::pit);
    assemble("Barriers",bh::barrier);
    bh::standPartsInstanced=true;
    assemble("StandLamps",bh::stands);
    archive.begin("Grandstands");
    archive.instances(bh::architecture(archive));
    assemble("Signage",bh::sign);
    assemble("Environment",bh::environment);
    assemble("Floodlights",bh::light);
    archive.begin("Foliage");
    archive.instances(bh::plants(archive));
    assemble("Display",[](Scene& s){bh::display(s,SNAPSHOT);});
    archive.begin("Spectators");
    std::vector<int> models(bh::fanModels(),-1);
    std::vector<Instance> people;
    auto cast=bh::fans(SNAPSHOT,[](double t){return bh::pose(44,t).pos;});
    // Generate each full fan model once on demand; release after serialization.
    bh::spectators(archive,models,people,cast,false);
    if(people.size()!=cast.size() || people.size()%3)throw std::runtime_error("Incomplete crowd");
    archive.instances(people);
    archive.finish();
    return 0;
} catch(const std::exception& e) {
    std::cerr<<"Track capture failed: "<<e.what()<<'\n';
    return 1;
}
