// Use the normal, verified PhysX interpolation and Apex chip paths. The
// replay needs the impact bursts as well as the skid sparks. Integrate
// in the moving camera's own coordinates; do not integrate a trail twice.
#define BH_ONBOARD_EXPOSURE
#include "capture.cpp"

int main(int argc,char** argv) try {
    using namespace bh;
    const bool track=argc==2 && std::string(argv[1])=="--trackside";
    std::ios::sync_with_stdio(false);
    std::cin.tie(nullptr);
    int64_t spec[2];
    read(spec,2);
    if (spec[0]<2 || spec[0]>100000 || spec[1]<1 || spec[1]>(track?1061:439))
        throw std::runtime_error("Invalid replay dimensions");
    ticks.resize(spec[0]);
    traffic=true;
    read(ticks.data(),ticks.size());
    for (int i=0;i<spec[1];++i) {
        Key stamp;
        Xform a,b;
        read(&stamp,1);
        double duration=.0095;
        if(track) read(&duration,1);
        else { read(a.m,12); read(b.m,12); }
        if (stamp.frame<0 || stamp.frame>(track?1060:438) || duration<=0 || duration>.02 ||
            std::abs(raceTime((track?0.:1114.)+stamp.frame,!track)-stamp.t)>1.e-5)
            throw std::runtime_error("Mismatched replay exposure");
        Scene scene;
        if(track) sparks(scene,stamp.t,duration);
        else sparksRiding(scene,stamp.t,duration,a,b);
        int32_t size[2]={int32_t(scene.mats.size()),int32_t(scene.tris.size())};
        std::cout.write((const char*)size,sizeof(size));
        for(const auto& m:scene.mats)std::cout.write((const char*)&m.emit,sizeof(V));
        struct Data {int32_t band;V a,b,c;};
        static_assert(sizeof(Data)==40);
        std::vector<Data> data;
        data.reserve(scene.tris.size());
        for(const auto& t:scene.tris)data.push_back({t.mat,t.a.p,t.b.p,t.c.p});
        std::cout.write((const char*)data.data(),data.size()*sizeof(Data));
        if(!std::cout)throw std::runtime_error("Incomplete output");
    }
    return 0;
} catch(const std::exception& e) {
    std::cerr<<"Replay exposure: "<<e.what()<<'\n';
    return 1;
}
