// Sakhir: two clocks, one world-space race. Frames are output in edit order.
// Input is geometry + numeric motion/camera data. There is no input image plate.
#include "stage.h"
#include "bh_people.h"
#include "bh_motion.h"
#include "bh_camera.h"
#include "bh_refract.h"
#include "bh_wet_take.h"
#include "bh_mist.h"
#include "bh_ejecta.h"
#include "bh_optics.h"
#include "bh_backlot.h"
#include "bh_split.h"
#include "bh_sign.h"
#include "bh_env.h"
#include "bh_onboard.h"
#include "rival_cars.h"
#include <future>
#include <filesystem>
#include <map>
#include <set>
#include <atomic>
#include <functional>
#include <thread>
namespace bh {
void track(Scene&);
void surface(Scene&);
void barrier(Scene&);
void stands(Scene&);
void pit(Scene&);
void light(Scene&);
void sign(Scene&);
void environment(Scene&);
}
namespace cut {
using Clock=std::chrono::steady_clock;
static double seconds(Clock::time_point start){return std::chrono::duration<double>(Clock::now()-start).count();}
static float setting(const char* n,float fallback){
    auto a=std::getenv(n);return a?std::stof(a):fallback;
}
struct Request {
    int f,w,spp;bool replay;double duration;float exposure;
};
using Entry=bh::split::Entry;
struct Director {
    OptixRenderer gpu;
    std::vector<Entry> roster;
    std::vector<int> scenery,people;
    std::vector<Instance> seats;
    std::vector<bh::Fan> extras;
    int boardId=-1,ad=-1;
    double t=0,cpu=0;
    Camera cam;
    int frame=-1;
    explicit Director(const std::vector<Request>& batch):gpu({}){
        roster.emplace_back();roster.back().number=44;
        std::set<int> seen{44};
        for(int id:bh::cars()){
            if(!seen.insert(id).second)continue;
            if(std::none_of(batch.begin(),batch.end(),[id](const Request& q){
                return bh::active(id,bh::raceTime(bts::picture(q.f),true));}))continue;
#ifdef BH_CABIN_TEST
            if((id==9 || id==18) && !rivalReady(id)){
                std::cout<<"TEST ONLY: distant trailing car not ready "<<id<<std::endl;continue;
            }
#endif
            if(!rivalReady(id))throw std::runtime_error("no matching model for car "+std::to_string(id));
            roster.emplace_back();roster.back().number=id;
        }
        auto assemble=[&](const char* name,void(*builder)(Scene&)){
            auto start=Clock::now();
            Scene s;builder(s);
            if(s.tris.empty()&&s.lights.empty())throw std::runtime_error(std::string("empty module ")+name);
            scenery.push_back(gpu.addScene(s));
            std::cout<<"SET "<<name<<" tris="<<s.tris.size()<<" lights="<<s.lights.size()<<" build="<<seconds(start)<<std::endl;
        };
        assemble("circuit",bh::track);assemble("pavement",bh::surface);
        assemble("pits",bh::pit);assemble("barriers",bh::barrier);
        bh::standPartsInstanced=true;
        assemble("grandstands",bh::stands);seats=bh::architecture(gpu);
        assemble("sponsors",bh::sign);
        assemble("environment",bh::environment);assemble("floodlights",bh::light);
        auto foliage=bh::plants(gpu);
        seats.insert(seats.end(),foliage.begin(),foliage.end());
        // Populate shared model dictionaries once before parallel reads.
        bh::split::warm(roster);
        people.assign(bh::fanModels(),-1);
    }
    void build(Request q){
        const auto start=Clock::now();
        if(!q.replay||q.f<0||q.f>=480)throw std::runtime_error("invalid wet replay slot");
        frame=q.f;t=bh::raceTime(bts::picture(q.f),true);
        const double dt=q.duration*bts::rate(q.f);
#ifdef BH_CABIN_TEST
        if(!q.replay)throw std::runtime_error("cabin QA requires replay");
        cam=bh::onboard(frame,t,dt);
#else
        cam=bh::lens(int(std::lround(bts::picture(frame))),t,dt,true);
#endif
        if(cam.parent!=(q.replay?1:-1) || !(cam.vfov>.0001f && cam.vfov<3.1f))throw std::runtime_error("bad lens parent or FOV");
        std::vector<std::function<void()>> todo;
        for(auto& e:roster){e.prepare(t,dt);e.tasks(todo);}
        todo.emplace_back([this]{extras=bh::fans(t,[](double t){return bh::pose(44,t).pos;});});
        // Deliberately spark-free on both sides of the isolated wet-road
        // experiment. The only particles in this take are ejected water.
        std::atomic<size_t> next{0};
        auto stripe=[&]{
            for(;;){size_t k=next.fetch_add(1);if(k>=todo.size())break;todo[k]();}
        };
        std::vector<std::future<void>> pool;
        for(int j=1;j<int(setting("BH_THREADS",10));++j)pool.emplace_back(std::async(std::launch::async,stripe));
        stripe();for(auto& w:pool)w.get();
        cpu=seconds(start);
    }
    void run(const std::vector<Request>& queue,const std::string& dir){
        std::future<void> ahead;std::set<int> refracted;
        for(size_t n=0;n<queue.size();++n){
            auto started=Clock::now();
            const auto q=queue[n];
            if(ahead.valid())ahead.get();else build(q);
            if(frame!=q.f)throw std::runtime_error("frame sequence error");
            const auto lens=cam;const auto now=t,prep=cpu,wait=seconds(started);
            const Pose car=roster.front().mid;
            const auto begin=Clock::now();
            std::vector<Instance> instances;
            instances.emplace_back(scenery.front());
            int count=0;
            for(auto& e:roster)if(e.live){
                ++count;e.install(gpu,instances);
                std::cout<<"CAR "<<frame<<' '<<e.number<<' '<<e.mid.pos.x<<' '<<e.mid.pos.y<<' '<<e.mid.pos.z<<' '<<e.mid.yaw
                    <<' '<<e.mid.speed<<' '<<e.mid.steer<<' '<<e.mid.gear<<' '<<e.mid.rpm<<' '<<e.mid.brake<<' '<<e.mid.throttle
                    <<' '<<e.mid.drs<<' '<<e.keys()<<'\n';
            }
            for(size_t k=1;k<scenery.size();++k)instances.emplace_back(scenery[k]);
            if(bh::displayKey(now)!=ad){
                Scene screen;bh::display(screen,now);
                if(boardId<0)boardId=gpu.addScene(screen);else gpu.updateScene(boardId,screen);
                ad=bh::displayKey(now);
            }
            instances.emplace_back(boardId);
            instances.insert(instances.end(),seats.begin(),seats.end());
            bh::spectators(gpu,people,instances,extras,n==0);
            const size_t crowd=extras.size()/3;
            gpu.setInstances(instances);
            const auto upload=seconds(begin);
            if(n>0 && n+1<queue.size())ahead=std::async(std::launch::async,[this,next=queue[n+1]]{build(next);});
            const double exposureTime=q.duration*bts::rate(q.f);
            const int sourceFrame=int(std::lround(bts::picture(q.f)));
            const float wet=bts::water(q.f);
            RenderSettings opt;opt.width=q.w;opt.height=q.w*9/16;opt.frame=1116+bts::output(q.f);
            opt.wetness=wet;
            opt.maxDepth=8;opt.exposure=q.exposure;opt.spp=q.spp;opt.passSpp=std::min(16,q.spp);
            opt.keepHdr=true;opt.timeOpen=now-exposureTime*.5;opt.timeClose=now+exposureTime*.5;
            if(!q.replay)opt.refraction=bh::refraction(bh::shot(q.f));
            if(opt.refraction.bend>0&&refracted.insert(bh::shot(q.f)).second)
                std::cout<<"SET refract shot "<<bh::shot(q.f)<<" from "<<q.f<<" bend "<<opt.refraction.bend<<std::endl;
            opt.skyHorizon={.0023f,.0045f,.0078f};opt.skyZenith={.0006f,.0011f,.0023f};
            Film film;gpu.render(lens,opt,film);
            if(n==0 && !film.unsmoothed.empty()){
                // Identical rays, exposure and optics. These guide passes never enter the film.
                film.hdr.swap(film.unsmoothed);
                glass::expose(film,q.replay?5:std::min(4,bh::shot(q.f)),q.f);
                if(!film.save(dir+"/raw.ppm"))throw std::runtime_error("raw audit");
                film.hdr.swap(film.unsmoothed);
                for(size_t k=0;k<film.albedo.size();k++)
                    film.rgb[k]=uint8_t(255.f*std::sqrt(std::clamp(film.albedo[k]*1.7f,0.f,1.f))+.5f);
                if(!film.save(dir+"/diffuse.ppm"))throw std::runtime_error("albedo audit");
            }
            if(wet>0.f){
                bh::mist(film,lens,now,exposureTime,wet);
                bh::ejecta(film,lens,now,exposureTime,wet);
            }
            glass::expose(film,5,sourceFrame);
            auto target=dir+"/"+stage::tag(q.f);
            if(!film.denoised||!film.save(target+".tmp.ppm"))throw std::runtime_error("unresolved output");
            std::filesystem::rename(target+".tmp.ppm",target+".ppm");
            std::cout<<"FRAME "<<q.f<<" t="<<now<<" wet="<<wet<<" source="<<bts::picture(q.f)
                     <<" shutter="<<exposureTime<<" cars="<<count<<" people="<<crowd<<" speed="<<car.speed*3.6
                     <<" gear="<<car.gear<<" fov="<<lens.vfov*180/PI<<" exp="<<q.exposure<<" spp="<<q.spp
                     <<" cpu="<<prep<<" wait="<<wait<<" build="<<upload<<" trace="<<film.traceSec
                     <<" denoise="<<film.denoiseSec<<" total="<<seconds(started)<<std::endl;
            if(n==0 && queue.size()>1 && std::getenv("BH_GATE")){
                std::string go;
                if(!(std::cin>>go)||go!="continue")throw std::runtime_error("unit not approved");
            }
        }
    }
};
}
int main(int argc,char**argv)try{
    std::cout<<std::unitbuf<<std::setprecision(8);
    if(argc!=3)throw std::runtime_error("usage: bahrain schedule output");
    std::ifstream plan(argv[1]);std::vector<cut::Request> queue;
    cut::Request q;
    while(plan>>q.f>>q.w>>q.spp>>q.replay>>q.duration>>q.exposure){
        if(q.w%16||q.w<320||q.spp<1||q.duration<=0||q.duration>.020001||q.exposure<=0)
            throw std::runtime_error("invalid exposure");
        queue.push_back(q);
    }
    if(!plan.eof() || queue.empty())throw std::runtime_error("bad queue");
    cut::Director director(queue);director.run(queue,argv[2]);
    return 0;
}catch(const std::exception& e){std::cerr<<"FATAL "<<e.what()<<std::endl;return 1;}
