// Read the dry fit through its public API. No rendering, CUDA or timing service.
// This is reference motion for a controller, NOT a vehicle simulation or telemetry.
#include "bh_camera.h"
#include "bh_motion.h"
#include "bh_track.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace bh { void surface(Scene&); }

namespace {
constexpr std::array<int,4> cars{44,14,31,27};
constexpr int count = bh::WIPE_COVER_FIRST;
constexpr double start = -4., stop = 18.65;
constexpr double envelope = 5.65;   // shared nominal length; not contact detection
static_assert(count == 1094 && bh::CLIP_FPS == 50.);

struct Csv {
    FILE *f;
    explicit Csv(const char* path) : f(std::fopen(path,"wb")) {
        if (!f) throw std::runtime_error(std::string("open: ") + path);
    }
    void close() {
        bool failed = std::ferror(f);
        int result = std::fclose(f);
        f = nullptr;
        if (failed || result) throw std::runtime_error("CSV write failed");
    }
    ~Csv() { if(f) std::fclose(f); }
};

// bh::place's first-order estimate is adequate on the straight. Near the
// hairpin, refine the nearest horizontal station: a 25 cm coarse interval
// otherwise causes a few centimetres of stair-stepping on the inside line.
bh::Place station(int car,double t,V p) {
    auto q=bh::place(car,t);
    auto along=[&](double s) {
        auto r=bh::road(s);
        return double(p.x-r.p.x)*r.forward.x + double(p.y-r.p.y)*r.forward.y;
    };
    for(int k=0;k<5;++k) {
        const double v=along(q.s);
        if(std::abs(v)<.000025) break;
        const double slope=(along(q.s+.05)-along(q.s-.05))/.1;
        if(slope>=-.03) throw std::runtime_error("ambiguous road station");
        q.s -= std::clamp(v/slope,-.25,.25);
    }
    auto r=bh::road(q.s);
    q.d = double(p.x-r.p.x)*r.left.x + double(p.y-r.p.y)*r.left.y;
    return q;
}

struct Fit {
    Pose p;
    bh::Place r;
    Fit(int car,double t) : p(bh::pose(car,t)),r(station(car,t,p.pos)) {}
};

// A blank picture number means a fitted event is in the short broadcast cut.
std::string picture(double t) {
    double a = t*bh::CLIP_FPS + bh::FINISH_FRAME, b = t*bh::CLIP_FPS + bh::LIVE_ZERO;
    if (a < 0 || b > count-1 || (a>305 && b<306)) return {};
    return std::to_string(a<=305 ? a : b);
}

void event(FILE* f,const char* label,double t,int a,int b) {
    const Fit x(a,t), y(b,t);
    std::fprintf(f,"%s,%.7f,%s,%d,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n",
        label,t,picture(t).c_str(),a,b,x.r.s,y.r.s,x.r.d,y.r.d,x.r.s-y.r.s,x.r.d-y.r.d,
        std::hypot(x.p.pos.x-y.p.pos.x,x.p.pos.y-y.p.pos.y),x.p.speed,y.p.speed);
}

void targets(int hz) {
    if(hz != 120 && hz != 240) throw std::runtime_error("expected 120 or 240 Hz");
    const auto span = bh::motionRange();
    if(start < span.first || stop > span.second) throw std::runtime_error("fit does not cover interval");
    Csv out("chassis.csv"), ev("crossings.csv");
    std::fputs("tick,time,car,x,y,z,yaw,pitch,roll,speed,steer,gear,frontL,frontR,throttle,brake,ax,ay,heave,rpm,spinF,spinR,s,d,nx,ny\n",out.f);
    std::fputs("event,time,frame,car_a,car_b,s_a,s_b,d_a,d_b,ds_a_minus_b,dd_a_minus_b,axle_range_xy,v_a,v_b\n",ev.f);
    std::array<double,4> last{}, now{};
    for(int tick=0; tick<=std::lround((stop-start)*hz); ++tick) {
        const double t = start + double(tick)/hz;
        for(int j=0;j<4;++j) {
            const int car = cars[j];
            if(!bh::active(car,t)) throw std::runtime_error("inactive target");
            const Fit fit(car,t);
            const auto& p = fit.p;
            const V n = bh::groundNormal(p.pos.x,p.pos.y);
            now[j] = fit.r.s;
            std::fprintf(out.f,"%d,%.9f,%d,%.4f,%.4f,%.5f,%.7f,%.6f,%.6f,%.4f,%.6f,%d,%.6f,%.6f,"
                        "%.4g,%.4g,%.5g,%.5g,%.6f,%.0f,%.3f,%.3f,%.3f,%.3f,%.5g,%.5g\n",
                tick,t,car,p.pos.x,p.pos.y,p.pos.z,p.yaw,p.pitch,p.roll,p.speed,p.steer,p.gear,p.frontL,p.frontR,
                p.throttle,p.brake,p.ax,p.ay,p.heave,p.rpm,p.spinF,p.spinR,fit.r.s,fit.r.d,n.x,n.y);
        }
        if(tick) for(int j=0;j<4;++j) {
            // Crossings use road station, never screen-space occlusion. Keep re-passes.
            auto crossing = [&](int k,double threshold,const char* tag) {
                const double before = last[j] - (k<0 ? 0 : last[k]) - threshold;
                const double after = now[j] - (k<0 ? 0 : now[k]) - threshold;
                if ((before<0) == (after<0)) return;
                double lo=t-1./hz, hi=t;
                for(int n=0;n<22;++n) {
                    double mid=(lo+hi)/2;
                    double value=Fit(cars[j],mid).r.s - (k<0 ? 0 : Fit(cars[k],mid).r.s) - threshold;
                    ((value<0)==(before<0) ? lo : hi)=mid;
                }
                int a=cars[j], b=k<0 ? 44 : cars[k];
                if(k>=0) {
                    if(threshold==0) { if(after<0) std::swap(a,b); }
                    else {
                        tag = (std::abs(before+threshold) > std::abs(after+threshold)) ? "overlap_in" : "overlap_out";
                        if(threshold<0) std::swap(a,b);
                    }
                }
                event(ev.f,tag,(lo+hi)/2,a,b);
            };
            crossing(-1,0,"timing_line"); crossing(-1,bh::S_START,"grid_start");
            crossing(-1,661.,"divider"); crossing(-1,bh::S_T1,"turn1");
            crossing(-1,bh::S_T2,"turn2"); crossing(-1,bh::S_T3,"turn3");
            for(int k=j+1;k<4;++k)
                for(double length : {-envelope,0.,envelope}) crossing(k,length,"axles_level");
        }
        last=now;
    }
    out.close(); ev.close();
}

void vec(FILE* f,V v) { std::fprintf(f,",%.9g,%.9g,%.9g",v.x,v.y,v.z); }

void cameras(char** plan) {
    Csv out("cameras.csv"), gaps("gaps.csv");
    std::fputs("frame,shot,time,shutter,eye_x,eye_y,eye_z,target_x,target_y,target_z,up_x,up_y,up_z,vfov,focus,focal_px,"
        "open_eye_x,open_eye_y,open_eye_z,open_target_x,open_target_y,open_target_z,"
        "close_eye_x,close_eye_y,close_eye_z,close_target_x,close_target_y,close_target_z,"
        "open_time,close_time,linear_exposure,lens_radius,picture_time\n",out.f);
    std::fputs("frame,shot,time,car,x,y,z,s,d,ds_to_44,dd_to_44,speed,axle_floor_u_px,axle_floor_v_px\n",gaps.f);
    for(int i=0;i<count;++i) {
        int shot = bh::shot(i);
        if(shot>=bh::ONBOARD) throw std::runtime_error("replay frame in export");
        const double dt = std::stod(plan[shot*2]), gain = std::stod(plan[shot*2+1]);
        const double t = bh::raceTime(i,false);
        const Camera c = bh::lens(i,t,0.,false), blur = bh::lens(i,t,dt,false);
        if (c.parent!=-1 || blur.parent!=-1 || dt<=0 || dt>.02) throw std::runtime_error("invalid camera");
        const double fx = 540./std::tan(c.vfov*.5);
        std::fprintf(out.f,"%d,S%d,%.5f,%.5f",i,shot+1,t,dt);
        vec(out.f,c.eye); vec(out.f,c.target); vec(out.f,c.up);
        std::fprintf(out.f,",%.9g,%.9g,%.10g",c.vfov,c.focus,fx);
        vec(out.f,blur.eye); vec(out.f,blur.target); vec(out.f,blur.eyeClose); vec(out.f,blur.targetClose);
        std::fprintf(out.f,",%.6f,%.6f,%.4g,%.9g,%.2f\n",t-.5*dt,t+.5*dt,gain,c.lensRadius,i/bh::CLIP_FPS);
        // A compact, human-readable table for figure/ground checks. No visibility claims.
        if(i%50 && i!=1093 && i!=272 && i!=383 && i!=475 && i!=496 && i!=534 && i!=548 &&
           i!=560 && i!=612 && i!=640 && i!=664 && i!=696 && i!=718 && i!=821 &&
           i!=826 && i!=833 && i!=838 && i!=868 && i!=895 && i!=969 && i!=990 && i!=998 &&
           i!=1016 && i!=bh::SHOT_START[shot] && i+1!=bh::SHOT_START[shot+1]) continue;
        const V forward=unit(c.target-c.eye), right=unit(cross(forward,c.up)), up=cross(right,forward);
        auto anchor=Fit(44,t).r;
        for(int n:cars) {
            const Fit fit(n,t);
            const V p=fit.p.pos, d=p-c.eye;
            std::fprintf(gaps.f,"%d,S%d,%.4f,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f",
                        i,shot+1,t,n,p.x,p.y,p.z,fit.r.s,fit.r.d,fit.r.s-anchor.s,fit.r.d-anchor.d,fit.p.speed);
            if(dot(forward,d)>0)
                std::fprintf(gaps.f,",%.2f,%.2f\n",960.+fx*dot(right,d)/dot(forward,d),540.-fx*dot(up,d)/dot(forward,d));
            else std::fputs(",,\n",gaps.f);
        }
    }
    out.close(); gaps.close();
}

// Native binary is piped to NumPy on the same machine. The portable artifact is road.npz.
void roadMesh() {
    using Point=std::array<float,3>;
    using Face=std::array<int32_t,3>;
    std::vector<Point> points;
    std::vector<Face> faces;
    std::vector<uint8_t> kind;
    auto face=[&](int a,int b,int c,int tag) {
        faces.push_back({a,b,c}); kind.push_back(uint8_t(tag));
    };
    // Every sixth lateral vertex of bh_track.cpp's 60-column road; same diagonals.
    // Half-metre rows around T1-3. Coarsen only the straight parts. Continue to
    // a narrow apron so rays do not fall through below a kerb's tapered edge.
    constexpr int C=10, stride=C+3;
    for(int k=-760;k<=2400;++k) {
        const double s=.5*k;
        if((s<580 || s>980) && k%2) continue;
        if(s>=-194 && s<=300 && k%4) continue;
        const auto r=bh::road(s);
        const int row=int(points.size());
        for(int j=-1;j<=C+1;++j) {
            float d=-(r.wr+.12f)+(r.wl+r.wr+.24f)*(std::clamp(j,0,C)*6)/60;
            bool apron=j<0 || j>C;
            // The inside normals converge in the runoff at T1. Taper only
            // this support extension, never the racing surface or the kerb.
            const float inset=std::clamp(float((std::abs(s-722)-7)/9),0.f,1.f);
            if(apron) d+=(j<0 ? -1.f-2.f*inset : 3.f);
            V p=r.p+r.left*d;
            points.push_back({p.x,p.y,bh::ground(p.x,p.y)-(apron ? .008f:0.f)});
        }
        if(row) for(int j=0;j<stride-1;++j) {
            int a=row+j-stride,b=row+j,tag=(!j || j==stride-2) ? 2 : 0;
            face(a+1,a,b,tag); face(a+1,b,b+1,tag);
        }
    }
    Scene surf;
    bh::surface(surf);
    // Only kerbs carry ROADPAINT with UV=world XY. Exclude the vertical skirt
    // and off-section faces; retain the actual top geometry, including tapers.
    std::map<Point,int> used;
    auto index=[&](V p) {
        const Point q{p.x,p.y,p.z};
        auto r=used.emplace(q,int(points.size()));
        if(r.second) points.push_back(q);
        return r.first->second;
    };
    auto curb=[](const Vert& v){return v.uv.u==v.p.x && v.uv.v==v.p.y;};
    for(const Tri& t:surf.tris) {
        if(surf.mats[t.mat].finish!=ROADPAINT || !curb(t.a) || !curb(t.b) || !curb(t.c)) continue;
        const V a=t.a.p,b=t.b.p,c=t.c.p;
        if(std::min({a.x,b.x,c.x}) < -380 || unit(cross(b-a,c-a)).z<.6f) continue;
        const int i=index(a),j=index(b),k=index(c);
        face(i,j,k,1);
    }
    const uint32_t sizes[2]={uint32_t(points.size()),uint32_t(faces.size())};
    static_assert(sizeof(Point)==12 && sizeof(Face)==12);
    if(std::fwrite(sizes,sizeof(sizes),1,stdout)!=1 ||
       std::fwrite(points.data(),sizeof(Point),points.size(),stdout)!=points.size() ||
       std::fwrite(faces.data(),sizeof(Face),faces.size(),stdout)!=faces.size() ||
       std::fwrite(kind.data(),1,kind.size(),stdout)!=kind.size() || std::fflush(stdout))
        throw std::runtime_error("road mesh pipe failed");
}
}

int main(int argc,char** argv) try {
    if(argc!=12) throw std::runtime_error("usage: export HZ [shutter gain]x5; run build.sh");
    targets(std::stoi(argv[1]));
    cameras(argv+2);
    roadMesh();
    return 0;
} catch(const std::exception& e) {
    std::fprintf(stderr,"%s\n",e.what());
    return 1;
}
