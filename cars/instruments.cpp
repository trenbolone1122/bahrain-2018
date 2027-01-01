// Sample only the original, unmodified live instruments. All dimensions,
// pages, glyphs, gauges, colour swatches and shift-lamp optics are theirs.
// No graphics API, camera response, image, external font, or telemetry input.
#include "cockpit.cpp"
#include "bh_motion.h"
#include <iostream>
#include <stdexcept>
#include <iomanip>

namespace {
using namespace cockpit_artist;
using U = uint32_t;
using B = uint8_t;
constexpr U FIRST = 1114, N = 439;
enum Role : B { Base, Navy, Grid, White, Dim, Pale, Cyan, Green, Mint, Purple, Dull,
                Off, Red, Blue, Count, Hidden=255 };
void check(bool ok, const char* why) { if (!ok) throw std::runtime_error(why); }
template<class T> void write(const T* p, size_t n) {
    std::cout.write(reinterpret_cast<const char*>(p),n*sizeof(T));
}
struct Sample { double t, speed, rpm, throttle, brake, ax, gear, page, red, blue, visible; };
struct Edit { U frame, face; V p[3]; };
static_assert(sizeof(Edit)==44 && sizeof(Sample)==88 && sizeof(Vert)==32);

// Match cockpit_artist::append, stage::seat and cars/model.cpp. The steering
// parent supplies both the live rotation and the lower seat mount. Do not
// apply the fitted steering angle or the cockpit translation a second time.
Tri local(Tri t) {
    static const Frame f=wheelFrame(0);
    for (Vert* v : {&t.a,&t.b,&t.c}) {
        v->p=f.p(v->p.x,v->p.y,v->p.z);
        v->p.x+=.32f;
        v->p=v->p-(f.o+V{.32f,0,0});
        v->n=unit(f.d(v->n.x,v->n.y,v->n.z));
    }
    return t;
}
bool same(V a,V b) { return a.x==b.x && a.y==b.y && a.z==b.z; }
bool moved(const Tri& t,const Tri& prev) {
    return !same(t.a.p,prev.a.p) || !same(t.b.p,prev.b.p) || !same(t.c.p,prev.c.p);
}
bool sameSurface(const Vert& v,const Vert& w) {
    return len(v.n-w.n)<2.e-5f && v.uv.u==w.uv.u && v.uv.v==w.uv.v;
}
void sample(bool probe) {
    check(wheel_mount::lift()==0.f,"the frozen wheel was captured at lift zero");
    Scene fixed,live;
    const Mats m=materials(fixed);
    const int slots[Count]={m.lcd,m.lcdNavy,m.lcdGrid,m.lcdWhite,m.lcdDim,m.lcdPale,
        m.lcdCyan,m.lcdGreen,m.lcdMint,m.lcdPurple,m.lcdDull,m.ledOff,m.ledRed,m.ledBlue};
    auto role=[&](int mat) -> B {
        for (B i=0;i<Count;++i) if (mat==slots[i]) return i;
        throw std::runtime_error("unexpected instrument material");
    };
    float palette[Count][9];
    for (int i=0;i<Count;++i) {
        const auto& a=fixed.mats.at(slots[i]);
        check(a.finish==PLAIN && a.tex==-1,"unexpected emissive material type");
        for (int c=0;c<3;++c) {palette[i][c]=a.color[c];palette[i][3+c]=a.emit[c];}
        palette[i][6]=a.rough; palette[i][7]=a.metal; palette[i][8]=a.coat;
    }
    // The static backing shares no glyph triangles. The unlit marshalling and
    // switch lamps share ledOff with the live row: preserve their exact prefix.
    wheelStatic(fixed,m);
    std::vector<Tri> frozen;
    for (auto& t : fixed.tris) if (t.mat==m.lcd || t.mat==m.ledOff) frozen.push_back(local(t));
    U prefix=frozen.size();
    Pose neutral{}; neutral.gear=8; neutral.rpm=10850; neutral.throttle=1;
    wheelLive(live,m,neutral);
    for (auto& t : live.tris) frozen.push_back(local(t));
    U faces=live.tris.size();
    std::vector<B> bind;
    for (const auto& t : frozen) bind.push_back(role(t.mat));
    std::vector<B> states(faces*N,Hidden),seen(faces,0);
    std::vector<Tri> first(frozen.begin()+prefix,frozen.end()),last=first;
    std::vector<Edit> edits;
    std::array<Sample,N> readings{};
    for (U frame=0;frame<N;++frame) {
        const double now=bh::raceTime(FIRST+frame,true);
        const Pose pose=bh::pose(44,now);
        live.tris.clear();
        wheelLive(live,m,pose);
        check(live.tris.size()==faces,"live wheel topology changed");
        const int page=now<PAGE_FIGURES?1:now<PAGE_BLOCKS?3:now<PAGE_NEXT?0:2;
        auto [red,blue]=shiftLamps(pose.gear,pose.throttle>=.98f);
        U active=0;
        for (U i=0;i<faces;++i) {
            const auto& t=live.tris[i];
            B r=role(t.mat);
            check(r>=Off?bind[prefix+i]>=Off:bind[prefix+i]==r,"glyph material drift");
            // wheelLive parks inactive alternatives *behind* the physical
            // screen. Suppress them, never their scene-facing counterparts.
            if (r<Off) {
                check(t.a.p.z==t.b.p.z && t.b.p.z==t.c.p.z,"nonplanar LCD slot");
                if (t.a.p.z<LCD_Z) continue;
                check(t.a.p.z>LCD_Z,"glyph at backing depth");
            }
            ++active;
            states[N*i+frame]=r;
            auto current=local(t);
            const auto& src=frozen[prefix+i];
            check(sameSurface(current.a,src.a) && sameSurface(current.b,src.b) &&
                  sameSurface(current.c,src.c),"live UV/normal changed");
            if (!seen[i]) { first[i]=current; seen[i]=1; }
            else if (moved(current,last[i])) {
                check(r==White || r==Pale,"unexpected moving glyph or lamp");
                edits.push_back({frame,i,{current.a.p,current.b.p,current.c.p}});
            }
            last[i]=current;
        }
        readings[frame]={now,pose.speed,pose.rpm,pose.throttle,pose.brake,pose.ax,
                         double(pose.gear),double(page),double(red),double(blue),double(active)};
        if (probe && (frame==0 || frame==166 || frame==218 || frame==286 || frame==340 ||
                      frame==438 || readings[frame-1].gear!=pose.gear || readings[frame-1].page!=page)) {
            std::cout<<frame<<"  t="<<std::setprecision(8)<<now<<" page="<<page
                     <<" gear="<<pose.gear<<" kph="<<std::lround(3.6f*pose.speed)<<" rpm="<<pose.rpm
                     <<" lamps="<<red<<"/"<<blue<<" visible="<<active<<'\n';
        }
    }
    if (probe) {
        std::cout<<"Static="<<prefix<<" live="<<faces<<" bar triangle updates="<<edits.size()<<'\n';
        for (U i=0;i<Count;++i) std::cout<<i<<":"<<std::count(bind.begin(),bind.end(),B(i))<<" ";
        std::cout<<'\n'; return;
    }
    const U header[]={1,N,Count,prefix,faces,U(edits.size())};
    write(header,6); write(palette,Count); write(readings.data(),N);
    write(bind.data(),bind.size());
    for (auto& t : frozen) {write(&t.a,1);write(&t.b,1);write(&t.c,1);}
    for (auto& t : first) {write(&t.a.p,1);write(&t.b.p,1);write(&t.c.p,1);}
    write(states.data(),states.size()); write(edits.data(),edits.size());
}
}

int main(int argc,char** argv) try {
    std::ios::sync_with_stdio(false);
    std::cout.exceptions(std::ios::badbit|std::ios::failbit);
    sample(argc==2 && std::string(argv[1])=="--probe");
    std::cout.flush(); return 0;
} catch(const std::exception& e) {
    std::cerr<<"instruments: "<<e.what()<<'\n'; return 1;
}
