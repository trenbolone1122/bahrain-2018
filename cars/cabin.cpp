// Onboard-only point cache. Use the *same* builders as the static W09 capture;
// no texture IO, scene regeneration, CUDA, render code or changes to apex/.
// Each process reads WHEEL_Z once, so the bind audit and the lowered pose are
// deliberately separate invocations. Binary pipes keep all intermediate data
// out of the project and the shared volume.
#include "parts.h"
#include "pilot.cpp"
#include "cockpit.cpp"
#include <numeric>

namespace {
using U = std::uint32_t;
using garage::require;
constexpr V SEAT{.32f, 0, 0};
constexpr U COLUMN=0, SUIT=1, GLOVE_L=2, ARM_L=3, GLOVE_R=4, ARM_R=5, COUNT=6;
constexpr V axis() { return {-0.9961946981f, 0, -0.0871557427f}; }

template<class T> void output(const T* p, size_t n) {
    std::cout.write(reinterpret_cast<const char*>(p), n*sizeof(T));
}
void number(U i) { output(&i,1); }
template<class T> void input(T* p, size_t n) {
    std::cin.read(reinterpret_cast<char*>(p), n*sizeof(T));
}
U count() { U n; input(&n,1); return n; }
std::vector<float> angles() {
    U n=count();
    require(n && n<=100000, "bad angle count");
    std::vector<float> a(n);
    input(a.data(),n);
    for (float v : a) require(std::isfinite(v) && std::abs(v)<=3.491f,"steer outside fitted range");
    return a;
}

// Position witnesses used to bound interpolation error. Match the geometry
// cache's frame: the steering-wheel frame, not the car frame. The forearm and
// glove use the same rigid parent motion even at sub-tick shutter evaluations.
void landmarks() {
    auto keys=angles();
    for (size_t i=0;i<keys.size();++i) {
        Pose q{}; q.steer=keys[i];
        std::vector<V> points;
        auto add=[&](V p) {
            points.push_back(rot(p-wheel_mount::centre(),axis(),-q.steer));
        };
        for (int side : {1,-1}) {
            auto h=pilotrig::solve(q,side);
            auto& r=h.arm;
            add(r.S); add(r.E); add(r.W);
            add(r.S-r.axisIn*pilotsleeve::LEAD);
            add(r.S+r.B*.059f); add(r.E+r.B*.045f);
            add(r.E-r.axisIn*.062f); add(r.E+r.axisOut*.062f);
            V dorsal=rot(h.dir(pilotrig::glove::E1),h.bendAxis,h.bend);
            V across=cross(r.axisOut,dorsal);
            for (float t : {pilotsleeve::HEM,pilotsleeve::END}) {
                V c=r.W-r.axisOut*t;
                add(c); add(c+dorsal*.036f); add(c+across*.050f);
            }
            for (auto& finger : h.k.j) for (auto p : finger) add(h.pt(p));
        }
        if (!i) number(points.size());
        output(points.data(),points.size());
    }
}

// Bind by *corner*, not by vertex ID. A coincident UV or hard edge can weld
// differently at a new lift. The source chunk/material order and face order
// are invariant, and the corresponding unmodified points are verified first.
using Block=std::vector<U>;
struct Piece {
    std::vector<Block> lookup;

    Piece(const Scene& src, size_t first, size_t last, U part, bool bind, U stride) {
        Scene local;
        local.mats=src.mats; local.textures=src.textures;
        local.tris.assign(src.tris.begin()+first,src.tris.begin()+last);
        bridge::detail::Palette palette(local,bridge::Options{}.palette_threshold);
        std::vector<Block> groups(palette.groups.size()), blocks;
        for (U i=0;i<local.tris.size();++i)
            groups.at(palette.groupOf.at(local.tris[i].mat)).push_back(i);
        const U limit=bridge::Options{}.chunk_faces;
        for (auto& g : groups) {
            for (U start=0;start<g.size();start+=limit) {
                Block b;
                for (U j=start;j<std::min<U>(start+limit,g.size());j+=stride) b.push_back(g[j]);
                blocks.emplace_back(std::move(b));
            }
        }
        if (bind) {
            require(wheel_mount::lift()==0.f,"bind must use the captured zero lift");
            V delta=garage::ORIGIN;
            if (part==GLOVE_L || part==GLOVE_R) delta=-garage::COLUMN;
            if (part==ARM_L || part==ARM_R)
                delta=-(pilotrig::solve({},part==ARM_L?1:-1).arm.S+SEAT);
            for (auto& t : local.tris) {
                garage::move(t,SEAT); garage::move(t,delta);
            }
            number(blocks.size());
            bridge::detail::Block b;
            for (auto& rows : blocks) {
                b.reset(rows.size());
                for (auto row : rows) b.append(local.tris[row]);
                number(rows.size()); number(b.points.size());
                output(b.points.data(),b.points.size()); output(b.normals.data(),b.normals.size());
                output(b.indices.data(),b.indices.size());
            }
        } else {
            require(count()==blocks.size(),"changed material count");
            for (auto& rows : blocks) {
                require(count()==rows.size(),"changed material face count");
                U n=count();
                require(n>0 && n<=3*rows.size(),"bad vertex count");
                Block map(n); input(map.data(),n);
                for (U& c : map) c=3*rows.at(c/3)+c%3;
                lookup.emplace_back(std::move(map));
            }
        }
    }
    void write(const Scene& src, size_t base, const Pose* pose=nullptr) const {
        V ax=axis();
        float a=pose?-pose->steer:0, c=std::cos(a), s=std::sin(a);
        auto local=[&](V v){return v*c+cross(ax,v)*s+ax*(dot(ax,v)*(1-c));};
        const V pivot=wheel_mount::centre();
        std::vector<V> pn;
        for (auto& block : lookup) {
            size_t n=block.size(); pn.resize(2*n);
            for (size_t i=0;i<n;++i) {
                U k=block[i]; const auto& t=src.tris.at(base+k/3);
                const Vert& v=k%3==0?t.a:k%3==1?t.b:t.c;
                V normal=dot(v.n,v.n)<1.e-20f ? unit(cross(t.b.p-t.a.p,t.c.p-t.a.p)) : v.n;
                pn[i]=pose ? local(v.p-pivot) : v.p+SEAT+garage::ORIGIN;
                pn[n+i]=pose ? local(normal) : normal;
            }
            output(pn.data(),pn.size());
        }
    }
};

// Check the actual 132-sided rings from pilotrig::sleeve, not just the
// mathematical wrist target. The hollow cuff runs from 36 to 86 mm behind
// the wrist; the suit should finish 44 mm behind it, inside that opening.
struct Fit {
    float maxLengthError=0, minOverlap=1, maxRatio=0;
    void check(const Scene& s, size_t start, const pilotrig::Hand& h) {
        using namespace pilotrig;
        const Arm& r=h.arm;
        maxLengthError=std::max({maxLengthError,std::abs(len(r.E-r.S)-LU),std::abs(len(r.W-r.E)-LF)});
        V back=rot(h.dir(glove::E1),h.bendAxis,h.bend), lateral=cross(r.axisOut,back);
        constexpr int NS=280, NC=132;
        for (int j=NS-2;j>=NS-25;--j) {
            for (int k=0;k<NC;++k) {
                const auto& tri=s.tris.at(start+2*(j*NC+k));
                // Corner C is the point at (j + 1, k + 1) in either winding.
                V d=(dot(tri.b.p-r.E,r.axisOut)>dot(tri.c.p-r.E,r.axisOut)?tri.b.p:tri.c.p)-r.W;
                float depth=-dot(d,r.axisOut);
                if (j==NS-2) {
                    require(std::abs(depth-pilotsleeve::END)<.00001f,"sleeve does not end inside cuff");
                    minOverlap=std::min(minOverlap,glove::TEND-depth);
                }
                if (depth>glove::TEND) continue;
                float x=dot(d,back)/(glove::ra(depth)-glove::WALL);
                float y=dot(d,lateral)/(glove::rb(depth)-glove::WALL);
                maxRatio=std::max(maxRatio,std::hypot(x,y));
            }
        }
        require(maxLengthError<.00001f && minOverlap>.0419f && maxRatio<1.001f,
                "arm length, sleeve depth or cuff fit check failed");
    }
};

void geometry(bool bind,U stride) {
    using namespace pilotrig;
    std::vector<float> keys=bind?std::vector<float>{}:angles();
    Scene column,driver,arms;
    auto m=cockpit_artist::materials(column);
    cockpit_artist::cowl(column,m);
    driver_head::HeroSeat hero;
    pilot(driver,{});
    auto& A=assets();
    int ids[ROLES]={};
    Sink sink{arms,ids};
    sleeve(sink,solve({},1),1);
    size_t cloth=arms.tris.size(), gloveN=A.glove.f.size(), pair=cloth+gloveN;
    size_t start=driver.tris.size()-2*pair;
    require(column.tris.size()==8896 && start-A.helmet.f.size()==164988 &&
            cloth==85816 && gloveN==305593,"not the captured W09 cockpit revision");
    std::vector<Piece> pieces;
    pieces.emplace_back(column,0,column.tris.size(),COLUMN,bind,stride);
    pieces.emplace_back(driver,A.helmet.f.size(),start,SUIT,bind,stride);
    for (size_t i : {0,1}) {
        size_t offset=start+i*pair;
        pieces.emplace_back(driver,offset,offset+gloveN,GLOVE_L+2*i,bind,stride);
        pieces.emplace_back(driver,offset+gloveN,offset+pair,ARM_L+2*i,bind,stride);
    }
    if (bind) return;
    pieces[COLUMN].write(column,0);
    pieces[SUIT].write(driver,A.helmet.f.size());
    driver=Scene{}; column=Scene{};
    arms.tris.reserve(pair);
    Fit fit;
    for (float key : keys) {
        Pose q{}; q.steer=key;
        for (int i : {0,1}) {
            int side=i?-1:1;
            arms.tris.clear();
            Hand h=solve(q,side);
            hands(sink,A.glove,A.w,h,side==1);
            sleeve(sink,h,side);
            require(arms.tris.size()==pair,"moving topology changed");
            fit.check(arms,gloveN,h);
            pieces[GLOVE_L+2*i].write(arms,0,&q);
            pieces[ARM_L+2*i].write(arms,gloveN,&q);
        }
    }
    output(&fit.maxLengthError,1); output(&fit.minOverlap,1); output(&fit.maxRatio,1);
}

// A sparse shell/control point set for the projection-only CPU check. No
// images, paint, identity data, or local asset files are involved.
void projections() {
    driver_head::HeroSeat hero;
    auto head=pilotrig::head({});
    auto& vertices=pilotrig::assets().helmet.v;
    std::vector<V> shell,wheel;
    for (size_t i=0;i<vertices.size();i+=67)
        shell.push_back(head.pt(vertices[i].p)+SEAT+garage::ORIGIN);
    Scene controls;
    auto m=cockpit_artist::materials(controls);
    cockpit_artist::wheelStatic(controls,m);
    auto f=cockpit_artist::wheelFrame(0);
    for (size_t i=0;i<controls.tris.size();i+=41) {
        V p=controls.tris[i].a.p;
        wheel.push_back(f.d(p.x,p.y,p.z));
    }
    number(shell.size()); output(shell.data(),shell.size());
    number(wheel.size()); output(wheel.data(),wheel.size());
}
}

int main(int argc, char** argv) try {
    std::ios::sync_with_stdio(false); std::cin.tie(nullptr);
    std::cin.exceptions(std::ios::badbit|std::ios::failbit);
    std::cout.exceptions(std::ios::badbit|std::ios::failbit);
    std::string mode=argc>1?argv[1]:"";
    U stride=argc>2?std::stoul(argv[2]):1;
    require(stride>0 && stride<=262144,"bad fixture stride");
    if (mode=="landmarks") landmarks();
    else if (mode=="bind" || mode=="pose") geometry(mode=="bind",stride);
    else if (mode=="projection") projections();
    else throw std::runtime_error("expected landmarks, bind, pose or projection");
    std::cout.flush();
    return 0;
} catch (const std::exception& e) {
    std::cerr<<"cabin: "<<e.what()<<'\n'; return 1;
}
