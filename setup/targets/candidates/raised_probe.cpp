// Read-only CPU geometry check. Reuse the track team's exact sightline grid.
// Compile as documented in raised.md. No assets, USD or images are emitted.
#define main unused_board_probe_main
#include "../../../replay/r01/track/board_probe.cpp"
#undef main

int main() {
    const V orig{636.523987f,-131.914001f,5.106f};
    const V raised{636.973987f,-131.264001f,5.426f};
    const float a = -23.21f * PI / 180;
    const Screen board{{761.10f,51.46f,4.62f},{std::cos(a),std::sin(a),0},
                       {std::sin(a),-std::cos(a),0},24.74f,1.88f};
    Sightlines old(orig,board), alt(raised,board);
    const auto q = bh::sg::editionFace();
    const V center = bh::lift(q.o);
    auto cabinet = [&](V v) {
        const V d = v-center;
        return std::fabs(dot(d,q.r))<=11.126f && d.z>=-1.141f && d.z<=.791f &&
               dot(d,q.n)>=-.154f && dot(d,q.n)<=.001f;
    };
    std::cout<<std::setprecision(7)<<"Ground "<<bh::ground(raised.x,raised.y)
             <<" above ground "<<raised.z-bh::ground(raised.x,raised.y)<<"\n";
    for (const V& p:bh::barrierLine("T2_INNER"))
        if (p.y>-152 && p.y<-112)
            std::cout<<"T2 inner "<<p.x<<" "<<p.y<<" "<<p.z<<"\n";
    int removed=0;
    for (auto make : {bh::sign,bh::barrier,bh::environment,bh::light}) {
        Scene scene;
        make(scene);
        for (const auto& t:scene.tris) {
            if (make==bh::sign && cabinet(t.a.p) && cabinet(t.b.p) && cabinet(t.c.p)) {
                ++removed;
                continue;
            }
            old.check(t);
            alt.check(t);
        }
        const char* name=make==bh::sign?"Signage":make==bh::barrier?"Barriers":
                         make==bh::environment?"Environment":"Floodlights";
        std::cout<<name<<" zoom"; old.report();
        std::cout<<" raised"; alt.report();
        std::cout<<"\n";
    }
    std::cout<<"Excluded old cabinet: "<<removed<<" triangles\n";
    return removed==530 ? 0 : 1;
}
