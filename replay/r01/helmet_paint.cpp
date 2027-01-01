// Recover original per-triangle pigments before the neutral export override.
#include "pilot.cpp"
#include "rival.cpp"
#include <fstream>
using namespace rivalcar;
int main(int argc,char** argv) {
    if (argc!=2 || wheel_mount::lift()!=0.f) return 1;
    Scene donor, hero;
    pilot(donor,Pose{});
    {driver_head::HeroSeat seat;pilot(hero,Pose{});}
    const auto N=pilotrig::assets().helmet.f.size();
    for(int car : {44,14,27,31,10,20,28,55,9,18,8,2,35,11}){
        const auto& src=(car==44?hero:donor);
        Scene target;
        Look k;
        if(car!=44) k=look(car);
        std::vector<Piece> fragments;
        target.mats=car==44?src.mats:k.pal.mats;
        for(size_t i=0;i<N;++i){
            Tri t=src.tris.at(i);
            if(src.mats.at(t.mat).finish!=PAINT) continue;
            if(car==44){ target.tris.push_back(t);continue; }
            if(!onHelmet(centre(t)))throw std::logic_error("Not a helmet");
            for(auto v:{&t.a,&t.b,&t.c}){
                v->p=helmetLocal(v->p); v->n=helmetAxes(v->n);
            }
            cut(t,k.helmetArt,k.helmet,[&](const Pt&a,const Pt&b,const Pt&c,int m){
                fragments.push_back({int(i),a.b,b.b,c.b,m});
            });
        }
        if(car!=44)pieces(target,fragments,src.tris,0);
        stage::seat(target);
        std::ofstream out(std::string(argv[1])+"/"+std::to_string(car)+".bin",std::ios::binary);
        for(auto& tri:target.tris){
            for(auto v:{&tri.a,&tri.b,&tri.c}){
                const V p=v->p+V{3.725f,0,0};
                float xyz[]={p.x,p.y,p.z};
                out.write((const char*)xyz,sizeof xyz);
            }
            const Mat& m=target.mats.at(tri.mat);
            float data[]={m.color.x,m.color.y,m.color.z,m.rough,m.metal,m.coat};
            out.write((const char*)data,sizeof data);
        }
        if(!out || target.tris.size()<5000) return 4;
        std::cout<<"Source shell "<<car<<" "<<target.tris.size()<<std::endl;
    }
}
