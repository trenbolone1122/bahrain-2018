// Original motion clock, linkages of the fingers, and the unmodified three-part cast.
#define main cabin_main
#include "cabin.cpp"
#undef main
#include "bh_motion.h"
#include "bh_camera.h"
#include "bh_people.h"
Xform Xform::rigid(double x,double y,double z,double yaw,double pitch,double roll){
    const double a=cos(yaw), b=sin(yaw), c=cos(pitch), d=sin(pitch), e=cos(roll), f=sin(roll);
    return {{a*c,-b*e-a*d*f,b*f-a*d*e,x,b*c,a*e-b*d*f,-a*f-b*d*e,y,d,c*f,c*e,z}};
}
static void crowd(){
    double sec;
    std::vector<int> ids(bh::fanModels(),-1);int next=0;
    while(std::cin.read((char*)&sec,sizeof(double))){
        auto f=bh::fans(sec,[](double t){return bh::pose(44,t).pos;});
        number(f.size());
        for(const auto& p:f){
            int &k=ids.at(p.model); if(k<0) k=next++;
            number(k); output(p.transform.m,12);
        }
    }
}
static void paddle(){
    using namespace cockpit_artist;
    auto w=wheelFrame(0);auto &v=cache().paddle[0].tris;
    V pivot=w.d(-HINGE_X,0,HINGE_Z);
    number(v.size());output(&pivot,1);output(&w.y,1);output(&PULL,1);
    for(auto &t:v)for(auto &a:{t.a,t.b,t.c}){
        V p=w.d(a.p.x,a.p.y,a.p.z);output(&p,1);
    }
}
static void shift(){
    using namespace pilotrig;
    const auto steer=angles();std::vector<double> tc(steer.size());input(tc.data(),tc.size());
    Scene driver,arms;driver_head::HeroSeat hero;pilot(driver,{});
    auto &A=assets();int ids[ROLES]={};Sink sink{arms,ids};
    sleeve(sink,solve({},1),1);
    const size_t n=A.glove.f.size(), start=driver.tris.size()-2*(n+arms.tris.size());
    require(n==305593 && arms.tris.size()==85816,"wrong glove revision");
    Piece left(driver,start,start+n,GLOVE_L,false,1);
    for(size_t i=0;i<steer.size();++i){
        Pose q=bh::pose(44,bh::raceTime(tc[i]+1114.,true));
        q.steer=steer[i];
        float pull=q.paddleDown;
        auto h=solve(q,1,pull);auto free=solve(q,1,0);
        V j=h.pt(h.k.j[0][3]),rest=free.pt(free.k.j[0][3]);
        float delta=len(j-rest);
        output(&pull,1);output(&delta,1);number(q.gear);
        for(auto &pose:{free,h}){
            arms.tris.clear();hands(sink,A.glove,A.w,pose,true);
            require(arms.tris.size()==n,"changed glove mesh");
            left.write(arms,0,&q);
        }
    }
}
int main(int argc,char **argv)try{
    std::ios::sync_with_stdio(false);std::cin.tie(nullptr);
    std::string mode=argv[1];
    if(mode=="bind")return cabin_main(argc,argv);
    if(mode=="crowd")crowd();else if(mode=="paddle")paddle();else if(mode=="shift")shift();
    else throw std::runtime_error("expected bind, crowd, paddle or shift");
    return 0;
}catch(const std::exception &e){std::cerr<<e.what()<<std::endl;return 1;}
