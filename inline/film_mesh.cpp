// The world is paused on source image 522. The arm controls alone illustrate
// the ensuing steering movement. Hold the close camera for 75 exposures.
#define main singleInspection
#include "mesh.cpp"
#undef main
static float ramp(float x,float a,float b){
    float t=clamp01((x-a)/(b-a));return t*t*t*(10.f+t*(6.f*t-15.f));
}
static void take(int f){
    float z=f<=56?float(f):f<=131?57.f:188.f-f;
    float push=ramp(z,0,57),aim=ramp(z,0,32),turn=ramp(z,8,54),cut=ramp(z,31,51),bones=ramp(z,43,55);
    const double t=bh::raceTime(522,false);
    Pose fixed=bh::pose(44,t),q=fixed;
    // Bring the controls from the matched position to the T1 steering
    // sample at the beginning of the insert. Ease the hands back on pullout.
    float moving=ramp(f,31,57)*(1-ramp(f,132,168));
    float frame=1354.f+moving*(std::clamp(float(f-57),0.f,74.f)+55.f);
    Pose steer=bh::pose(44,bh::raceTime(frame,true));
    q.steer=steer.steer;q.paddleDown=steer.paddleDown;q.paddleUp=steer.paddleUp;
    q.frontL=steer.frontL;q.frontR=steer.frontR;
    const Camera lens=bh::lens(522,t,0,false);
    V v=unit(lens.eye-lens.target);
    auto local=[&](V a){return rot(rot(rot(a,{0,0,1},-q.yaw),{0,1,0},q.pitch),{1,0,0},-q.roll);};
    V view=local(v),origin=local(lens.eye-q.pos-V{0,0,q.heave});
    V target{-1.57f,0,.39f},end{-1.265f,.00f,.520f};
    float along=dot(origin-target,view);
    V axis=origin-view*along;
    float az0=atan2f(view.x,-view.y);
    if(az0<0)az0+=2*PI;
    float theta=az0+(-.71f-az0)*turn;
    float p0=asinf(view.z),pitch=p0+(1.16f-p0)*ramp(z,10,53);
    center=mix(mix(axis,target,aim),end,ramp(z,28,54));
    eye=unit(V{sin(theta)*cos(pitch),-cos(theta)*cos(pitch),sin(pitch)});
    float start=1080.f/(tanf(lens.vfov*.5f)*along);
    scale=start*exp(logf(2490.f/start)*push);
    side=unit(cross(V{0,0,1},eye));up=cross(eye,side);
    closeup=cut>0;
    fill(base.begin(),base.end(),P{});fill(focus.begin(),focus.end(),P{});
    module(body,q,1);module(aero,q,1);module(wheels,q,2);
    module(cockpit,q,3,true);
    {driver_head::HeroSeat mount;module(pilot,q,5,true);}
    for(int y=0;y<H;y++)for(int x=0;x<W;x++){
        const int j=y*W+x;
        V c=base[j].z<-99?V{}:shade(base,x,y)*1.52f;
        if(closeup){
            V under=c*.248f;
            if(focus[j].z>-99){
                V top=shade(focus,x,y);
                if(focus[j].z>base[j].z)c=top*1.52f;
                under=top*1.42f+(focus[j].z<base[j].z?under*.34f:V{});
            }
            c=mix(c,under,cut);
        }
        base[j].color=c;
    }
    if(bones>0){
        if(bones<1)for(size_t j=0;j<base.size();j++)focus[j].color=base[j].color;
        arm(q,1);arm(q,-1);
        if(bones<1)for(size_t j=0;j<base.size();j++)base[j].color=mix(focus[j].color,base[j].color,bones);
    }
    vector<unsigned char> out;out.reserve(W*H*3/4);
    for(int y=0;y<H;y+=2)for(int x=0;x<W;x+=2){
        auto p=&base[y*W+x];V c=(p[0].color+p[1].color+p[W].color+p[W+1].color)*.25f;
        for(int i=0;i<3;i++)out.push_back(clamp(int(c[i]+.5f),0,255));
    }
    cerr<<"INSPECTION "<<f<<" "<<frame<<" "<<q.steer*180/PI<<" "<<q.gear<<" "<<q.speed*3.6<<" "<<scale<<endl;
    if(fwrite(out.data(),1,out.size(),stdout)!=out.size())throw runtime_error("write failed");
}
int main(int argc,char** argv){
    if(argc==2){for(int n:{0,15,24,32,40,49,57,93,131})take(n);return 0;}
    for(int i=stoi(argv[1]);i<stoi(argv[2]);i++)take(i);
}
