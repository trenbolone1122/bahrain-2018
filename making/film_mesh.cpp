// Independent rotating inspection camera. Rebuild all visible geometry at the
// source instant; never interpolate the output images from the spin.
#define main singleInspection
#include "mesh.cpp"
#undef main
static float ramp(float x,float a,float b) {
    float t=clamp01((x-a)/(b-a)); return t*t*t*(10.f+t*(6.f*t-15.f));
}
static void take(int f){
    float orbit=ramp(f,-50,202),dive=ramp(f,125,222);
    float pan=ramp(f,195,437);
    float x=(f<190?0.f:f>210?float(f-200):(f-190.f)*(f-190.f)/40.f);
    float frame=1345.f+x;
    const Pose q=bh::pose(44,bh::raceTime(frame,true));
    float cut=ramp(f,165,214);
    closeup=cut>0;
    float theta=(.02f+1.02f*orbit)-1.42f*dive-.59f*pan;
    float pitch=.31f+.27f*orbit+.56f*dive+.122f*pan;
    center=mix(V{-1.614f,0,.313f},V{-1.29f+.035f*pan,.005f,.52f},dive);
    eye=unit(V{sin(theta)*cos(pitch),-cos(theta)*cos(pitch),sin(pitch)});
    scale=(568.f+100.f*orbit+45.f*sin(orbit*PI))*exp(1.405f*dive)*(1+.104f*pan);
    side=unit(cross(V{0,0,1},eye));up=cross(eye,side);
    fill(base.begin(),base.end(),P{});fill(focus.begin(),focus.end(),P{});
    module(body,q,1);module(aero,q,1);
    // Include all four wheels, including at the edges of the push-in.
    module(wheels,q,2);module(cockpit,q,3,true);
    {driver_head::HeroSeat mount;module(pilot,q,5,true);}
    for(int y=0;y<H;y++)for(int x=0;x<W;x++){
        int idx=y*W+x;
        float dx=(x-W*.5f)/W,dy=(y-H*.48f)/H;
        V bg=V{7,13,19}*(1.32f-1.45f*(dx*dx+dy*dy));
        V c=base[idx].z<-99?bg:shade(base,x,y)*1.48f;
        if(closeup){
            V under=c*.35f+bg*.42f;
            if(focus[idx].z>-99){
                V top=shade(focus,x,y);
                if(focus[idx].z>base[idx].z)c=top*1.48f;
                under=top*1.29f+(focus[idx].z<base[idx].z?under*.4f:V{});
            }
            c=mix(c,under,cut);
        }
        base[idx].color=c;
    }
    if(f>=204){arm(q,1);arm(q,-1);}
    // 4K visibility buffer, box integrated to native 1080. No upscaling.
    vector<unsigned char> out;out.reserve(W*H*3/4);
    for(int y=0;y<H;y+=2)for(int x=0;x<W;x+=2){
        auto p=&base[y*W+x]; V c=(p[0].color+p[1].color+p[W].color+p[W+1].color)*.25f;
        for(int i=0;i<3;i++)out.push_back(clamp(int(c[i]+.5f),0,255));
    }
    cerr<<"INSPECTION "<<f<<" "<<frame<<" "<<q.steer*180/PI<<" "<<q.gear<<" "<<q.speed*3.6<<endl;
    if(fwrite(out.data(),1,out.size(),stdout)!=out.size())throw runtime_error("write failed");
}
int main(int argc,char** argv){
    int a=stoi(argv[1]),b=stoi(argv[2]);int step=argc>3?stoi(argv[3]):1;
    for(int i=a;i<b;i+=step)take(i);
}
