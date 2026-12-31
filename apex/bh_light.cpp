// Bahrain floodlights: masts, lamp heads, pit-roof arms and the light they give.
// Mast positions fit the clip through the project's solved cameras: the straight from the opening shot (live frames 4-300, about 1 px),
// the pit exit and Turn 1 from the onboard (frames 1100-1430, about 15-30 px). S8, S11-S14, T1, D2, D3, D5, D6, Q5, F4, F6, F7 and the masts after Turn 2
// keep feet read from undated aerial imagery. F1-F7 and S1 keep the heights above z = 0 fitted in that shot; the rest rise with the ground. Depth along the view is the weakest number, 3-10 m near and up to 30 m for F1-F5.
// Strengths are balanced for the renderer's floodlight beam, .065 + 1.40 cos^8 off axis, which it applies above radiance 700.
// Fixture detail, lamp aim and brightness are authored to match the clip; no lamp schedule for this circuit is public.
#include "bh_light.h"
#include <string_view>
namespace bh{
const std::vector<Mast>& masts(){
    static const std::vector<Mast> list{
        // Turn 15 and the run to the main straight, outside
        {"F7",-449.2f,-141.5f,20.85f,4,3,1,2.2f},{"F6",-474.3f,-105.4f,21.86f,4,3,1,1.45f},{"F5",-468.f,-62.6f,28.03f,4,3,1,1.15f},{"F4",-531.6f,-3.6f,35.85f,5,4,2,4.5f},
        {"F1",-451.7f,63.4f,46.75f,5,4,2,4.5f},{"F2",-388.8f,55.1f,43.99f,5,4,2,2.15f},{"F3",-350.6f,45.4f,31.26f,5,3,1,4.15f},
        // grandstand side of the main straight
        {"S1",-273.2f,35.f,28.81f,4,3,1,3.6f},{"S2",-219.9f,34.4f,27.79f,4,3,1,2.9f},{"S3",-170.8f,34.f,27.3f,4,3,1,1.35f},{"S4",-127.2f,34.3f,26.7f,4,3,1,1.65f},
        {"S5",-76.9f,32.2f,26.5f,4,3,1,1.55f},{"S6",-36.1f,32.2f,25.7f,4,3,1,1.2f},{"S7",15.8f,32.6f,26,4,3,1,1.6f},{"S8",384.7f,33.4f,26,4,3,1,1.65f},
        {"S9",457.5f,38.f,26.2f,4,3,1,1.7f},{"S10",492.3f,33.1f,26.2f,4,3,1,1.8f},{"S11",565.9f,24.5f,20.7f,4,3,1,1.38f},{"S12",612.6f,24.5f,20.5f,4,3,1,1.9f},
        {"S13",658.8f,24.5f,20.5f,4,3,1,1.62f},{"S14",704.8f,24.5f,20.5f,4,3,1,1.46f},{"T1",784.8f,18.4f,31.5f,5,4,2,1.48f},
        // pit side
        {"Q0",-100.7f,-28.1f,20.5f,3,3,0,0.9f},{"Q1",-171.8f,-27.8f,26.2f,5,3,3,1.15f},{"Q2",-127.7f,-28.f,26.3f,5,3,3,0.8f},{"Q3",-74.2f,-27.2f,25.6f,5,3,3,0.85f},
        {"Q4",-31.f,-27.3f,25,5,3,3,0.8f},{"Q5",403.9f,-31.1f,28,5,3,3,1.35f},{"E1",480.7f,-28.4f,21.8f,4,3,1,0.9f},{"E0",440.9f,-28.9f,21.3f,4,3,1,1.6f},{"E2",527.f,-26.1f,18.4f,4,3,1,1.485f},{"E3",563.3f,-50.3f,29.9f,4,3,1,2.4255f},
        // Turns 1 and 2. N1, N2 and N3 are the pair and the single bank seen ahead in the onboard; N2 and N3 also fit frames 868 and 885, where N3 shows two rows. N3 is fitted
        // about 4 m in front of the mapped wall; its foot is not visible in the clip
        {"D4",775.f,-60.5f,31.5f,5,4,1,1.2f},{"N1",775.5f,20.8f,12.4f,2,2,0,2},{"N2",811.4f,17.6f,14.5f,3,3,0,2},{"N3",806.8f,-29.5f,15.6f,2,4,0,1.6f},{"D2",627.1f,-118.1f,28,5,3,1,1.4f},{"D3",649.f,-164.7f,28,5,3,1,0.6f},{"D5",732.9f,-87.7f,29.8f,5,3,1,3.6f},{"D6",725.2f,-145.6f,27.5f,5,3,1,1.5f},
        {"B1",669.9f,-197.8f,26,4,3,1,0.7f},{"B2",656.9f,-226.f,26,4,3,1,1.2f},{"B3",625.1f,-277.6f,36,5,4,2,1},{"B4",579.3f,-302.3f,37,5,4,2,0.55f},
        // outside of Turn 3 and the climb to Turn 4
        {"A1",733.1f,-208.6f,25,4,4,0,1.2f},{"A2",731.9f,-263.f,24,4,4,0,1.365f},{"A3",730.f,-308.2f,24,4,4,0,1.521f},{"A4",715.5f,-352.6f,24,4,4,0,1.638f},
        {"A5",702.7f,-399.3f,23,4,4,0,1.404f},{"A6",695.5f,-444.8f,22,4,4,0,1.404f},{"A7",687.3f,-491.3f,22,4,4,0,1.404f},{"A8",678.f,-538.2f,22,4,4,0,1.287f},
        {"A9",670.2f,-584.2f,21,4,4,0,1.209f},{"A10",666.3f,-632.7f,21,4,4,0,1.365f},{"A11",658.f,-677.9f,21,4,4,0,1.17f},{"A12",650.f,-723.9f,22,4,4,0,1.014f},
        {"A13",643.3f,-769.9f,28,5,4,1,0.8f},{"A14",635.7f,-843.5f,37,5,4,2,2.15f},
        // Turn 4 outside
        {"C1",568.4f,-838.8f,36,5,4,2,1.95f},{"C2",522.3f,-789.6f,37,5,4,2,4.5f},{"C3",487.3f,-750.7f,37,5,4,2,4.5f},{"C4",425.6f,-692.8f,38,5,4,2,4.5f}};
    return list;
}
const std::vector<RoofArm>& roofArms(){
    static const std::vector<RoofArm> list=[]{
        std::vector<RoofArm> a;
        for(float x:{57.4f,108.7f,160.f,211.3f,262.6f,313.9f,365.2f})for(float d:{-3.9f,3.9f})
            a.push_back({{x+d,-29.2f,9.40f},{x+d,-27.44f,19.2f},2,3,1});
        for(float x:{.4f,6.9f,13.9f,20.6f})a.push_back({{x,-26.8f,13.70f},{x,-26.0f,15.9f},2,2,1});     // short arms on the end block parapet
        return a;
    }();
    return list;
}
namespace{
struct Kit{int zinc,dark,box,seam,concrete,cable,reflector,bolt,plate;};
struct Frame{V o,x,y,z;V at(float a,float b,float c)const{return o+x*a+y*b+z*c;}};
Frame aimFrame(V o,V z){z=unit(z);V x=unit(cross(std::abs(z.z)>.95f?V{0,1,0}:V{0,0,1},z));return {o,x,cross(z,x),z};}   // y points up for a level aim

// Surface of revolution about f.z. profile holds (radius, height); normals are taken from it and face away from the axis when out is true.
void lathe(Scene& s,const Frame& f,const std::vector<std::pair<float,float>>& profile,int sides,int m,bool out=true){
    for(size_t i=0;i+1<profile.size();i++){
        auto [r0,h0]=profile[i];auto [r1,h1]=profile[i+1];
        const float dr=r1-r0,dh=h1-h0,l=std::hypot(dr,dh);if(l<1e-6f)continue;
        float nr=dh/l,nh=-dr/l;if((nr<0||(std::abs(nr)<1e-6f&&nh<0))==out){nr=-nr;nh=-nh;}
        for(int k=0;k<sides;k++){
            const float a=TAU*k/sides,b=TAU*((k+1)%sides)/sides;
            const V u=f.x*std::cos(a)+f.y*std::sin(a),v=f.x*std::cos(b)+f.y*std::sin(b);
            const Vert p{f.o+u*r0+f.z*h0,u*nr+f.z*nh,{0,0}},q{f.o+v*r0+f.z*h0,v*nr+f.z*nh,{1,0}},
                       t{f.o+v*r1+f.z*h1,v*nr+f.z*nh,{1,1}},w{f.o+u*r1+f.z*h1,u*nr+f.z*nh,{0,1}};
            const bool flip=dot(cross(q.p-p.p+(t.p-w.p),w.p-p.p+(t.p-q.p)),p.n+q.n)<0;
            auto put=[&](const Vert& a,const Vert& b,const Vert& c){if(len(cross(b.p-a.p,c.p-a.p))<1e-9f)return;flip?s.smooth(a,c,b,m):s.smooth(a,b,c,m);};
            put(p,q,t);put(p,t,w);
        }
    }
}
void bar(Scene& s,V a,V b,float halfW,float halfH,int m,V up={0,0,1}){       // rectangular tube
    const V d=unit(b-a),w=unit(cross(d,std::abs(dot(d,up))>.98f?V{1,0,0}:up)),h=cross(w,d);
    s.obox((a+b)*.5f,(b-a)*.5f,w*halfW,h*halfH,m);
}
// Spun bowl, control gear, visor and yoke of one floodlight. The lit face is 2 cm inside the rim and shines along aim.
void lamp(Scene& s,const Kit& k,V hang,V aim,float gain){
    const V c=hang+unit(aim)*.30f;const Frame f=aimFrame(c,aim);
    lathe(s,f,{{.07f,-.44f},{.13f,-.43f},{.155f,-.36f},{.165f,-.27f},{.245f,-.21f},{.315f,-.12f},{.352f,-.03f},{.365f,.025f}},24,k.zinc);
    lathe(s,f,{{.365f,.025f},{.383f,.028f},{.383f,.050f},{.360f,.052f}},24,k.dark);
    lathe(s,f,{{.360f,.052f},{.355f,.004f},{.20f,-.004f}},24,k.reflector,false);
    lathe(s,f,{{0,-.445f},{.07f,-.44f}},16,k.dark,false);
    for(int i=0;i<6;i++){const float a=TAU*(i+.5f)/6;const V r=f.x*std::cos(a)+f.y*std::sin(a);s.obox(f.o+r*.192f-f.z*.32f,r*.034f,cross(f.z,r)*.004f,f.z*.075f,k.zinc);}
    // visor: a curved sheet over the upper half, with a folded front lip
    const int n=14;const float a0=.16f*PI,a1=.84f*PI;
    for(int i=0;i<n;i++){
        const float a=a0+(a1-a0)*i/n,b=a0+(a1-a0)*(i+1)/n;
        const V u=f.x*std::cos(a)+f.y*std::sin(a),v=f.x*std::cos(b)+f.y*std::sin(b);
        const float la=.05f+.27f*std::sin((a-a0)/(a1-a0)*PI),lb=.05f+.27f*std::sin((b-a0)/(a1-a0)*PI);
        for(int side:{1,-1}){
            const float r=.386f+(side>0?.003f:0.f);
            const V nu=u*float(side),nv=v*float(side);
            const Vert p{f.o+u*r+f.z*.03f,nu,{0,0}},q{f.o+v*r+f.z*.03f,nv,{1,0}},t{f.o+v*r+f.z*(.03f+lb),nv,{1,1}},w{f.o+u*r+f.z*(.03f+la),nu,{0,1}};
            const int m=side>0?k.zinc:k.reflector;
            if(dot(cross(q.p-p.p,t.p-p.p),p.n)>0){s.smooth(p,q,t,m);s.smooth(p,t,w,m);}else{s.smooth(p,t,q,m);s.smooth(p,w,t,m);}
        }
    }
    // yoke with pivot bolts and an aiming plate
    for(int e:{-1,1}){
        s.obox(f.at(e*.398f,0,-.13f),f.x*.006f,f.y*.028f,f.z*.17f,k.zinc);
        s.cyl(f.at(e*.36f,0,.0f),f.at(e*.425f,0,.0f),.018f,k.bolt,12);
        s.cyl(f.at(e*.404f,.0f,-.10f),f.at(e*.412f,.0f,-.10f),.052f,k.plate,18);
    }
    s.obox(f.at(0,0,-.30f)-f.z*.17f,f.x*.404f,f.y*.028f,f.z*.006f,k.zinc);
    s.obox(f.at(0,-.215f,-.31f),f.x*.085f,f.y*.05f,f.z*.10f,k.dark);           // igniter box
    s.tube({f.at(.05f,-.215f,-.41f),f.at(.07f,-.20f,-.50f),f.at(.03f,-.09f,-.56f),f.at(0,0,-.50f)},.010f,k.cable,8);
    s.rectLight(f.at(0,0,.012f),f.x*LAMP_HALF,f.y*LAMP_HALF,LAMP_COLOR*(LAMP_RADIANCE*gain));
}
// Nearest road station, scanned once per lamp group.
double nearest(V p){
    double best=0;float d=1e9f;
    for(double s=S0;s<=S1;s+=2){const float l=len(V{road(s).p.x-p.x,road(s).p.y-p.y,0});if(l<d){d=l;best=s;}}
    return best;
}
V target(double s,float along,float across){const Road r=road(s+along);return r.p+r.left*across;}

void enclosure(Scene& s,const Kit& k,V c,V out,V side,float hw,float hh,float hd){
    const V up{0,0,1};
    s.obox(c,side*hw,up*hh,out*hd,k.box);
    s.obox(c+out*(hd+.012f),side*(hw-.025f),up*(hh-.03f),out*.012f,k.box);     // door
    s.obox(c+out*(hd+.004f),side*(hw-.012f),up*(hh-.016f),out*.004f,k.seam);
    s.obox(c+up*(hh+.018f)+out*.03f,side*(hw+.035f),up*.018f,out*(hd+.07f),k.zinc);   // rain hood
    for(int i=0;i<3;i++)s.cyl(c+out*(hd+.028f)+side*(hw-.022f)+up*(hh*.72f*(i-1)-.06f),c+out*(hd+.028f)+side*(hw-.022f)+up*(hh*.72f*(i-1)+.06f),.011f,k.bolt,10);
    for(int i:{-1,1})s.obox(c+out*(hd+.032f)-side*(hw-.075f)+up*(hh*.5f*i),side*.018f,up*.055f,out*.010f,k.bolt);
    for(int i=0;i<7;i++)s.obox(c+out*(hd+.028f)-up*(hh*.70f-i*.034f),side*(hw*.55f),up*.007f,out*.006f,k.seam);
    s.obox(c+out*(hd+.026f)+up*(hh*.42f),side*.075f,up*.052f,out*.003f,k.plate);
}
// Aim of a post's lamps along and across the road, where it differs from the usual spread. shift: metres further along the lap. reach: length lit.
// power below 1 sends more lamps to the ends. width and nearer: strip lit across the road, moved towards the post. 0 keeps the usual value.
// A2-A12 stand 47 m apart: lighting 90 m each removes the stripes seen across the road at frame 1017. The infield posts keep off the stands.
struct Aim{const char* id;float shift=0,reach=0,power=1,width=0,nearer=0;};
const Aim& aimOf(std::string_view id){
    static const Aim usual{""},list[]={
        {"F5",0,70,1,31},{"D2",-15,0,1,8,5},{"D3",-30,0,1,8,5},{"D6",-15,80},{"B1",-15,0,1,8,5},{"B2",30,80,1,8,5},{"B3",30,40,1,8,5},{"B4",30},{"A1",0,80},
        {"A2",0,90,.85f},{"A3",0,90,.85f},{"A4",0,90,.85f},{"A5",0,90,.85f},{"A6",0,90,.85f},{"A7",0,90,.85f},{"A8",0,90,.85f},{"A9",0,90,.85f},{"A10",0,90,.85f},{"A11",0,90,.85f},{"A12",0,90,.85f}};
    for(const Aim& a:list)if(id==a.id)return a;
    return usual;
}
void mast(Scene& s,const Kit& k,const Mast& m){
    const float g=ground(m.x,m.y);const V foot{m.x,m.y,g},up{0,0,1};
    const double st=nearest(foot);const Road r=road(st);
    const V in=unit(V{r.p.x-m.x,r.p.y-m.y,0}),along=cross(up,in);           // in: towards the road
    const bool tall=m.head>30;const float rb=tall?.37f:.27f,rt=tall?.17f:.13f,pitch=.78f,top=m.head+pitch*.5f*(m.rows-1)+.45f;
    auto radius=[&](float z){return rb+(rt-rb)*std::clamp(z/top,0.f,1.f);};
    const Frame f{foot,in,along,up};
    // precast base, grout, base ring and anchor nuts
    lathe(s,f,{{rb+.62f,-.25f},{rb+.62f,.06f},{rb+.58f,.10f},{rb+.21f,.10f}},36,k.concrete);
    lathe(s,f,{{rb+.21f,.10f},{rb+.19f,.78f},{rb+.15f,.82f},{rb*.6f,.82f}},36,k.concrete);
    lathe(s,f,{{rb+.12f,.82f},{rb+.12f,.86f},{rb-.02f,.86f}},36,k.zinc);
    const int bolts=tall?16:12;
    for(int i=0;i<bolts;i++){
        const float a=TAU*i/bolts;const V p=foot+(in*std::cos(a)+along*std::sin(a))*(rb+.075f);
        s.cyl(p+up*.86f,p+up*.895f,.026f,k.bolt,6);s.cyl(p+up*.895f,p+up*.945f,.013f,k.bolt,10);
        const V d=unit(p-foot);s.obox(foot+d*(rb+.03f)+up*.94f+rot(d,up,PI/bolts)*0,d*.032f,cross(up,d)*.006f,up*.08f,k.zinc);
    }
    // tapered shaft in slip-fitted sections, each with its lap and weld bead
    const int sections=tall?4:3;float z=.86f;
    for(int i=0;i<sections;i++){
        const float e=i+1==sections?top:.86f+(top-.86f)*(i+1)/sections,lift=.006f*(sections-1-i);
        std::vector<std::pair<float,float>> p;for(int j=0;j<=6;j++){const float h=z+(e-z)*j/6;p.push_back({radius(h)+lift,h});}
        if(i+1<sections){p.push_back({radius(e)+lift+.007f,e});p.push_back({radius(e)+lift+.007f,e+.035f});p.push_back({radius(e)-.004f,e+.04f});}
        lathe(s,f,p,32,k.zinc);z=e;
    }
    lathe(s,f,{{rt+.012f,top-.02f},{rt+.012f,top+.03f},{rt*.6f,top+.075f},{0,top+.09f}},24,k.dark);
    // service door, earth lug and strap
    {const float h=1.42f,q=radius(h)+.012f;const V b=-in;s.obox(foot+b*q+up*h,along*.10f,up*.21f,b*.012f,k.zinc);s.obox(foot+b*(q+.002f)+up*h,along*.108f,up*.218f,b*.006f,k.seam);
     for(int i:{-1,1})s.cyl(foot+b*(q+.012f)+up*(h+.17f*i),foot+b*(q+.022f)+up*(h+.17f*i),.012f,k.bolt,8);
     s.tube({foot+b*q+up*1.05f+along*.06f,foot+b*(q+.09f)+up*.95f+along*.07f,foot+b*(rb+.24f)+up*.75f+along*.08f,foot+b*(rb+.26f)+up*.12f+along*.08f,foot+b*(rb+.45f)+up*.105f+along*.10f},.011f,k.cable,8);}
    // control gear cabinets strapped to both flanks, with conduits up the shaft
    for(int e:{-1,1}){
        const V out=along*float(e);
        for(int j=0;j<(tall?2:1);j++){
            const float zc=(tall?2.9f:3.3f)+j*1.75f,hh=tall?.80f:.92f,rr=radius(zc)+.05f;
            enclosure(s,k,foot+up*zc+out*(rr+.17f),out,in,.33f,hh,.17f);
            for(int i:{-1,1}){const float h=zc+i*hh*.62f;bar(s,foot+up*h+out*(radius(h)-.02f)-in*.2f,foot+up*h+out*(radius(h)-.02f)+in*.2f,.03f,.028f,k.zinc);bar(s,foot+up*h+out*(radius(h)-.01f),foot+up*h+out*(rr+.01f),.05f,.028f,k.zinc);
                lathe(s,{foot+up*h,in,along,up},{{radius(h)+.012f,-.025f},{radius(h)+.012f,.025f}},28,k.bolt);}
        }
        const float z0=tall?5.55f:4.3f;
        for(int c=0;c<2;c++){const V o=out*.10f+in*(c?.06f:-.06f);std::vector<V> p;
            p.push_back(foot+up*(z0-.10f)+out*(radius(z0)+.16f)+in*(c?.10f:-.10f));p.push_back(foot+up*(z0+.16f)+out*(radius(z0)+.15f)+in*(c?.09f:-.09f));p.push_back(foot+up*(z0+.42f)+out*(radius(z0)+.05f)+in*(c?.06f:-.06f));
            for(int j=1;j<=8;j++){const float h=z0+.42f+(m.head-pitch*.5f*(m.rows-1)-z0-1.f)*j/8;p.push_back(foot+up*h+unit(o)*(radius(h)+.026f));}
            s.tube(p,.019f,k.zinc,10);}
    }
    // step bolts and a fall-arrest cable over the top ten metres
    for(float h=top-10;h<top-.3f;h+=.38f)for(int e:{-1,1}){const float q=radius(h);const V d=unit(-in+along*(.45f*e)),p=foot+up*(h+(e>0?.19f:0));s.cyl(p+d*q,p+d*(q+.17f),.0095f,k.zinc,8);s.cyl(p+d*(q+.16f),p+d*(q+.172f),.018f,k.zinc,8);}
    s.tube({foot+up*(top-10)-in*(radius(top-10)+.07f),foot+up*(top-.1f)-in*(rt+.07f)},.005f,k.cable,6);
    // lamp head: crossarms in front of the shaft, one lamp hung at each station
    const float step=.86f,half=step*.5f*(m.cols-1);
    int n=0;const int total=m.rows*m.cols+m.extra;
    const Aim& t=aimOf(m.id);
    auto fit=[&](V hang,int i){
        // golden-ratio spread gives every lamp its own patch, so patches overlap from mast to mast
        const float u=std::fmod(.5f+i*.6180340f,1.f),v=(i+.5f)/total,reach=t.reach>0?t.reach:tall?70.f:58.f;
        // On the straight each side lights the half in front of it and a little beyond, which keeps the beams off the stands.
        // The stand side also reaches the pit wall.
        const bool straight=st>-330&&st<690;const float side=dot(foot-r.p,r.left)>0?1.f:-1.f;
        const float across=!straight?(v-.5f)*(t.width>0?t.width:r.wl+r.wr+(tall?16:4))+t.nearer*side:side>0?3.5f-v*15.f:-9.f+v*8.f;
        const float x=2*u-1,along=t.shift+std::copysign(std::pow(std::abs(x),t.power),x)*.5f*reach;
        lamp(s,k,hang,target(st,along,across)-hang,m.gain);
    };
    for(int row=0;row<m.rows;row++){
        const float h=m.head+pitch*(row-.5f*(m.rows-1)),q=radius(h);const V a=foot+up*h+in*(q+.10f);
        bar(s,a-along*(half+.34f),a+along*(half+.34f),.055f,.055f,k.zinc);
        s.obox(foot+up*h+in*(q+.03f),in*.05f,along*.16f,up*.13f,k.zinc);
        for(int e:{-1,1}){s.cyl(foot+up*(h+.09f)+in*(q+.08f)+along*(.10f*e),foot+up*(h+.09f)+in*(q+.175f)+along*(.10f*e),.014f,k.bolt,8);
            s.obox(a+along*(e*(half+.345f)),along*.006f,in*.06f,up*.06f,k.dark);
            bar(s,foot+up*(h-.42f)+in*q*.8f,a+along*(e*half*.72f)-up*.05f,.022f,.022f,k.zinc);}
        for(int c=0;c<m.cols;c++){
            const V p=a+along*(step*c-half);
            s.obox(p+in*.085f,in*.03f,along*.05f,up*.05f,k.zinc);s.cyl(p+in*.11f,p+in*.17f,.03f,k.bolt,12);
            fit(p+in*.42f,n++);
        }
        s.tube({a-along*(half+.2f)-up*.075f,a-along*(half*.5f)-up*.095f,a-up*.078f,a+along*(half*.5f)-up*.095f,a+along*(half+.2f)-up*.075f},.016f,k.cable,8);
    }
    // outrigger: the separate column seen beside the main block in the clip
    if(m.extra){
        const V o=foot-in*.95f;const float hi=m.head+pitch*.5f*(m.rows-1);
        for(int i=0;i<m.extra;i++){
            const float h=hi-pitch*i;const V root=foot+up*h-in*radius(h),p=o+up*(h+.10f)+along*(half+.95f);
            bar(s,root+along*.0f,V{o.x,o.y,g+h},.045f,.045f,k.zinc);bar(s,V{o.x,o.y,g+h},V{o.x,o.y,g+h}+along*(half+.99f),.045f,.045f,k.zinc);
            s.obox(p-up*.04f,in*.05f,along*.05f,up*.03f,k.zinc);
            fit(p+up*.40f,n++);bar(s,p,p+up*.40f-in*.10f,.02f,.02f,k.zinc);
        }
    }
}
void roofArm(Scene& s,const Kit& k,const RoofArm& a,int index){
    const V up{0,0,1},x{1,0,0};const V d=a.tip-a.foot;
    s.obox(a.foot+up*.02f,x*.24f,V{0,.24f,0},up*.02f,k.zinc);
    for(int i:{-1,1})for(int j:{-1,1}){const V p=a.foot+V{.17f*i,.17f*j,.04f};s.cyl(p,p+up*.03f,.022f,k.bolt,6);s.cyl(p+up*.03f,p+up*.075f,.011f,k.bolt,10);}
    for(int i:{-1,1}){s.obox(a.foot+V{.13f*i,0,.16f},x*.05f,V{0,.006f,0},up*.12f,k.zinc);s.obox(a.foot+V{0,.13f*i,.16f},V{0,.05f,0},x*.006f,up*.12f,k.zinc);}
    // riser, then a smooth bend out over the pit lane
    std::vector<V> p;const bool lean=a.foot.x<30;const float rise=d.z*(lean?.10f:.72f);
    for(int i=0;i<=4;i++)p.push_back(a.foot+up*(.04f+(rise-.04f)*i/4));
    for(int i=1;i<=12;i++){const float t=i/12.f;p.push_back(a.foot+up*(rise+(d.z-rise)*(1-(1-t)*(1-t)*.18f-.82f*(1-t)))+V{d.x,d.y,0}*(t*t*(.55f+.45f*t)));}
    if(lean){p.resize(5);for(int i=1;i<=8;i++)p.push_back(mix(a.foot+up*rise,a.tip,i/8.f));}
    p.back()=a.tip;
    s.tube(p,.085f,k.zinc,24);
    s.sphere(a.tip,{.088f,.088f,.088f},k.zinc,20,10);
    const float ez=lean?.62f:1.25f;enclosure(s,k,a.foot+V{0,-.27f,ez},{0,-1,0},x,.20f,.34f,.13f);
    for(int i:{-1,1}){const float h=ez+.2f*i,y=lean?std::max(h-rise,0.f)*d.y/(d.z-rise):0;for(int e:{-1,1})bar(s,a.foot+V{.05f*e,-.15f,h},a.foot+V{.05f*e,y,h},.012f,.03f,k.zinc);}   // cabinet brackets
    if(lean){const V e=mix(a.foot+up*rise,a.tip,.72f);s.tube({a.foot+V{.05f,-.2f,ez+.37f},a.foot+V{.05f,-.16f,ez+.50f},e+V{.06f,-.10f,-.10f},e+V{.05f,-.07f,.02f}},.014f,k.cable,8);}
    else s.tube({a.foot+V{.05f,-.2f,1.62f},a.foot+V{.05f,-.13f,1.85f},a.foot+V{.05f,-.10f,2.2f},a.foot+V{.05f,-.10f,rise}},.014f,k.cable,8);
    const float step=.84f,half=step*.5f*(a.cols-1),pitch=.80f;const double st=a.tip.x;
    for(int row=0;row<a.rows;row++){
        const V b=a.tip+up*(pitch*(row-.5f*(a.rows-1)));
        bar(s,b-x*(half+.3f),b+x*(half+.3f),.05f,.05f,k.zinc);
        for(int c=0;c<a.cols;c++){
            const V h=b+x*(step*c-half)+V{0,.44f,0};const int i=row*a.cols+c;
            s.cyl(b+x*(step*c-half)+V{0,.04f,0},b+x*(step*c-half)+V{0,.12f,0},.03f,k.bolt,12);
            const float u=std::fmod(.5f+(i+index*.37f)*.6180340f,1.f);
            // upper row onto the pit half of the track, lower row onto the pit lane. The upper row is stronger, so the track fades towards the stand.
            // Keep every lamp at radiance 700 or more: below that the shader drops the beam and the lamp lights evenly in all directions.
            lamp(s,k,h,target(st,(u-.5f)*(row?50.f:26.f),row?-10.f+7.f*(c+.5f)/a.cols:-12.f-3.f*(c+.5f)/a.cols)-h,a.gain*(row?1.65f:.50f));
        }
    }
    bar(s,a.tip-up*(pitch*.5f*(a.rows-1)+.2f),a.tip+up*(pitch*.5f*(a.rows-1)+.2f),.05f,.05f,k.zinc,x);
}
}
void light(Scene& s){
    const Kit k{s.mat({.27f,.275f,.275f},.52f,.55f,STEEL),s.mat({.055f,.057f,.060f},.46f,.15f,PAINT),s.mat({.33f,.335f,.33f},.46f,0,PAINT,.10f),
        s.mat({.03f,.03f,.032f},.7f),s.mat({.40f,.385f,.355f},.86f,0,CONCRETE),s.mat({.022f,.022f,.024f},.58f,0,RUBBER),
        s.mat({.80f,.81f,.82f},.20f,1,STEEL),s.mat({.40f,.41f,.42f},.34f,.85f,STEEL),s.mat({.62f,.61f,.55f},.5f,0,PAINT)};
    for(auto& m:masts())mast(s,k,m);
    int i=0;for(auto& a:roofArms())roofArm(s,k,a,i++);
}
}
