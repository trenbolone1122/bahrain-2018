#pragma once
// Clothed bodies for crowd.cpp. Frame: origin on the seat pan under the hips, +X forward, +Y to the person's left, +Z up.
// Upper bodies are shared by seated and standing people: a standing pair of legs carries the same hips STAND_LIFT higher.
#include "crowd_head.h"
#include "crowd.h"
namespace crowdgeo{
constexpr float STAND_LIFT=.807f;                               // seat origin above the tread for a standing person
inline V unitX(V a,V n){return unit(a-n*dot(a,n));}
// Two-bone joint. Pulls the end point in when it is out of reach.
inline V bend(V a,V& b,float l0,float l1,V pole){
    V d=b-a;float L=len(d),reach=.985f*(l0+l1);d=unit(d);
    if(L>reach){L=reach;b=a+d*L;}
    float x=(l0*l0-l1*l1+L*L)/(2*L),h=std::sqrt(std::max(0.f,l0*l0-x*x));
    return a+d*x+unitX(pole,d)*h;
}

// ------------------------------------------------------------------ hands
enum Curl{REST,FLAT,FIST,GRIP,OPEN,POINT,HOLD};
struct Hand{
    V j[5][4];float r[5][4];int curl;
    explicit Hand(int c):curl(c){                               // wrist at 0, +X to the fingers, +Z back of the hand, +Y thumb side
        static const float flex[7][4]={{.26f,.42f,.22f,.05f},{.05f,.10f,.06f,.05f},{1.32f,1.62f,.85f,0},{.78f,.86f,.46f,.02f},
                                       {-.04f,.14f,.10f,.17f},{1.28f,1.55f,.80f,0},{.52f,.62f,.34f,.03f}};
        static const V thumb[7][3]={{{.66f,.66f,-.32f},{.86f,.42f,-.28f},{.95f,.26f,-.16f}},{{.72f,.66f,-.18f},{.92f,.38f,-.08f},{.97f,.22f,0}},
            {{.74f,.40f,-.54f},{.62f,-.22f,-.75f},{.30f,-.86f,-.42f}},{{.62f,.48f,-.62f},{.70f,.12f,-.70f},{.72f,-.10f,-.68f}},
            {{.52f,.82f,-.20f},{.70f,.70f,-.10f},{.80f,.60f,0}},{{.74f,.40f,-.54f},{.62f,-.22f,-.75f},{.30f,-.86f,-.42f}},
            {{.60f,.60f,-.52f},{.82f,.30f,-.48f},{.90f,.12f,-.40f}}};
        static const V knuckle[4]={{.0885f,.0300f,0},{.0925f,.0098f,.0024f},{.0870f,-.0105f,.0010f},{.0780f,-.0288f,-.0024f}};
        static const float bone[4][3]={{.0450f,.0255f,.0215f},{.0500f,.0290f,.0225f},{.0465f,.0270f,.0225f},{.0360f,.0205f,.0195f}};
        for(int i=0;i<4;i++){
            const float* a=flex[c==POINT&&i==0?1:c];
            float yaw=a[3]*(1.5f-i),t=0,thick=i==3?.88f:1.f;V p=knuckle[i];
            for(int k=0;k<4;k++){
                j[i][k]=p;r[i][k]=thick*(k==0?.0094f:k==1?.0086f:k==2?.0077f:.0066f);
                if(k==3)break;
                t+=a[k]*(1+.07f*(i-1));
                p+=rot(rot(V{1,0,0},{0,1,0},t),{0,0,1},yaw)*bone[i][k];
            }
        }
        V p{.0150f,.0215f,-.0070f};const float tl[3]={.0440f,.0325f,.0255f},tr[4]={.0140f,.0112f,.0098f,.0078f};
        for(int k=0;k<4;k++){j[4][k]=p;r[4][k]=tr[k];if(k<3)p+=unit(thumb[c][k])*tl[k];}
    }
    float operator()(V q)const{
        float d=smin(ball(q,{-.006f,0,0},{.042f,.0290f,.0195f}),ball(q,{.050f,0,-.0035f},{.047f,.0375f,.0135f}),.016f);
        static const float base[4]={.0190f,.0070f,-.0060f,-.0185f};
        for(int i=0;i<4;i++)d=smin(d,limb(q,{.016f,base[i],.001f},j[i][0],.0125f,.0102f),.010f);
        d=smin(d,ball(q,{.034f,.0225f,-.0110f},{.0275f,.0140f,.0140f}),.012f);
        d=smin(d,ball(q,{.038f,-.0240f,-.0095f},{.0310f,.0115f,.0130f}),.012f);
        for(int i=0;i<5;i++){
            float f=limb(q,j[i][0],j[i][1],r[i][0],r[i][1]);
            f=smin(f,limb(q,j[i][1],j[i][2],r[i][1]*1.02f,r[i][2]),.0030f);
            f=smin(f,limb(q,j[i][2],j[i][3],r[i][2]*1.02f,r[i][3]),.0030f);
            for(int k=1;k<3;k++)f+=groove(len(q-j[i][k])-r[i][k],.0012f,0);
            d=smin(d,f,i==4?.0090f:.0050f);
        }
        return d;
    }
    float nail(V q)const{
        float d=1;
        for(int i=0;i<5;i++){
            V a=j[i][2],b=j[i][3],t=unit(b-a),side=i==4?unitX(V{-.35f,.45f,.82f},t):unitX(cross(t,V{0,1,0})*-1.f,t);
            if(i<4&&dot(side,cross(V{0,1,0},t))>0)side=-side;
            V up=i==4?side:unit(cross(t,V{0,1,0}));
            d=std::min(d,limb(q,mix(a,b,.55f)+up*(r[i][3]*1.05f),mix(a,b,1.02f)+up*(r[i][3]*.86f),.0043f,.0040f));
        }
        return d;
    }
};
inline void addHand(Scene& s,const Hand& h,V wrist,V fwd,V back,float side,float sc,const std::function<int(V)>& skin,int nail){
    fwd=unit(fwd);back=unitX(back,fwd);V thumb=cross(back,fwd)*(-side);      // side -1 = right, +1 = left
    Scene part;
    V lo{1,1,1},hi{-1,-1,-1};
    for(auto& f:h.j)for(V p:f)for(int a=0;a<3;a++){lo[a]=std::min(lo[a],p[a]);hi[a]=std::max(hi[a],p[a]);}
    lo={-.050f,std::min(lo.y,-.040f)-.018f,std::min(lo.z,-.020f)-.018f};hi={hi.x+.018f,std::max(hi.y,.036f)+.018f,std::max(hi.z,.020f)+.018f};
    lay(part,solid(h,axis(lo.x,hi.x,.0025f),axis(lo.y,hi.y,.0025f),axis(lo.z,hi.z,.0025f),.0006f),
        [&](V p){return skin(p*9.f);},{{[&](V p){return h.nail(p);},nail}});
    place(s,part,wrist,fwd*sc,thumb*sc,back*sc);
}

// ------------------------------------------------------------------ legs
enum LegCut{JEANS,CHINOS,SHORTS,JOGGERS,WIDE};
struct LegSpec{
    int stand,cut;unsigned col;int tone;unsigned shoe,sole,sock;
    float splay[2],fore[2],side[2],toe[2];                      // right, left: thigh angle, foot ahead of the knee, foot outward, toe-out
    float build;unsigned seed;
};
inline void shoe(Scene& s,const LegSpec& a){                    // ankle over 0, +Y = outer side
    int top=s.mat(rgb(a.shoe),.52f,0,a.seed%3?FABRIC:PLAIN,.06f),rubber=s.mat(rgb(a.sole),.62f,0,RUBBER),
        trim=s.mat(mix(rgb(a.shoe),rgb(a.sole),.55f),.48f,0,PLAIN,.1f),lace=s.mat(rgb(a.seed%2?0xe9e7e1:0x202124),.75f,0,FABRIC);
    auto plan=[](V p,float grow){
        V q{p.x,p.y,0};
        float d=smin(limb(q,{-.031f,0,0},{.050f,-.002f,0},.0335f,.0345f),limb(q,{.050f,-.002f,0},{.118f,.003f,0},.0345f,.0470f),.02f);
        return smin(d,limb(q,{.118f,.003f,0},{.158f,-.004f,0},.0470f,.0400f),.02f)-grow;
    };
    auto sole=[&](V p){
        float lift=.016f*ease01(.12f,.21f,p.x)*ease01(.12f,.21f,p.x),z=p.z-lift;       // toe spring
        float d=smax(plan(p,.0025f),std::abs(z-.0150f)-.0145f,.0070f);
        d+=groove(z-.0190f,.0012f,.0010f);
        if(z<.004f)d+=.0016f*(std::sin(p.x*520.f)>0?1:0);
        return d;
    };
    auto upper=[&](V p){
        float d=smin(limb(p,{-.030f,0,.036f},{-.024f,0,.080f},.0345f,.0325f),limb(p,{-.004f,0,.074f},{.112f,0,.043f},.0360f,.0350f),.022f);
        d=smin(d,ball(p,{.130f,0,.034f},{.074f,.0455f,.0330f}),.022f);
        d=smax(d,plan(p,.0015f),.012f);
        d-=.0016f*(crease(p,{1,0,.2f},.022f,.05f,a.seed+7)-.4f)*ease01(.06f,.10f,p.x)*ease01(.16f,.13f,p.x);
        d=smax(d,-limb(p,{-.006f,0,.080f},{-.014f,0,.150f},.0300f,.0350f),.004f);
        d+=groove(limb(p,{.020f,0,.085f},{.105f,0,.060f},.0200f,.0170f),.0013f,.0011f);
        return smax(d,std::max(.018f-p.z,p.z-.098f-.10f*std::max(0.f,-p.x-.01f)),.004f);
    };
    auto X=axis(-.080f,.215f,.0044f),Y=axis(-.062f,.062f,.0044f);
    lay(s,solid(sole,X,Y,axis(-.006f,.056f,.0040f),.0009f),flat(rubber),{{[](V p){return std::abs(p.z-.0215f)-.0018f;},trim}});
    lay(s,solid(upper,X,Y,axis(.008f,.125f,.0044f),.0009f),flat(top),
        {{[](V p){return p.x-.004f+.45f*(p.z-.03f)+.035f;},trim},{[](V p){return .163f-p.x+.4f*(p.z-.02f);},trim}});
    for(int i=0;i<6;i++){
        float x=.030f+.0125f*i,w=.0190f-.0008f*i;std::vector<V> l,n;
        for(int j=-6;j<=6;j++){
            V p=press(upper,{x+.0040f*std::sin(j*.5f)*(i%2?1.f:-1.f),w*j/6.f,.13f},.0013f,8);l.push_back(p);n.push_back(slope(upper,p,.002f));
        }
        sweep(s,l,n,.0029f,.0010f,lace,8);
    }
    for(float e:{-1.f,1.f}){                                    // bow
        auto l=curve({{.030f,0,.094f},{.028f,.018f*e,.103f},{.040f,.032f*e,.093f},{.044f,.016f*e,.093f},{.031f,0,.095f}},7);
        sweep(s,l,std::vector<V>(l.size(),V{.3f,0,1}),.0020f,.0011f,lace,7);
        auto t=curve({{.031f,0,.095f},{.046f,.012f*e,.094f},{.058f,.030f*e,.078f},{.060f,.040f*e,.060f}},6);
        sweep(s,t,std::vector<V>(t.size(),V{.3f,0,1}),.0020f,.0011f,lace,7);
    }
}
// Hips of every pair of trousers, before ease. Shirts are kept outside this same form, so trousers never show through them.
inline float hipForm(V q,float b){
    return smin(ball(q,{-.015f,0,.105f},{.123f,.164f*b,.105f}),ball(q,{-.025f,0,.190f},{.108f,.148f*b,.100f}),.04f);
}
constexpr float WIDEST_HIPS=1.05f;
inline Scene buildLegs(const LegSpec& a){
    Scene s;
    const float floor=a.stand?0.f:-CROWD_PAN,b=a.build,thigh=.415f,shin=.405f,ez=a.cut==WIDE?.014f:.0075f;
    const V base{0,0,a.stand?STAND_LIFT:0.f};
    V hip[2],knee[2],ankle[2],out[2];
    for(int i=0;i<2;i++){
        float sd=i?1.f:-1.f;hip[i]=base+V{0,sd*.088f,.098f};
        if(a.stand){
            ankle[i]={a.fore[i],sd*(.088f+a.side[i]),floor+.092f};
            knee[i]=bend(hip[i],ankle[i],thigh,shin,V{1,sd*.25f,0});
        }else{
            knee[i]={thigh*std::cos(a.splay[i]),sd*(.088f+thigh*std::sin(a.splay[i])),0};
            ankle[i]={knee[i].x+a.fore[i],knee[i].y+sd*a.side[i],floor+.092f};
            knee[i].z=ankle[i].z+std::sqrt(std::max(.02f,shin*shin-a.fore[i]*a.fore[i]-a.side[i]*a.side[i]));
        }
        V t=unit(knee[i]-hip[i]);out[i]=unitX({0,sd,0},t);
    }
    const bool bare=a.cut==SHORTS;
    const float hemR=a.cut==JEANS?.0590f:a.cut==CHINOS?.0560f:a.cut==JOGGERS?.0470f:.0820f;
    auto trousers=[&](V p){
        V q=p-base;
        float d=hipForm(q,b);
        for(int i=0;i<2;i++){
            V t=unit(knee[i]-hip[i]),u=unit(knee[i]-ankle[i]);
            float l=limb(p,hip[i],knee[i],.0890f*b,(a.cut==WIDE?.078f:.0650f)*std::sqrt(b));
            float f=along(p,hip[i],knee[i]),wr=0;
            wr+=.0030f*(crease(p,unit(cross(t,out[i])*.8f+out[i]*.6f),.046f,.21f,a.seed+i)-.42f)*ease01(.05f,.35f,f);
            wr+=.0065f*(crease(p,unit(t+cross(t,out[i])*.5f),.032f,.12f,a.seed+4+i)-.42f)*ease01(.34f,.05f,f);
            if(bare){
                V e=mix(hip[i],knee[i],.86f);
                l=limb(p,hip[i],e,.0895f*b,.0800f*b)-wr;
                l=smax(l,dot(p-e,t),.0020f);
                l=smax(l,-limb(p,e-t*.045f,e+t*.12f,.0740f*b,.0745f*b),.0020f);
                d=smin(d,l,.045f);continue;
            }
            V hem=ankle[i]+u*(a.cut==JOGGERS?.026f:.010f);
            float g=limb(p,knee[i],ankle[i],(a.cut==WIDE?.079f:.0640f)*std::sqrt(b),hemR);
            float k=along(p,knee[i],ankle[i]);
            wr+=.0072f*(crease(p,unit(t-u*.7f),.030f,.10f,a.seed+8+i)-.42f)*ease01(.80f,.97f,f)*(a.stand?.6f:1.f);
            float w2=.0068f*(crease(p,unit(u+out[i]*.22f),.030f,.10f,a.seed+12+i)-.42f)*(ease01(.55f,.95f,k)+.7f*ease01(.22f,.03f,k))
                    +.0026f*(crease(p,unit(cross(u,out[i])),.040f,.20f,a.seed+16+i)-.42f);
            g-=w2;
            g=smax(g,-dot(p-hem,u),.0025f);
            g=smax(g,-limb(p,hem-u*.06f,hem+u*.05f,hemR-.0065f,hemR-.0065f),.0020f);
            float both=smin(l-wr,g,.028f);
            V r=p-(f<1?mix(hip[i],knee[i],f):mix(knee[i],ankle[i],k)),m=f<1?t:u;
            if(dot(r,out[i])>.03f)both+=groove(dot(r,unit(cross(m,out[i]))),.0022f,.0011f);        // outer seam
            d=smin(d,both,.045f);
        }
        d+=groove(q.y,.0025f,.0014f)*ease01(.02f,.06f,q.x)*ease01(.08f,.14f,q.z);
        d-=ez;
        // Pressed flat by the pan: only a shallow layer under hips and thighs, so the shins below the front edge stay whole.
        if(!a.stand)d=smax(d,std::min(.0020f-p.z-1.2f*std::max(0.f,p.x-.20f),p.z+.055f),.012f);
        return smax(d,q.z-.226f,.005f);
    };
    V dye=rgb(a.col);int cloth[5];
    for(int i=0;i<5;i++)cloth[i]=s.mat(dye*(a.cut==JEANS?.84f+.08f*i:.96f+.02f*i),.74f,0,FABRIC);
    auto wash=[&](V p){
        float f=0;
        for(int i=0;i<2;i++)f=std::max({f,std::exp(-std::pow(len(p-mix(hip[i],knee[i],.62f)-V{0,0,a.stand?0.f:.07f})/.13f,2.f)),std::exp(-std::pow(len(p-knee[i])/.09f,2.f))});
        return cloth[std::clamp(int(1.2f+2.6f*f+.7f*noise(p*9.f,a.seed+20)+1.5f*noise(p*260.f,a.seed+21)),0,4)];
    };
    V lo{-.17f,-.21f,base.z-.02f},hi{.16f,.21f,base.z+.24f};
    for(int i=0;i<2;i++)for(V p:{knee[i],bare?knee[i]:ankle[i]})for(int c=0;c<3;c++){lo[c]=std::min(lo[c],p[c]-(c==2&&!bare?.03f:.105f));hi[c]=std::max(hi[c],p[c]+.105f);}
    lay(s,solid(trousers,axis(lo.x,hi.x,.0060f),axis(lo.y,hi.y,.0060f),axis(lo.z,hi.z,.0060f),.0025f),wash);

    if(bare){
        int sk[3];for(int i=0;i<3;i++)sk[i]=s.mat(skinTone(a.tone)*mix(V{1,1,1},V{1.f,.82f,.78f},.2f+.3f*i),.46f,0,SKIN);
        for(int i=0;i<2;i++){
            V t=unit(knee[i]-hip[i]),u=unit(knee[i]-ankle[i]),front=unitX(unit(t+V{0,0,a.stand?0.f:.4f}),u),start=mix(hip[i],knee[i],.66f);
            auto leg=[&](V p){
                float d=smin(limb(p,mix(hip[i],knee[i],.5f),knee[i],.0650f*b,.0510f),limb(p,knee[i],ankle[i],.0470f,.0325f),.030f);
                d=smin(d,ball(p,knee[i]+front*.018f+u*.004f,{.031f,.032f,.033f}),.018f);
                d=smin(d,limb(p,mix(knee[i],ankle[i],.14f)-front*.020f,mix(knee[i],ankle[i],.46f)-front*.012f,.0420f*b,.0350f),.030f);
                d=smin(d,limb(p,mix(knee[i],ankle[i],.12f)+front*.026f,mix(knee[i],ankle[i],.85f)+front*.018f,.0140f,.0120f),.022f);
                for(float e:{-1.f,1.f})d=smin(d,ball(p,ankle[i]+out[i]*(e*.026f),{.012f,.010f,.013f}),.012f);
                return smax(d,std::max(dot(start-p,t),floor+.080f-p.z),.004f);
            };
            V l{1e3f,1e3f,1e3f},g=-l;
            for(V p:{start,knee[i],ankle[i]})for(int c=0;c<3;c++){l[c]=std::min(l[c],p[c]-.085f);g[c]=std::max(g[c],p[c]+.085f);}
            lay(s,solid(leg,axis(l.x,g.x,.0050f),axis(l.y,g.y,.0050f),axis(l.z,g.z,.0050f)),
                [&](V p){return sk[std::clamp(int(1.4f+2.f*noise(p*60.f,a.seed+30)+std::exp(-std::pow(len(p-knee[i])/.05f,2.f))),0,2)];});
        }
    }
    int sockM=s.mat(rgb(a.sock),.80f,0,FABRIC);
    Scene part;part.mats=s.mats;shoe(part,a);s.mats=part.mats;
    for(int i=0;i<2;i++){
        float sd=i?1.f:-1.f;V u=unit(knee[i]-ankle[i]);
        V f{std::cos(a.toe[i]),sd*std::sin(a.toe[i]),0},o{-f.y*sd*sd,f.x,0};o=o*sd;
        place(s,part,{ankle[i].x,ankle[i].y,floor},f,o,{0,0,1});
        V up=ankle[i]+u*(bare?.060f+.05f*(a.seed%2):.095f),low=ankle[i]-V{0,0,.022f};
        auto sock=[&](V p){
            float d=smin(limb(p,low,ankle[i],.0315f,.0355f),limb(p,ankle[i],up,.0355f,.0385f),.01f);
            d-=.0012f*(crease(p,u,.012f,.05f,a.seed+40)-.4f);
            float a0=dot(p-up,u);if(a0>-.022f)d-=.0010f*std::sin(std::atan2(p.y-up.y,p.x-up.x)*46.f);
            return smax(d,a0,.003f);
        };
        V l=ankle[i]-V{.055f,.055f,.060f},g=ankle[i]+V{.055f,.055f,.060f};
        for(int c=0;c<3;c++){l[c]=std::min(l[c],up[c]-.050f);g[c]=std::max(g[c],up[c]+.050f);}
        lay(s,solid(sock,axis(l.x,g.x,.0050f),axis(l.y,g.y,.0050f),axis(l.z,g.z,.0050f)),flat(sockM));
    }
    return s;
}

// ------------------------------------------------------------------ upper bodies
enum Pose3{LAP,CLASPED,CLAP_WIDE,CLAP_CLOSED,CHEER,FIST_UP,FILM,SCROLL,FOLDED,DRINK,POINTING,FLAG,POSES};
enum TopCut{TEE,VNECK,POLO,LONGTEE,SHIRT,HOODIE,JACKET};
enum Pattern{SOLID,STRIPES,BAND,RAGLAN,PANELS,YOKE,SASH,CHECKS,PRINT};
struct UpperSpec{
    int sex,tone;float build,lean;int pose,cut;unsigned c0,c1,c2;int pattern;
    int pass,watch;unsigned seed;                               // pass = lanyard and card
};
struct Reach{V w,f,d,pole;int curl;};                           // y is outward from the body on either side
inline const Reach* reachOf(int pose){                          // right, left
    static const Reach lap{{.205f,.135f,.184f},{.97f,-.10f,-.13f},{.13f,0,1},{-.6f,.8f,-.2f},REST};
    static const Reach t[POSES][2]={
        {lap,lap},
        {{{.485f,.078f,.262f},{.60f,-.75f,-.26f},{.30f,.55f,.75f},{0,.35f,-1},HOLD},{{.505f,.074f,.276f},{.55f,-.78f,-.24f},{.34f,.50f,.78f},{0,.35f,-1},REST}},
        {{{.300f,.095f,.400f},{.55f,-.22f,.80f},{.10f,.95f,.25f},{-.4f,.6f,-.8f},FLAT},{{.300f,.095f,.390f},{.60f,-.20f,.77f},{.10f,.95f,.25f},{-.4f,.6f,-.8f},FLAT}},
        {{{.285f,.048f,.430f},{.52f,-.16f,.84f},{.10f,.97f,.15f},{-.4f,.7f,-.8f},FLAT},{{.295f,.046f,.415f},{.62f,-.16f,.77f},{.10f,.97f,.15f},{-.4f,.7f,-.8f},FLAT}},
        {{{.080f,.270f,.900f},{.15f,.10f,.98f},{-1,0,.15f},{0,1,-.4f},OPEN},{{.110f,.255f,.870f},{.20f,.05f,.97f},{-1,.1f,.20f},{0,1,-.4f},OPEN}},
        {{{.120f,.250f,.880f},{.25f,-.05f,.97f},{.10f,.98f,.02f},{.1f,1,-.3f},FIST},lap},
        {{{.335f,.100f,.600f},{.25f,-.05f,.97f},{.25f,.95f,0},{-.1f,.6f,-1},HOLD},{{.335f,.100f,.600f},{.25f,-.05f,.97f},{.25f,.95f,0},{-.1f,.6f,-1},HOLD}},
        {{{.235f,.075f,.285f},{.80f,-.35f,.42f},{.35f,.55f,-.75f},{-.4f,.8f,-.6f},HOLD},lap},
        {{{.130f,-.070f,.340f},{-.55f,-.82f,.10f},{.95f,-.15f,.10f},{.1f,.9f,-.8f},REST},{{.186f,-.055f,.392f},{-.42f,-.80f,.42f},{.95f,-.20f,.10f},{.2f,.9f,-.8f},REST}},
        {{{.260f,.135f,.305f},{.90f,-.40f,.05f},{.38f,.90f,0},{-.5f,.7f,-.6f},GRIP},lap},
        {{{.440f,.200f,.560f},{.97f,-.05f,.04f},{0,.35f,.93f},{-.1f,.7f,-1},POINT},lap},
        {{{.200f,.260f,.870f},{.80f,-.10f,.45f},{-.25f,.85f,.35f},{0,1,-.3f},FIST},lap}};
    return t[pose];
}
inline bool lapPose(int pose){return pose!=CHEER&&pose!=CLAP_WIDE&&pose!=CLAP_CLOSED&&pose!=FILM&&pose!=FOLDED;}
inline bool armsUp(int pose){return pose==CHEER||pose==FIST_UP||pose==FLAG;}
inline bool standPose(int pose){return pose==CHEER||pose==CLAP_WIDE||pose==CLAP_CLOSED||pose==FILM||pose==FOLDED;}

struct Upper{
    UpperSpec a;float kx,ky,kz,ab,fb,loose;
    V W,up,fwd,neck,S[2],E[2],H[2],F[2],D[2];int curl[2];
    explicit Upper(const UpperSpec& u):a(u){
        bool w=a.sex==1;kx=w?.91f:1;ky=w?.885f:1;kz=w?.945f:1;ab=w?.268f:.290f;fb=w?.236f:.255f;
        loose=a.cut==HOODIE?.022f:a.cut==JACKET?.019f:a.cut==SHIRT?.015f:a.cut==LONGTEE?.011f:.0125f;
        W=V{-.010f,0,.12f}+rot(V{0,0,.150f*(w?.96f:1.f)},{0,1,0},.6f*a.lean);
        up=rot({0,0,1},{0,1,0},a.lean);fwd=rot({1,0,0},{0,1,0},a.lean);
        neck=at({-.025f,0,.335f});
        const Reach* r=reachOf(a.pose);
        for(int i=0;i<2;i++){
            float sd=i?1.f:-1.f;auto m=[&](V v){return V{v.x,v.y*sd,v.z};};
            float raise=ease01(.45f,.75f,r[i].w.z);             // the shoulder blade lifts with the arm
            S[i]=at({-.012f+.018f*raise,sd*(.170f-.010f*raise),.268f+.030f*raise});
            H[i]=m(r[i].w);F[i]=unit(m(r[i].f));D[i]=unitX(m(r[i].d),F[i]);curl[i]=r[i].curl;
            // Seats are .50 m apart: turn the elbow in until the sleeve stays over the person's own seat. Raised arms pass above
            // the neighbour's shoulder but still have to clear a phone held up in the next seat.
            const bool high=r[i].w.z>.70f;
            const float edge=a.pose==FILM?.205f:a.pose==CLAP_WIDE||a.pose==CLAP_CLOSED||a.pose==POINTING?.228f:a.pose==CLASPED?.235f:.243f;
            const float lim=(high?.315f:edge)-elbowRadius();
            const V tucked=high?V{1,.2f,0}:V{-.5f,-.05f,-1};
            for(int k=0;k<=16;k++){E[i]=bend(S[i],H[i],ab,fb,m(mix(unit(r[i].pole),unit(tucked),k/16.f)));if(sd*E[i].y<=lim)break;}
        }
    }
    float elbowRadius()const{float th=a.sex?.88f:1.f;return longSleeve()?.0450f*th+loose:.0410f*th;}
    // How far the upper body may turn at the hips before an arm leaves the person's own seat.
    float swing()const{
        auto widest=[&](float t){
            float y=0,s=std::sin(t),c=std::cos(t);
            for(int i=0;i<2;i++)for(auto& q:{std::pair<V,float>{E[i],elbowRadius()},{H[i],.036f},{H[i]+F[i]*.17f,.012f}})y=std::max(y,std::abs(q.first.x*s+q.first.y*c)+q.second);
            return y;
        };
        const float most=armsUp(a.pose)?widest(0)+.025f:std::max(.247f,widest(0))+.003f;float t=0;     // raised elbows pass above the neighbours
        while(t<.42f&&std::max(widest(t+.01f),widest(-t-.01f))<=most)t+=.01f;
        return t;
    }
    V at(V q)const{return W+fwd*(q.x*kx)+V{0,q.y*ky,0}+up*(q.z*kz);}
    V local(V p)const{V q=p-W;return {dot(q,fwd)/kx,q.y/ky,dot(q,up)/kz};}
    float torso(V p)const{
        V q=local(p),m{q.x,std::abs(q.y),q.z};const float b=a.build,fat=std::max(0.f,b-1);
        float d=ball(q,{-.005f,0,.150f},{.110f*std::sqrt(b),.150f*std::sqrt(b),.175f});
        if(a.sex)d=smin(d,ball(m,{.062f,.068f,.158f},{.050f,.056f,.054f}),.040f);
        else d=smin(d,ball(m,{.040f,.066f,.190f},{.062f,.074f,.062f}),.050f);
        d=smin(d,ball(m,{-.048f,.055f,.215f},{.058f,.085f,.095f}),.050f);
        d=smin(d,limb(m,{-.015f,.030f,.262f},{-.012f,.166f,.264f},.0500f,.0540f),.045f);
        d=smin(d,limb(m,{-.030f,.028f,.300f},{-.020f,.128f,.276f},.0460f,.0420f),.030f);
        V v=p-W;
        d=smin(d,ball(v,{.010f+.02f*fat,0,.010f},{(.102f+.10f*fat)*kx,.134f*b,.130f}),.060f);
        if(fat>.02f)d=smin(d,ball(p,{.045f,0,.215f},{.085f+.15f*fat,.120f+.12f*fat,.105f}),.060f);
        d=smin(d,ball(p,{-.012f,0,.115f},{.120f,.164f*b,.100f}),.060f);
        return smin(d,limb(p,neck-up*.045f,neck-up*.012f,.0560f*ky,.0470f*ky),.025f)*.95f;
    }
    float arm(V p,int i)const{
        float th=a.sex?.86f:1.f,b=std::sqrt(a.build);
        V dir=unit(E[i]-S[i]),fd=unit(H[i]-E[i]),in=unitX(fd-dir*.2f,dir);
        float d=limb(p,S[i],E[i],.0480f*th*b,.0390f*th);
        d=smin(d,limb(p,mix(S[i],E[i],.38f)+in*.012f,mix(S[i],E[i],.72f)+in*.010f,.0370f*th*b,.0320f*th),.025f);
        V bulk=mix(E[i],H[i],.26f);
        d=smin(d,limb(p,E[i],bulk,.0385f*th,.0420f*th*b),.020f);
        d=smin(d,limb(p,bulk,H[i],.0410f*th,.0250f*th),.020f);
        return smin(d,ball(p,E[i]-in*.014f,{.024f,.024f,.024f}),.018f);
    }
    bool longSleeve()const{return a.cut>=LONGTEE;}
    float sleeveEnd()const{return a.sex&&a.cut==VNECK?.46f:a.cut==POLO?.62f:.58f+.03f*(a.seed%3);}
    float sleeve(V p,int i)const{
        const float th=a.sex?.88f:1.f,l=loose-.004f;uint32_t sd=a.seed*31u+uint32_t(i)*7u;
        V dir=unit(E[i]-S[i]);
        if(!longSleeve()){
            float f=sleeveEnd();V e=mix(S[i],E[i],f);float r0=.0540f*th+l,r1=.0535f*th+l*1.15f;
            float d=limb(p,S[i],e,r0,r1);
            float x=dot(p-e,dir);
            d-=.0050f*ease01(-.020f,-.060f,x)*(crease(p,unit(dir+V{0,0,.4f}),.034f,.09f,sd)-.42f);
            return smax(d,x+.013f,.0020f);                      // the hem itself is a cuffRing
        }
        V fd=unit(H[i]-E[i]),e=H[i]-fd*.012f;const float cuff=cuffRadius();
        float k=along(p,S[i],E[i]),j=along(p,E[i],e);
        float d=smin(limb(p,S[i],E[i],.0530f*th+l,.0450f*th+l),limb(p,E[i],e,.0450f*th+l,cuff+.004f),.020f);
        float amp=.0035f+.0050f*(ease01(.60f,1.f,k)*ease01(.45f,.05f,j)+ease01(.70f,1.f,j));
        float x=dot(p-e,fd);
        d-=amp*ease01(-.030f,-.052f,x)*(crease(p,unit(k<.98f?dir+fd*.25f:fd+dir*.15f),.031f,.085f,sd)-.42f);
        if(j>.9f&&x>-.045f)d=std::max(d,len(p-e-fd*x)-(cuff+.0015f));
        return smax(d,x+.013f,.0020f);
    }
    float cuffRadius()const{return .0320f*(a.sex?.88f:1.f)+(loose-.004f)*.55f;}
    struct Hem{V end,axis;float r,wide;};
    Hem hem(int i)const{                                        // where a sleeve stops
        V dir=unit(E[i]-S[i]),fd=unit(H[i]-E[i]);
        if(longSleeve())return {H[i]-fd*.012f,fd,cuffRadius()+.0015f,a.cut==LONGTEE?.026f:.044f};
        return {mix(S[i],E[i],sleeveEnd()),dir,.0535f*(a.sex?.88f:1.f)+(loose-.004f)*1.15f,.024f};
    }
    // Smooth sleeve coordinates for colour: distance to the plain sleeve, metres down the arm, angle round it.
    struct Along{float d,t,turn;int i;};
    Along downArm(V p)const{
        const float th=a.sex?.88f:1.f,l=loose-.004f;Along r{1e3f,0,0,0};
        for(int i=0;i<2;i++){
            V dir=unit(E[i]-S[i]),fd=unit(H[i]-E[i]),n=cross(dir,fd);n=len(n)>.05f?unit(n):unitX({.3f,.2f,1},dir);
            float x=limb(p,S[i],E[i],.0530f*th+l,.0450f*th+l),y=limb(p,E[i],H[i],.0450f*th+l,.0320f*th+l*.55f);
            if(std::min(x,y)>=r.d)continue;
            bool top=x<=y;V o=top?S[i]:E[i],ax=top?dir:fd,q=p-o;
            r={std::min(x,y),(top?0.f:len(E[i]-S[i]))+dot(q,ax),std::atan2(dot(q,n),dot(q,cross(n,ax))),i};
        }
        return r;
    }
    // Below 0 on a sleeve. The armhole seam is a clean line at the shoulder; it ignores the folds, so patterns meet without tatters.
    float onSleeve(V p,const Along& s)const{
        V q=local(p);float gap=s.d-(torso(p)-loose),out=.146f-(s.i?q.y:-q.y);
        float d=std::min(std::max(out,gap-.012f),gap+.035f);
        return longSleeve()?d:std::max(d,s.t-sleeveEnd()*len(E[s.i]-S[s.i])-.012f);   // a bare forearm resting on the hip is no sleeve
    }
    float opening(V p)const{                                    // the hole at the neck
        V u=unit(up+fwd*.26f);float r=(a.cut==TEE||a.cut==LONGTEE?.0760f:.0725f)*(a.sex?.95f:1.f);
        float d=limb(p,neck+u*.010f,neck+u*.22f,r,r+.02f);       // high at the nape, scooped at the front
        d=smin(d,limb(p,neck+fwd*.045f,neck+fwd*.060f-up*.018f,.046f,.036f),.015f);
        if(a.cut==VNECK)d=smin(d,limb(p,neck+fwd*.055f,neck+fwd*.090f-up*.105f,.042f,.006f),.012f);
        if(a.cut==POLO||a.cut==SHIRT)d=smin(d,limb(p,neck+fwd*.060f,neck+fwd*.085f-up*.060f,.030f,.004f),.010f);
        return d;
    }
    float body(V p)const{                                       // garment without sleeves
        V q=local(p);uint32_t sd=a.seed*17u;
        float d=torso(p)-loose;
        d=smin(d,limb(p,at({.030f,0,.150f}),{.036f,0,.170f},.088f*kx+loose,.104f+loose*.8f),.055f);          // hangs from the chest
        d=smin(d,ball(p,{-.012f,0,.130f},{.130f,.182f*std::max(1.f,a.build),.110f})-loose*.8f,.050f);
        float waist=std::exp(-std::pow((p.z-.215f)/.085f,2.f)),front=ease01(-.06f,.06f,q.x),side=q.y<0?-1.f:1.f;
        d-=(.0062f+.0045f*std::min(1.f,std::max(0.f,a.lean)*1.6f))*waist*(crease(p,unit({.18f,.06f,1}),.036f,.150f,sd)-.42f);
        d-=.0044f*ease01(.02f,.10f,std::abs(q.y))*(crease(p,unit(V{.15f,.80f*side,0}+up*.55f),.040f,.140f,sd+5)-.42f);
        d-=.0026f*front*(crease(p,unit(V{0,1,0}+up*.25f),.052f,.200f,sd+9)-.42f);
        d-=.0040f*ease01(.10f,.24f,q.z)*ease01(.06f,.13f,std::abs(q.y))*(crease(p,unit(up*.8f+V{.4f,-.5f*side,0}),.030f,.090f,sd+13)-.42f);
        if(p.z<.36f){                                           // always over the trousers, whatever legs are worn with it
            V h{p.x,std::abs(p.y),p.z};
            float wear=std::min(hipForm(p,WIDEST_HIPS),limb(h,{0,.088f,.098f},{.020f,.090f,.098f},.0935f,.0935f))-.0165f;
            d=smin(d,wear-.0030f*crease(p,unit({.18f,.06f,1}),.036f,.150f,sd+17),.020f);
        }
        return d;
    }
    float shell(V p)const{float d=body(p);for(int i=0;i<2;i++)d=smin(d,sleeve(p,i),.030f);return d;}      // before the neck is cut
    float garment(V p)const{
        float d=shell(p);
        if(a.cut==SHIRT||a.cut==POLO||a.cut==JACKET){
            float y=std::abs(p.y-.0130f);
            if(dot(p-W,fwd)>0&&(a.cut!=POLO||local(p).z>.150f))d+=groove(y,.0014f,.0012f);
        }
        float o=opening(p);
        if(o<.020f&&a.cut!=SHIRT&&a.cut!=POLO)d-=.0014f*ease01(.0175f,.0150f,o);       // neck rib
        d=smax(d,-o,.0030f);
        return smax(d,.0850f-p.z,.0060f);
    }
};

// Turned hem of a sleeve: a thin tube with a rounded edge, meshed on its own because the cloth grid is too coarse for its wall.
inline Mesh cuffRing(const Upper::Hem& h,uint32_t seed){
    constexpr int N=112;const float w=h.wide,wall=.0016f;
    const UV prof[]={{-.0004f,-w-.0012f},{.0011f,-w-.0004f},{.0015f,-w*.75f},{.0015f,-w*.5f},{.0015f,-w*.25f},{.0015f,-.0020f},{.0010f,-.0006f},{0,0},
        {-.0010f,-.0006f},{-wall,-.0020f},{-wall,-w*.33f},{-wall,-w*.66f},{-wall,-w}};
    constexpr int M=int(sizeof(prof)/sizeof(prof[0]));
    V x=unit(cross(h.axis,std::abs(h.axis.z)<.9f?V{0,0,1}:V{1,0,0})),y=cross(h.axis,x);const float f0=float(seed%7),f1=float(seed%5);
    Mesh m;
    for(int j=0;j<N;j++){
        float a=TAU*j/N,sway=.0014f*std::sin(2*a+f0)+.0009f*std::sin(3*a+f1);V d=x*std::cos(a)+y*std::sin(a);
        for(int k=0;k<M;k++){
            UV p=prof[std::max(k-1,0)],q=prof[std::min(k+1,M-1)];
            m.v.push_back({h.end+d*(h.r+prof[k].u)+h.axis*(prof[k].v+sway),unit(d*(q.v-p.v)-h.axis*(q.u-p.u)),{}});
        }
    }
    for(int j=0;j<N;j++)for(int k=0;k+1<M;k++){
        uint32_t a=j*M+k,b=a+1,c=(j+1)%N*M+k,d=c+1;m.t.push_back({a,b,d});m.t.push_back({a,d,c});
    }
    return m;
}
inline void band(Scene& s,V c,V ax,float r,float wide,float thick,int m){      // strap round a wrist
    std::vector<V> l,n;V x=unit(cross(ax,{.21f,.35f,.91f})),y=cross(ax,x);
    for(int j=0;j<40;j++){float h=TAU*j/40;V d=x*std::cos(h)+y*std::sin(h);l.push_back(c+d*r);n.push_back(d);}
    sweep(s,l,n,wide,thick,m,10,true);
}
inline void slab(Scene& s,V c,V x,V y,V z,float bevel,int m){   // bevelled box on half axes
    Scene part;part.box({},{len(x),len(y),len(z)},m,bevel);place(s,part,c,unit(x),unit(y),unit(z));
}
// Closed line on the cloth 6 mm outside the neck opening, with points at most 6 mm apart.
inline std::vector<V> neckline(const Upper& u){
    auto shell=[&](V p){return u.shell(p);};auto edge=[&](V p){return u.opening(p)-.0060f;};
    auto settle=[&](V p){for(int k=0;k<14;k++){p-=slope(shell,p,.004f)*(.8f*shell(p));p-=slope(edge,p,.002f)*(.8f*edge(p));}return p;};
    V ax=unit(u.up+u.fwd*.26f),x=unitX(u.fwd,ax),y=cross(ax,x);std::vector<V> line,more;
    for(int j=0;j<90;j++){float h=TAU*j/90;line.push_back(settle(u.neck+(x*std::cos(h)+y*std::sin(h))*.085f));}
    for(int round=0;round<4;round++){
        more.clear();
        for(size_t i=0;i<line.size();i++){V a=line[i],b=line[(i+1)%line.size()];more.push_back(a);if(len(b-a)>.006f)more.push_back(settle((a+b)*.5f));}
        line.swap(more);
    }
    return line;
}
inline V neckOf(const UpperSpec& a){return Upper(a).neck;}
inline Scene buildUpper(const UpperSpec& a){
    Scene s;const Upper u(a);const V skin=skinTone(a.tone);
    int sk[4];for(int i=0;i<4;i++)sk[i]=s.mat(skin*mix(V{1,1,1},V{1.01f,.80f,.75f},.10f+.22f*i),.46f,0,SKIN,.04f);
    auto tone=[&](V p){return sk[std::clamp(int(1.5f+2.2f*noise(p*52.f,a.seed+60)+1.f*noise(p*170.f,a.seed+61)),0,3)];};
    int nail=s.mat(mix(skin,rgb(0xe6b3a6),a.tone<3?.45f:.25f),.20f,0,SKIN,.5f);

    // Colour areas follow the garment, so stripes bend with the body and the sleeves.
    float rough=a.cut==JACKET?.42f:.78f;
    int c0=s.mat(rgb(a.c0),rough,0,FABRIC),c1=s.mat(rgb(a.c1),rough,0,FABRIC),c2=s.mat(rgb(a.c2),rough,0,FABRIC);
    std::vector<Paint> paint;
    // Off a sleeve or on it, each part of a pattern stops exactly at the armhole.
    auto torsoOnly=[&u](auto f){return [&u,f](V p){return std::max(f(u.local(p)),-u.onSleeve(p,u.downArm(p)));};};
    // Fabric height on the body: over the shoulder it runs on round the ridge instead of flattening out.
    auto high=[](V q){constexpr float z=.25f,r=.060f;return q.z<z?q.z:z+r*std::atan2(q.z-z,std::abs(q.x+.015f));};
    auto across=[](V q){constexpr float y0=.09f,r=.075f;float y=std::abs(q.y);y=y<y0?y:y0+r*std::atan2(y-y0,std::abs(q.x));return q.y<0?-y:y;};
    auto stripe=[](float v,float period,float width,float shift){v=v/period+shift;return (.5f-std::abs(v-std::floor(v)-.5f)-.5f*width/period)*period;};
    auto rows=[&u,high,stripe](float period,float width,float shift){return [=,&u](V p){
        auto s=u.downArm(p);float on=u.onSleeve(p,s);
        return std::min(std::max(stripe(high(u.local(p)),period,width,shift),-on),std::max(stripe(.26f-s.t,period,width,shift),on));};};
    auto cols=[&u,across,stripe](float period,float width){return [=,&u](V p){
        auto s=u.downArm(p);float on=u.onSleeve(p,s),round=period*std::round(.36f/period)/TAU;      // a whole number round the sleeve
        return std::min(std::max(stripe(across(u.local(p)),period,width,0),-on),std::max(stripe(s.turn*round,period,width,0),on));};};
    switch(a.pattern){
    case STRIPES:paint.push_back({rows(.052f,.022f,0),c1});break;
    case BAND:
        paint.push_back({torsoOnly([](V q){return std::abs(q.z-.175f)-.036f;}),c1});
        paint.push_back({torsoOnly([](V q){return std::abs(std::abs(q.z-.175f)-.047f)-.004f;}),c2});break;
    case RAGLAN:paint.push_back({[&](V p){V q=u.local(p);return std::min(u.onSleeve(p,u.downArm(p)),.085f+.9f*(.285f-q.z)-std::abs(q.y));},c1});break;
    case PANELS:
        paint.push_back({torsoOnly([](V q){return .112f+.10f*std::max(0.f,q.z-.10f)-std::abs(q.y);}),c1});
        paint.push_back({torsoOnly([](V q){return std::abs(.108f+.10f*std::max(0.f,q.z-.10f)-std::abs(q.y))-.0028f;}),c2});break;
    case YOKE:
        paint.push_back({[&](V p){return .188f+.05f*std::abs(p.y)-u.local(p).z;},c1});
        paint.push_back({[&](V p){return std::abs(.184f+.05f*std::abs(p.y)-u.local(p).z)-.0040f;},c2});break;
    case SASH:
        paint.push_back({torsoOnly([](V q){return std::abs((q.z-.13f)*.80f-q.y*.60f)-.034f;}),c1});
        paint.push_back({torsoOnly([](V q){return std::abs((q.z-.13f)*.80f-q.y*.60f-.052f)-.007f;}),c2});break;
    case CHECKS:{
        int mixed=s.mat(mix(rgb(a.c0),rgb(a.c1),.5f),rough,0,FABRIC);auto f=rows(.064f,.026f,.1f);auto g=cols(.060f,.024f);
        paint.push_back({f,mixed});paint.push_back({g,mixed});
        paint.push_back({[f,g](V p){return std::max(f(p),g(p));},c1});
        paint.push_back({rows(.064f,.0045f,.6f),c2});paint.push_back({cols(.060f,.0045f),c2});break;}
    case PRINT:
        paint.push_back({[&](V p){return .030f*(.24f-std::abs(noise(p*24.f,a.seed+70)));},c1});
        paint.push_back({[&](V p){return .022f*(.30f+noise(p*33.f+V{3,8,1},a.seed+71));},c2});break;
    }
    if(a.cut==TEE||a.cut==VNECK||a.cut==LONGTEE||a.cut==HOODIE)paint.push_back({[&](V p){return u.opening(p)-.0165f;},a.pattern==SOLID?c0:c1});
    if(u.longSleeve()&&a.cut!=SHIRT)paint.push_back({[&](V p){float d=1;for(int i=0;i<2;i++){V f=unit(u.H[i]-u.E[i]);float r=len(p-u.H[i]);if(r<.12f)d=std::min(d,-.048f-dot(p-u.H[i],f));}return d;},a.cut==JACKET?c2:c0});
    V lo{-.20f,-.235f*u.ky-.02f,.07f},hi{.20f,.235f*u.ky+.02f,u.neck.z+.09f};
    auto grow=[&](V p,float r){for(int c=0;c<3;c++){lo[c]=std::min(lo[c],p[c]-r);hi[c]=std::max(hi[c],p[c]+r);}};
    grow(u.neck,.13f);grow(u.W,.17f);grow(u.at({0,0,.2f}),.17f);
    for(int i=0;i<2;i++){grow(u.S[i],.10f);grow(u.longSleeve()?u.E[i]:mix(u.S[i],u.E[i],u.sleeveEnd()),.095f);if(u.longSleeve())grow(u.H[i],.07f);}
    lo.z=.070f;
    auto cloth=[&](V p){return u.garment(p);};
    lay(s,solid(cloth,axis(lo.x,hi.x,.0060f),axis(lo.y,hi.y,.0060f),axis(lo.z,hi.z,.0060f),.0025f),flat(c0),paint);
    for(int i=0;i<2;i++)lay(s,cuffRing(u.hem(i),a.seed*5u+i),flat(c0),paint);
    if(a.cut==TEE||a.cut==VNECK||a.cut==LONGTEE){               // ribbed neckband along the edge of the opening
        const std::vector<V> line=neckline(u);std::vector<V> n;auto shell=[&](V p){return u.shell(p);};
        for(V p:line)n.push_back(slope(shell,p,.006f));
        sweep(s,line,n,.0085f,.0024f,a.pattern==SOLID?c0:c1,12,true);
    }

    // Skin at the neckline, bare arms, hands.
    auto chest=[&](V p){return smax(u.torso(p)-.0012f,len(p-u.neck-u.fwd*.02f)-(a.cut==VNECK?.160f:.125f),.004f);};
    V n0=u.neck+u.fwd*.02f;float nr=a.cut==VNECK?.17f:.135f;
    lay(s,solid(chest,axis(n0.x-nr,n0.x+nr,.0048f),axis(-nr,nr,.0048f),axis(n0.z-nr,n0.z+.075f,.0048f)),tone);
    const float handScale=a.sex?.915f:1.f;
    for(int i=0;i<2;i++){
        V dir=unit(u.E[i]-u.S[i]),fd=unit(u.H[i]-u.E[i]),from=u.longSleeve()?u.H[i]-fd*.055f:mix(u.S[i],u.E[i],u.sleeveEnd()-.13f);
        auto arm=[&](V p){
            float d=smax(u.arm(p,i),dot(p-u.H[i],fd)-.004f,.004f);
            return u.longSleeve()?smax(d,dot(from-p,fd),.003f):smax(d,dot(from-p,dir)-.6f*std::max(0.f,dot(p-u.E[i],fd)),.003f);
        };
        V l=from,h=from;auto g=[&](V p){for(int c=0;c<3;c++){l[c]=std::min(l[c],p[c]);h[c]=std::max(h[c],p[c]);}};
        g(u.H[i]);if(!u.longSleeve())g(u.E[i]);
        l-=V{.066f,.066f,.066f};h+=V{.066f,.066f,.066f};
        lay(s,solid(arm,axis(l.x,h.x,.0046f),axis(l.y,h.y,.0046f),axis(l.z,h.z,.0046f)),tone);
        addHand(s,Hand(u.curl[i]),u.H[i],u.F[i],u.D[i],i?1.f:-1.f,handScale,[&](V p){return tone(p+V{float(i)*3.f,1.f,2.f});},nail);
        if(a.watch&(i?1:2)){
            float r=(a.sex?.0245f:.0278f)+.0010f;V c=u.H[i]-fd*(u.longSleeve()?.006f:.022f);
            band(s,c,fd,r,.0085f,.0014f,s.mat(rgb(a.seed%2?0x1b1c1e:0x5b3a24),.5f,0,PLAIN));
            V d=unitX(u.D[i],fd),x=cross(d,fd);Scene w;int steel=s.mat(rgb(0xb9bcc0),.24f,.95f,STEEL),face=s.mat({.01f,.012f,.016f},.08f,0,PLAIN,1);
            lathe(s,c+d*(r-.001f),d,{{0,0},{.0165f,0},{.0185f,.0015f},{.0185f,.0060f},{.0170f,.0078f},{.0155f,.0078f}},steel,36);
            lathe(s,c+d*(r+.0066f),d,{{.0156f,0},{.0100f,.0004f},{0,.0005f}},face,36);
            s.cyl(c+d*(r+.003f)+x*.0180f,c+d*(r+.003f)+x*.0212f,.0024f,steel,14);
        }else if(a.watch&(i?4:8))for(int k=0;k<3;k++)band(s,u.H[i]-fd*(.016f+.007f*k),unit(fd+u.D[i]*(.10f*(k-1))),(a.sex?.0262f:.0296f),.0016f,.0014f,s.mat(rgb(k==1?a.c1:0xc9a24b),.3f,k==1?0.f:.9f));
    }

    // Collars, fastenings and hoods.
    const V ax=unit(u.up+u.fwd*.26f),fx=unitX(u.fwd,ax);const float ks=a.sex?.94f:1.f;
    auto ring=[&](V p,float& r,float& h,float& front){V q=p-u.neck;h=dot(q,ax);V e=q-ax*h;r=len(e)/ks;front=dot(e,fx)/std::max(len(e),1e-5f);
        h-=.012f-.036f*ease01(-.1f,1.f,front);};
    auto seg=[](float r,float h,float r0,float h0,float r1,float h1){float x=r1-r0,y=h1-h0,t=std::clamp(((r-r0)*x+(h-h0)*y)/(x*x+y*y),0.f,1.f);
        r-=r0+x*t;h-=h0+y*t;return std::sqrt(r*r+h*h);};
    auto box=[&](float r,float l,float h,float step,auto&& f,int m){lay(s,solid(f,axis(u.neck.x-r,u.neck.x+r,step),axis(-r,r,step),axis(u.neck.z-l,u.neck.z+h,step),.0008f),flat(m));};
    if(a.cut==POLO||a.cut==SHIRT){
        box(.125f,.10f,.085f,.0029f,[&](V p){
            float r,h,f;ring(p,r,h,f);
            float d=std::min(seg(r,h,.0705f,-.040f,.0690f,.028f),seg(r,h,.0700f,.029f,.0930f,-.007f-.016f*ease01(.3f,.95f,f)))-.0016f;
            d-=.0006f*noise(p*70.f,a.seed+80);
            return f>0?smax(d,.0075f+.42f*std::max(0.f,.030f-h)-std::abs(p.y),.0015f):d;
        },a.cut==POLO&&a.pattern!=SOLID?c1:c0);
    }
    if(a.cut==JACKET)box(.115f,.09f,.095f,.0030f,[&](V p){
        float r,h,f;ring(p,r,h,f);float d=seg(r,h,.0755f,-.036f,.0730f,.038f)-.0030f-.0009f*std::sin(h*900.f);return f>0?smax(d,.006f+.25f*std::max(0.f,h)-std::abs(p.y),.002f):d;},c1);
    if(a.cut==HOODIE){
        lay(s,solid([&](V p){
            float r,h,f;ring(p,r,h,f);
            float d=seg(r,h,.0830f,.006f,.0840f,.014f)-(.0135f+.0090f*ease01(.4f,-.8f,f));
            V q=u.local(p);d=smin(d,ball(q,{-.105f,0,.300f},{.046f,.098f,.062f}),.030f);
            d-=.0050f*(crease(p,unit(V{.3f,0,0}+u.up),.028f,.12f,a.seed+82)-.42f);
            return smax(d,-ball(q,{-.070f,0,.375f},{.050f,.070f,.050f}),.010f);
        },axis(u.neck.x-.20f,u.neck.x+.13f,.0042f),axis(-.14f,.14f,.0042f),axis(u.neck.z-.13f,u.neck.z+.09f,.0042f)),flat(c0));
        for(float e:{-1.f,1.f}){
            std::vector<V> l;for(int k=0;k<=16;k++)l.push_back(press(cloth,u.neck+u.fwd*(.120f+.01f*k/16)+V{0,e*(.026f+.006f*std::sin(k*.5f)),0}-u.up*(.030f+.0125f*k),.0026f,8));
            s.tube(l,.0024f,s.mat(rgb(a.c1),.7f,0,FABRIC),9);s.cyl(l.back(),l.back()-u.up*.012f,.0030f,s.mat(rgb(0xa9acb0),.3f,.9f),14);
        }
    }
    auto frontAt=[&](float z,float off){return press(cloth,u.at({.200f,0,z}),off,9);};
    if(a.cut==SHIRT||a.cut==POLO){
        int button=s.mat(rgb(a.seed%2?0xe9e4d8:0x2a2b2e),.3f,0,PLAIN,.6f);
        for(int k=0;k<(a.cut==POLO?2:5);k++){
            V p=frontAt(.232f-.050f*k,.0004f),n=slope(cloth,p,.003f);
            lathe(s,p,n,{{.0056f,0},{.0058f,.0012f},{.0050f,.0020f},{.0036f,.0014f},{0,.0014f}},button,22);
        }
    }
    if(a.cut==JACKET){
        std::vector<V> l,n;for(int k=0;k<=30;k++){V p=frontAt(.262f-.0125f*k,.0012f);if(p.z<.10f)break;l.push_back(p);n.push_back(slope(cloth,p,.003f));}
        int metal=s.mat(rgb(0x7d8287),.32f,.9f,STEEL);
        if(l.size()>3){sweep(s,l,n,.0060f,.0009f,c2,8);sweep(s,l,n,.0026f,.0018f,metal,8);slab(s,l[2]+n[2]*.0035f,V{0,.0030f,0},u.up*.0110f,u.fwd*.0011f,.0008f,metal);}
    }

    // Pass on a lanyard
    if(a.pass){
        int strap=s.mat(rgb(a.c2),.62f,0,FABRIC),card=s.mat(rgb(0xe8e6df),.28f,0,PLAIN,.7f),print=s.mat(rgb(a.c1),.35f,0,PLAIN,.6f),clip=s.mat(rgb(0x9da1a6),.3f,.9f,STEEL);
        V foot=frontAt(.045f,.0030f);
        for(float e:{-1.f,1.f}){
            auto k=curve({u.at({-.085f,e*.012f,.352f}),u.at({-.060f,e*.075f,.350f}),u.at({.005f,e*.092f,.330f}),u.at({.075f,e*.070f,.250f}),u.at({.115f,e*.036f,.150f}),foot},9);
            std::vector<V> n;
            for(auto& p:k){p=press([&](V q){return u.body(q);},p,.0032f,7);n.push_back(slope([&](V q){return u.body(q);},p,.004f));}
            k.back()=foot;sweep(s,k,n,.0072f,.0007f,strap,8);
        }
        V n=slope(cloth,foot,.006f),t=unitX({0,1,0},n),d=cross(t,n);if(d.z>0)d=-d;
        s.cyl(foot+n*.002f,foot+d*.020f+n*.003f,.0026f,clip,14);
        V c=press(cloth,foot+d*.082f+n*.004f,.0060f,8);
        slab(s,c,t*.0440f,d*.0620f,n*.0011f,.0008f,card);
        slab(s,c+d*-.030f+n*.0012f,t*.0400f,d*.0180f,n*.0002f,.0001f,print);
        for(int k=0;k<3;k++)slab(s,c+d*(.006f+.012f*k)+n*.0012f,t*(.034f-.007f*k),d*.0022f,n*.0002f,.0001f,strap);
    }

    // Things in hand
    auto phone=[&](V c,V longAxis,V wide,int shade){
        V x=unit(longAxis),y=unitX(wide,x),z=cross(x,y);
        int bodyM=s.mat(rgb(shade?0x1c1f24:0xb7bcc2),.28f,.2f,PLAIN,.8f),glass=s.mat({.006f,.007f,.009f},.05f,0,PLAIN,1),ringM=s.mat(rgb(0x8c9095),.2f,.9f,STEEL);
        slab(s,c,x*.0740f,y*.0360f,z*.0040f,.0028f,bodyM);slab(s,c-z*.0041f,x*.0705f,y*.0335f,z*.0002f,.0001f,glass);
        for(int k=0;k<2;k++){V p=c+x*(.0600f-.016f*k)+y*.0230f+z*.0040f;lathe(s,p,z,{{.0062f,0},{.0062f,.0011f},{.0050f,.0011f}},ringM,24);lathe(s,p,z,{{.0050f,.0008f},{0,.0008f}},glass,24);}
    };
    if(a.pose==FILM){V c=(u.H[0]+u.H[1])*.5f+V{.012f,0,.083f};phone(c,{0,1,0},V{-.05f,0,1},int(a.seed%2));}      // lens side away from the face
    if(a.pose==SCROLL)phone(u.H[0]+u.F[0]*.088f*handScale-u.D[0]*.0245f,u.F[0],cross(u.D[0],u.F[0])*1.f,1);
    if(a.pose==DRINK){
        V side=cross(u.D[0],u.F[0]);if(side.z<0)side=-side;
        V c=u.H[0]+u.F[0]*(.078f*handScale)-u.D[0]*.0470f-side*.055f;
        int cup=s.mat(rgb(a.c1),.45f,0,PLAIN,.35f),lid=s.mat(rgb(0xe7e7e4),.32f,0,PLAIN,.5f),straw=s.mat(rgb(0xd8483c),.35f,0,PLAIN,.4f);
        lathe(s,c,side,{{0,0},{.0265f,0},{.0275f,.0015f},{.0385f,.1180f},{.0400f,.1190f},{.0400f,.1215f}},cup,48);
        lathe(s,c,side,{{.0400f,.1200f},{.0412f,.1215f},{.0408f,.1265f},{.0370f,.1275f},{.0350f,.1250f},{0,.1250f}},lid,48);
        V d=unit(side+u.F[0]*.12f);s.cyl(c+side*.120f,c+side*.120f+d*.082f,.0030f,straw,16);
    }
    if(a.pose==FLAG){
        V stick=cross(u.D[0],u.F[0]);if(stick.z<0)stick=-stick;
        V o=u.H[0]+u.F[0]*(.070f*handScale)-u.D[0]*.0260f,end=o+stick*.560f;
        int wood=s.mat(rgb(0xcab58c),.55f),f0=s.mat(rgb(a.c1),.70f,0,FABRIC),f1=s.mat(rgb(a.c2),.70f,0,FABRIC);
        s.cyl(o-stick*.09f,end,.0045f,wood,18);
        V fly=unitX(V{-.35f,-.9f,-.25f},stick),nrm=cross(stick,fly);constexpr int NX=64,NY=44;
        auto wave=[&](float x,float y,float e){
            float ph=x*15.f-y*4.f+float(a.seed%6),amp=.030f*std::sqrt(x/.40f);
            return end-stick*(.006f+y+.05f*x*x)+fly*(.004f+x*.93f)+nrm*(amp*std::sin(ph)+.010f*x*std::sin(ph*2.3f+y*20.f)+e);
        };
        auto vert=[&](int i,int j,float e){
            float x=.40f*i/NX,y=.27f*j/NY,h=.0015f;V tx=wave(x+h,y,0)-wave(std::max(0.f,x-h),y,0),ty=wave(x,y+h,0)-wave(x,y-h,0);
            return Vert{wave(x,y,e),unit(cross(tx,ty))*(e*dot(cross(tx,ty),nrm)>0?1.f:-1.f),{}};
        };
        for(float e:{-.0004f,.0004f})for(int i=0;i<NX;i++)for(int j=0;j<NY;j++){
            int m=j>=NY/2?f1:f0;Vert p=vert(i,j,e),q=vert(i+1,j,e),r=vert(i+1,j+1,e),t=vert(i,j+1,e);
            s.smooth(p,q,r,m);s.smooth(p,r,t,m);
        }
    }
    return s;
}
}
