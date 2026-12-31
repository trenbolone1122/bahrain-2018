#pragma once
// Heads for crowd.cpp. Invented faces built from average adult anthropometry; nobody is portrayed.
// Face frame: origin between the ear canals, +X out of the face, +Y to the person's left, +Z up, metres for an average man.
// The finished mesh has its origin at the neck pivot, where the upper body carries it.
#include "crowd_mesh.h"
namespace crowdgeo{
enum Hair{SHAVED,CROP,PARTED,SWEPT,BALDING,CURLS,BOB,LONG,PONY,BUN,SCARF};
enum Hat{BARE,CAP,BUCKET};
enum Wear{NOTHING,GLASSES,DEFENDERS};
struct HeadSpec{
    int sex,tone;                                               // 1 = woman; tone 0 (lightest) to 4
    float skull,jaw,face,nose,wing,lip,brow,cheek,eye;          // 1 = average
    float tilt,smile,open;                                      // canthal tilt; smile and mouth opening 0-1
    int hair;unsigned hairCol;float length;
    int hat;unsigned hat0,hat1;
    int beard;                                                  // 0 none, 1 stubble, 2 moustache and chin, 3 full
    int wear;float age;unsigned seed;
};
inline V skinTone(int t){static const unsigned c[5]={0xdfb497,0xd0a07b,0xb98360,0x8d5d40,0x5b3b2b};return rgb(c[std::clamp(t,0,4)]);}
constexpr float NECK_X=-.035f,NECK_Z=-.150f;                    // neck pivot in the face frame
inline float headScale(int sex){return sex?.945f:1.f;}

struct Face{
    HeadSpec h;
    V E{.0665f,.0318f,.0275f};                                  // eyeball centre
    float mouthZ,half;
    explicit Face(const HeadSpec& a):h(a){mouthZ=-.0440f*h.face;half=.0245f*(1+.13f*h.smile);}
    float core(V q)const{                                       // skull without features; hair and hats sit on this
        V m{q.x,std::abs(q.y),q.z};
        float d=ball(m,{-.004f,0,.050f},{.098f,.0765f*h.skull,.083f});
        return smin(d,ball(m,{.040f,0,-.018f*h.face},{.052f,.058f*h.jaw,.070f*h.face}),.030f);
    }
    struct Lips{float up,low,line,t;};
    Lips lips(V q)const{
        float y=std::abs(q.y),t=std::min(1.f,y/half),b=1-t*t,out=std::max(0.f,y-half);
        float x=.1005f-.0072f*t*t,z=mouthZ+h.smile*.0048f*t*t,gap=h.open*.006f*b,r=std::sqrt(std::max(0.f,1-.97f*t*t));
        auto tube=[&](float dx,float dz,float rad){float a=q.x-(x+dx),c=q.z-(z+dz);return std::sqrt(a*a+c*c+out*out)-rad;};
        float bow=.0007f*std::exp(-(y/.0035f)*(y/.0035f));      // dip under the philtrum
        return {tube(.0004f,.0035f*h.lip+gap*.4f-bow,.0044f*h.lip*r+.0006f),tube(-.0012f,-.0047f*h.lip-gap*1.6f,.0053f*h.lip*r+.0006f),
                std::sqrt((q.x-x-.003f)*(q.x-x-.003f)+(q.z-z)*(q.z-z)+out*out),t};
    }
    float lipArea(V q)const{                                    // below 0 on the red of the lips, as seen from the front
        float y=std::abs(q.y),t=std::min(1.f,y/half),r=std::sqrt(std::max(0.f,1-t*t)),v=q.z-mouthZ-h.smile*.0048f*t*t;
        float bow=.0009f*std::exp(-(y/.0035f)*(y/.0035f)),gap=h.open*.006f*(1-t*t);
        return std::max(v>0?v-(.0072f*h.lip*r+gap*.4f-bow):-v-(.0092f*h.lip*r+gap*1.6f),y-half);
    }
    float lid(V q,float& a)const{                               // height above the upper lid edge, and the opening itself
        float side=q.y<0?-1.f:1.f,y=(q.y*side-E.y)/.0145f,z=q.z-E.z-h.tilt*y*.0145f,b=std::max(0.f,1-y*y);
        float up=.0047f*h.eye*(1-.35f*h.smile*.6f)*b*(1+.12f*y),low=-.0039f*h.eye*(1-.25f*h.smile)*b;
        a=std::max({z-up,low-z,(std::abs(y)-1)*.0145f});
        return z-up;
    }
    float operator()(V q)const{
        q.y+=.0011f*std::sin(q.z*34.f+float(h.seed%7));          // no face is symmetric
        q.z+=q.y*.022f*std::sin(float(h.seed%11));
        const float fl=h.face,jw=h.jaw,man=h.sex?0.f:1.f;
        const V m{q.x,std::abs(q.y),q.z};
        const float drop=h.open*.0075f;
        float d=core(q);
        float neckR=h.sex?.0535f:.0595f;
        float neck=limb(m,{-.010f,0,-.030f},{-.034f,0,-.150f},neckR-.006f,neckR);
        neck=smin(neck,limb(m,{-.034f,0,-.150f},{-.036f,0,-.200f},neckR,neckR+.012f),.02f);
        neck=smin(neck,limb(m,{-.014f,.056f,-.022f},{.014f,.017f,-.165f},.0085f,.0075f),.018f);
        if(man>0)neck=smin(neck,ball(m,{.0265f,0,-.100f},{.0085f,.0080f,.0115f}),.012f);
        if(q.z<-.112f)return smax(neck,-.190f-q.z,.004f);
        d=smin(d,ball(m,{.0535f,.0400f*jw,.000f},{.0255f*h.cheek,.0195f,.0205f}),.032f);
        d=smin(d,limb(m,{.0860f,.012f,.0440f},{.0735f,.047f,.0460f},.0088f+.0020f*man*h.brow,.0080f+.0016f*man*h.brow),.018f);
        d=smin(d,ball(m,{.070f,0,-.0415f*fl},{.0320f,.0340f,.0285f}),.018f);
        d=smin(d,limb(m,{.008f,.046f*jw,-.050f*fl},{.074f,.013f,-.080f*fl-drop},.0140f,.0140f),.022f);
        d=smin(d,ball(m,{.030f,0,-.050f*fl-drop*.4f},{.058f,.047f*jw,.036f}),.020f);
        d=smin(d,ball(m,{.0830f,0,-.0785f*fl-drop},{.0165f,.0195f*(man>0?1.12f:.95f),.0155f}),.014f);
        d=smin(d,neck,.024f);
        // Eyes: socket, lids over the ball, then the almond opening.
        d=smax(d,-ball(m,{.0925f,.0325f,.0275f},{.0165f,.0185f,.0112f}),.014f);
        if(q.x>.05f){
            V e=m-E;
            d=smin(d,len(e)-.0142f,.0050f);
            float a,over=lid(q,a);
            if(std::abs(e.y)<.018f){
                d+=groove(over-.0034f,.0011f,.0008f);
                d+=groove(q.z-E.z+.0095f,.0020f,.0006f+.0010f*h.age);        // fold under the eye
            }
            d=smax(d,-std::max(a*.85f,E.x+.0020f-q.x),.0008f);
        }
        // Nose
        const float n=h.nose,w=h.wing;
        d=smin(d,limb(m,{.0860f,0,.0310f},{.0855f+.0250f*n,0,-.0090f},.0062f*w,.0084f*w),.011f);
        d=smin(d,limb(m,{.0815f,.0095f,.0170f},{.0935f,.0125f*w,-.0105f},.0075f,.0078f),.012f);
        d=smin(d,ball(m,{.0860f+.0252f*n,0,-.0118f},{.0098f,.0094f*w,.0086f}),.006f);
        d=smin(d,ball(m,{.0745f+.0250f*n,.0115f*w,-.0168f},{.0106f,.0067f,.0073f}),.0048f);
        if(q.x>.08f)d=smax(d,-ball(m,{.0795f+.0250f*n,.0062f*w,-.0230f},{.0066f,.0033f,.0046f}),.0018f);
        // Mouth
        if(q.x>.06f&&q.z<.0f){
            auto l=lips(q);
            d=smin(d,l.up,.0042f);d=smin(d,l.low,.0042f);
            d+=groove(l.line,.0015f,.0026f*(1-.5f*l.t));
            d+=groove(len(V{(q.x-.104f)*.3f,q.y,0}),.0030f,.0009f)*ease01(-.040f,-.036f,q.z)*ease01(-.022f,-.026f,q.z);
            d+=groove(q.z+.0625f*fl+drop*.6f,.0050f,.0017f)*ease01(.022f,.008f,m.y);
            float f=along(m,{.093f,.0195f*w,-.0175f},{.088f,.0310f,-.0420f*fl});
            d+=groove(len(m-mix({.093f,.0195f*w,-.0175f},{.088f,.0310f,-.0420f*fl},f)),.0036f,.0009f+.0012f*h.smile+.0010f*h.age);
            if(h.open>.05f)d=smax(d,-ball(q,{.0930f,0,mouthZ-.0042f*h.open},{.0230f,half*.78f,.0063f*h.open+.0006f}),.0012f);
        }
        if(q.z>.052f&&q.x>.04f&&h.age>.2f)for(float z:{.0600f,.0690f,.0780f})
            d+=groove(q.z-z-.0012f*std::sin(q.y*90.f+z*900.f),.0016f,.0009f*h.age)*ease01(.044f,.026f,m.y);
        // Ears
        {
            V e=m-V{-.009f,.0765f*h.skull+.0010f,.0060f};
            e=rot(e,{0,0,1},.36f);e=rot(e,{0,1,0},.17f);
            float ear=ball(e,{},{.0175f,.0056f,.0305f});
            ear=smin(ear,ball(e,{.0030f,0,-.0260f},{.0098f,.0048f,.0092f}),.008f);
            ear=smax(ear,-ball(e,{.0030f,.0068f,-.0030f},{.0095f,.0058f,.0145f}),.003f);
            if(e.y>0)ear+=groove(std::sqrt(e.x*e.x/3.06e-4f+e.z*e.z/9.3e-4f)-.76f,.085f,.0018f);
            ear=smin(ear,ball(e,{.0150f,.0025f,-.0060f},{.0042f,.0040f,.0062f}),.003f);
            d=smin(d,ear,.0045f);
        }
        return d;
    }
    float hairline(V q)const{                                   // >0 where scalp hair grows, roughly metres
        static constexpr float kx[]={-.12f,-.060f,-.040f,-.026f,-.004f,.010f,.020f,.032f,.055f,.075f,.13f};
        static constexpr float kz[]={-.064f,-.060f,-.046f,.018f,.046f,.034f,.000f,.050f,.076f,.090f,.093f};
        int i=0;while(i<9&&q.x>kx[i+1])i++;
        float t=std::clamp((q.x-kx[i])/(kx[i+1]-kx[i]),0.f,1.f),z=lerp(kz[i],kz[i+1],t*t*(3-2*t));
        z+=.004f*noise(q*70.f,h.seed)+(h.sex?-.002f:.006f*h.age);
        float r=(q.z-z)*.55f;
        if(h.hair==BALDING)r=std::min(r,(q.x>-.070f?.052f:.066f)-q.z+.25f*std::max(0.f,-.03f-q.x));
        return r;
    }
    float beardline(V q)const{                                  // >0 inside the beard
        if(!h.beard)return -1;
        float y=std::abs(q.y),off=lipArea(q)-.0016f;
        float cheek=std::min({-.006f-.33f*std::max(0.f,q.x-.005f)-q.z,q.z+.106f+.12f*std::max(0.f,.05f-q.x),q.x+.002f});
        if(h.beard==2)cheek=std::min({cheek,.0245f-.20f*std::max(0.f,-.062f-q.z)-y,(q.x-.066f)*.8f});      // chin only, not the throat
        float lipHair=std::min({.029f-y,-.0255f-q.z,q.z+.050f,q.x-.07f});
        return std::min(std::max(cheek,lipHair),off)+.0015f*noise(q*160.f,h.seed+9);
    }
};

inline void eyes(Scene& s,const Face& f,const std::function<V(V)>& out,V iris){
    int white=s.mat(rgb(0xe6dfd8),.12f,0,PLAIN,.9f),ring=s.mat(iris*.22f,.12f,0,PLAIN,1),col=s.mat(iris,.10f,0,PLAIN,1),
        pupil=s.mat({.004f,.004f,.004f},.06f,0,PLAIN,1),pink=s.mat(rgb(0xb8685c),.22f,0,SKIN,.6f);
    static const float edge[]={0,.09f,.165f,.24f,.32f,.40f,.455f,.500f,.56f,.68f,.82f,.98f,1.15f,1.32f,1.5f,1.7f};
    constexpr int N=44;
    for(float side:{-1.f,1.f}){
        V c{f.E.x,f.E.y*side,f.E.z},gaze=unit({1,-.035f*side,-.02f}),a=unit(cross(gaze,{0,0,1})),b=cross(a,gaze);
        auto at=[&](float t,int j){
            float h=TAU*(j%N)/N;V n=gaze*std::cos(t)+(a*std::cos(h)+b*std::sin(h))*std::sin(t);
            float r=.0122f+.0006f*ease01(.52f,.1f,t);           // cornea
            return Vert{out(c+n*r),n,{}};
        };
        for(int i=0;i<15;i++)for(int j=0;j<N;j++){
            int m=i<2?pupil:i<6?col:i<7?ring:white;
            Vert p=at(edge[i],j),q=at(edge[i+1],j),r=at(edge[i+1],j+1),t=at(edge[i],j+1);
            s.smooth(p,q,r,m);s.smooth(p,r,t,m);
        }
        s.sphere(out({f.E.x+.0078f,(f.E.y-.0126f)*side,f.E.z-.0009f}),V{.0024f,.0024f,.0020f},pink,14,8);
    }
}

inline Scene buildHead(const HeadSpec& h){
    Scene s;Rng r(h.seed*977u+13u);
    const Face f(h);
    const float sc=headScale(h.sex);
    const std::function<V(V)> out=[sc](V q){return (q-V{NECK_X,0,NECK_Z})*sc;};
    auto lift=[&](Mesh m){for(auto& v:m.v)v.p=out(v.p);return m;};
    auto in=[sc](V p){return p/sc+V{NECK_X,0,NECK_Z};};
    const V skin=skinTone(h.tone),hair=rgb(h.hairCol);

    // Skin: a fine ramp from base to flushed, crossed with a ramp for shaved hair showing through.
    constexpr int FL=6,SH=6;int tone[FL][SH];
    for(int i=0;i<FL;i++)for(int j=0;j<SH;j++){
        float a=float(i)/(FL-1),b=float(j)/(SH-1)*.62f;
        V c=skin*mix(V{1,1,1},V{1.02f,.76f,.70f},a);
        tone[i][j]=s.mat(mix(c,mix(c*.55f,hair,.35f),b),.44f,0,SKIN,.05f);
    }
    float shadow=h.beard==3?1.f:h.beard?.8f:h.sex?0.f:.22f;
    bool scalp=h.hair==SHAVED||h.hair==BALDING||h.hair==CROP;
    HeadSpec shaven=h;if(!h.sex&&!h.beard)shaven.beard=1;
    const Face growth(shaven);
    auto shade=[&](V p){
        V q=in(p),m{q.x,std::abs(q.y),q.z};
        auto spot=[&](V c,float w){V e=m-c;return std::exp(-dot(e,e)/(w*w));};
        float a=.55f*spot({.074f,.040f,-.008f},.020f)+.60f*spot({.112f,0,-.012f},.012f)+.55f*spot({-.010f,.082f,.006f},.022f)
               +.25f*spot({.084f,0,-.078f},.014f)+.20f+.22f*noise(q*95.f,h.seed+3)+.12f*noise(q*300.f,h.seed+4);
        float b=shadow*ease01(-.001f,.010f,growth.beardline(q));
        if(scalp)b=std::max(b,(h.hair==SHAVED?.85f:1.f)*ease01(-.001f,.009f,f.hairline(q)));
        float g=.12f*noise(q*420.f,h.seed+5);
        return tone[std::clamp(int(a*FL+g),0,FL-1)][std::clamp(int(b*SH+g*(b>0)),0,SH-1)];
    };
    V lipCol=h.sex&&(h.seed&1)?mix(skin*.6f,rgb(0x9c2f38),.62f):mix(skin*V{.86f,.62f,.60f},rgb(0x9b5a54),.35f);
    int lipM=s.mat(lipCol,h.sex?.27f:.38f,0,SKIN,h.sex?.25f:.05f);
    int browM=s.mat(mix(skin*.82f,hair,.38f),.55f,0,SKIN),inside=s.mat(rgb(0x3b1213),.35f,0,SKIN,.3f);
    auto browAt=[&](float y){return .0465f+.0050f*std::sin(std::min(1.f,(y-.010f)/.030f)*1.9f)-.05f*std::max(0.f,y-.038f);};
    std::vector<Paint> paint;
    paint.push_back({[&](V p){V q=in(p);return q.x<.07f?.01f:f.lipArea(q);},lipM});
    paint.push_back({[&](V p){V q=in(p);float y=std::abs(q.y);if(q.x<.05f)return .01f;
        float t=(y-.0095f)/.041f;return std::max(std::abs(q.z-browAt(y))-.0025f*(1-.7f*t*t)*(.35f+.65f*ease01(-.02f,.24f,t)),std::max(.0095f-y,y-.0505f));},browM});
    if(h.open>.05f)paint.push_back({[&](V p){V q=in(p);return std::max(ball(q,{.0905f,0,f.mouthZ-.0042f*h.open},{.0195f,f.half*.80f,.0066f*h.open+.0008f}),q.x-.0985f);},inside});
    lay(s,lift(solid(f,axis(-.115f,.132f,.0040f,.066f,.124f,.00155f),axis(-.108f,.108f,.0031f,-.050f,.050f,.00165f),
                     axis(-.198f,.142f,.0036f,-.066f,.050f,.00160f),.0007f)),shade,paint);
    V irisCol=h.tone==0&&h.seed%3?rgb(h.seed%2?0x4d6a7a:0x5a6b43):rgb(h.seed%2?0x3a2113:0x4f3018);
    eyes(s,f,out,irisCol);
    if(h.open>.05f){
        int tooth=s.mat(rgb(0xe3dac6),.18f,0,PLAIN,.5f);
        for(int i=-4;i<4;i++){
            float y=(i+.5f)*.0066f,t=y/f.half;
            Scene part;part.box({},V{.0024f,.00322f,.0046f}*sc,tooth,.0011f*sc);
            V n=unit({1,.9f*t,0});place(s,part,out({.0905f-.0150f*t*t,y,f.mouthZ+.0014f-.0003f*std::abs(i+.5f)}),n,{-n.y,n.x,0},{0,0,1});
        }
    }
    int browHair=s.mat(hair*.8f,.5f),lash=s.mat({.008f,.006f,.005f},.5f);
    for(float side:{-1.f,1.f}){
        for(int i=0;i<170;i++){
            float t=r.u(),y=.0095f+.040f*t,z=browAt(y)+(r.u()-.5f)*.0050f*(1-.7f*t*t)*(.5f+.5f*ease01(0,.2f,t));
            V p{.09f-.35f*std::max(0.f,y-.02f),y*side,z},d=unit({-.35f*t,side,.75f-1.05f*t+r.in(-.2f,.2f)});
            for(int k=0;k<8;k++)p.x-=.9f*(f(p)-.0003f);           // straight back onto the skin, so hairs start where the brow is
            std::vector<V> l{out(p)};for(int k=0;k<3;k++){p=press(f,p+d*.0021f,.0004f+.0002f*k,3);l.push_back(out(p));}
            lock(s,l,{1,0,0},.00030f,browHair);
        }
        for(int i=0;i<26;i++){
            float y=-.93f+1.86f*i/25.f,b=1-y*y,z=f.E.z+h.tilt*y*.0145f+.0047f*h.eye*(1-.21f*h.smile)*b*(1+.12f*y);
            float x=std::sqrt(std::max(1e-6f,.0142f*.0142f-y*y*.0145f*.0145f*.8f-(z-f.E.z)*(z-f.E.z)));
            V p{f.E.x+x,(f.E.y+y*.0145f)*side,z},q=p+V{.0050f,.0022f*y*side,.0012f},e=p+V{.0066f,.0036f*y*side,.0042f};
            lock(s,{out(p),out(mix(p,q,.6f)),out(q),out(e)},{0,0,1},h.sex?.00034f:.00024f,lash);
        }
    }

    // Beard: individual short hairs over the shaded skin.
    int hm[3]={s.mat(hair,.42f,0,PLAIN,.10f),s.mat(hair*.72f,.45f,0,PLAIN,.08f),s.mat(mix(hair*1.25f,skin*.5f,.10f),.40f,0,PLAIN,.12f)};
    if(h.beard>=2)for(int i=0,made=0;i<14000&&made<1700;i++){
        V p{r.in(.0f,.108f),r.in(-.066f,.066f),r.in(-.108f,-.004f)};
        if(f.beardline(p)<.0005f)continue;
        p=press(f,p,0,6);if(f.beardline(p)<.0010f||std::abs(f(p))>.0003f||f.lips(p).line<.0065f)continue;   // on the skin, never in the mouth
        V n=slope(f,p,.0008f),d=unit(n*.75f+V{.15f,0,-.70f}+V{r.in(-.3f,.3f),r.in(-.35f,.35f),r.in(-.2f,.2f)});
        float l=r.in(.006f,.011f);made++;
        lock(s,{out(p-n*.0006f),out(p+d*(l*.5f)),out(p+unit(d+V{0,0,-.35f})*l)},n,.00042f,hm[r.pick(3)]);
    }

    // Headwear planes, needed by the hair underneath.
    auto brimZ=[&](V q){return h.hat==CAP?.053f+.16f*q.x:.050f+.08f*q.x;};
    auto covered=[&](V q){return h.hat!=BARE&&q.z>brimZ(q)-.004f;};

    // Hair: a combed volume, covered with locks that follow it.
    const bool flowing=h.hair==LONG||h.hair==BOB;
    const V crown{-.045f,.008f,.128f};
    auto depth=[&](V q){
        float top=ease01(.045f,.108f,q.z),t=0;
        switch(h.hair){
        case CROP:t=.0042f+.0085f*top;break;
        case PARTED:t=.0065f+.0165f*top;break;
        case SWEPT:t=.0050f+.0230f*top*(.65f+.35f*ease01(-.02f,.07f,q.x));break;
        case BALDING:t=.0062f;break;
        case CURLS:t=.0220f+.0100f*top+.0065f*noise(q*80.f,h.seed+20)+.0030f*noise(q*170.f,h.seed+21);break;
        case BOB:case LONG:t=.0120f+.0080f*top;break;
        case PONY:case BUN:t=.0050f+.0040f*top;break;
        }
        return covered(q)?std::min(t,.0030f):t;
    };
    auto combed=[&](V q){                                       // shallow furrows that run away from the crown
        V v=q-crown;float a=std::atan2(v.y,v.x);
        return .0013f*noise({a*15.f,len(v)*16.f,0},h.seed+30)+.0007f*noise({a*34.f,len(v)*30.f,3},h.seed+31);
    };
    auto hairF=[&](V q){
        float g=ease01(-.002f,.016f,f.hairline(q)),t=depth(q);
        float d=f.core(q)-lerp(-.0060f,t+combed(q),g);
        V m{q.x,std::abs(q.y),q.z};
        if(flowing){
            float l=h.length,end=.02f-l;                        // hanging length below the ear
            float w=.0030f*noise({q.y*110.f,q.x*110.f,q.z*9.f},h.seed+33);
            float back=ball(q,{-.052f,0,lerp(.03f,end,.5f)},{.047f,.074f,.5f*(l+.06f)});
            float side=limb(m,{-.004f,.082f,.040f},{-.010f,.080f,std::max(end,-.115f)},.0150f,.0105f);
            d=smin(d,smin(back,side,.022f)-w,.016f);
            d=smax(d,-limb(m,{.095f,0,.05f},{.085f,0,-.08f},.064f,.060f),.006f);
        }
        if(h.hair==PONY){
            float w=.0022f*noise({q.y*170.f,q.x*170.f,q.z*12.f},h.seed+33);
            d=smin(d,limb(q,{-.105f,0,.048f},{-.122f,0,.052f},.0120f,.0135f),.010f);
            d=smin(d,limb(q,{-.122f,0,.052f},{-.143f,.004f,-.005f},.0140f,.0210f)-w,.010f);
            d=smin(d,limb(q,{-.143f,.004f,-.005f},{-.132f,.010f,-.020f-h.length*.6f},.0210f,.0060f)-w,.012f);
        }
        if(h.hair==BUN){
            V c=q-V{-.108f,0,.076f};float a=std::atan2(c.z,c.y)+len(c)*90.f;
            d=smin(d,ball(c,{},{.0270f,.0330f,.0310f})-.0020f*std::sin(a*5.f),.007f);
        }
        return d;
    };
    if(h.hair!=SHAVED&&h.hair!=SCARF){
        float low=flowing?-.02f-h.length:h.hair==PONY?-.06f-h.length*.6f:-.085f;
        auto grid=[&](float a,float b){return axis(a,b,.0033f);};
        // Only the part outside the skin is kept: the volume dives under the scalp at the hairline.
        auto shell=[&](V q){return std::max(hairF(q),-(f.core(q)+.0045f));};
        lay(s,lift(solid(shell,grid(-.185f,.130f),grid(-.125f,.125f),grid(low,.175f),.0008f)),flat(hm[1]));
        auto flow=[&](V q,V n){
            V v=q-crown;v=v-n*dot(v,n);V away=unit(v);float side=q.y<.030f?-1.f:1.f,top=ease01(.075f,.115f,q.z);
            if(h.hair==CROP||h.hair==BALDING)return away+V{.35f,0,-.25f};
            if(h.hair==PARTED)return mix(away+V{0,0,-.5f},V{-.25f,-1.f,0},top);
            if(h.hair==SWEPT)return mix(away+V{-.6f,0,-.2f},V{-1.f,.25f,.35f},top);
            if(h.hair==PONY||h.hair==BUN){
                V knot=h.hair==BUN?V{-.108f,0,.076f}:V{-.110f,0,.050f};
                return q.x<-.112f&&h.hair==PONY?V{-.1f,.05f,-1}:knot-q;
            }
            float face=ease01(.02f,.07f,q.x);
            return mix(V{-.10f,0,-1.f},V{-.30f,side,.0f},top)+V{-.7f,side*.6f,0}*face;
        };
        const int count=h.hair==CURLS?620:h.hair==CROP?1150:h.hair==BALDING?600:flowing?640:900;
        const int steps=flowing?13:h.hair==CROP||h.hair==BALDING?4:8;
        for(int i=0,made=0;i<count*6&&made<count;i++){
            float z=r.in(-.95f,1.f),a=r.in(0,TAU),b=std::sqrt(1-z*z);
            V p=V{-.004f,0,.045f}+V{b*std::cos(a),b*std::sin(a),z}*.10f;
            p=press(hairF,p,0,6);
            if(f.hairline(p)<.0015f||covered(p)||f(p)<.0008f)continue;
            V n=slope(hairF,p,.0012f);int m=hm[r.pick(3)];made++;
            if(h.hair==CURLS){                                  // springy coils
                V ax=unit(n+V{r.in(-.8f,.8f),r.in(-.8f,.8f),r.in(-.9f,.3f)}),x=unit(cross(ax,{.3f,.7f,.6f})),y=cross(ax,x);
                float rad=r.in(.0022f,.0042f),l=r.in(.009f,.018f),turns=r.in(1.4f,2.6f),ph=r.in(0,TAU);
                std::vector<V> c;for(int k=0;k<=17;k++){float t=k/17.f,g=ph+TAU*turns*t;c.push_back(out(p-n*.003f+ax*(l*t)+(x*std::cos(g)+y*std::sin(g))*(rad*(1-.4f*t))));}
                lock(s,c,ax,.00085f,m);continue;
            }
            float step=(flowing?.0085f+h.length*.040f:h.hair==CROP||h.hair==BALDING?.0032f:.0088f)*r.in(.75f,1.2f);
            float wander=r.in(-.22f,.22f),free=r.u()<.08f?.0022f:.0004f;
            std::vector<V> l;l.push_back(out(p-n*.0010f));
            for(int k=0;k<steps;k++){
                n=slope(hairF,p,.0015f);V d=flow(p,n);d=d-n*dot(d,n);
                if(len(d)<1e-4f)break;
                d=unit(unit(d)+cross(n,unit(d))*wander);
                float up=(h.hair==CROP||h.hair==BALDING?.0011f*(k+1):.0004f+free*(k+1)*.5f)*(k+1==steps?1.6f:1.f);
                p=press(hairF,p+d*step,up,3);
                if(flowing&&p.z<.018f-h.length)break;
                if(covered(p)||f(p)<.0002f)break;
                l.push_back(out(p));
            }
            if(l.size()>=3)lock(s,l,n,h.hair==CROP||h.hair==BALDING?.00085f:.00150f,m,h.hair==CROP?3:4);
        }
        if(h.hair==PONY)s.tube({out({-.1150f,-.0135f,.050f}),out({-.1185f,-.007f,.0625f}),out({-.1190f,.007f,.0625f}),out({-.1150f,.0135f,.050f}),
            out({-.1130f,.007f,.0385f}),out({-.1130f,-.007f,.0385f}),out({-.1150f,-.0135f,.050f})},.0028f,s.mat(rgb(h.hat0),.7f,0,FABRIC),10);
    }
    if(h.hair==SCARF){                                          // wrapped headscarf with a soft drape round the neck
        auto cloth=[&](V q){
            float d=smin(f.core(q)-.0095f,limb(q,{-.012f,0,.030f},{-.030f,0,-.128f},.0820f,.0900f),.030f);
            d=smin(d,limb(q,{-.026f,0,-.128f},{-.020f,0,-.170f},.0940f,.1120f),.020f);
            float side=std::abs(q.y);
            d-=.0055f*(crease(q,unit({.45f,0,.90f}),.024f,.11f,h.seed+40)-.45f)*ease01(.02f,-.09f,q.z);
            d-=.0022f*(crease(q,unit({.80f,0,-.60f}),.020f,.08f,h.seed+42)-.45f)*ease01(.02f,.06f,side);
            float x=q.x,oval=std::sqrt(q.y*q.y/(.0585f*.0585f)+(q.z-.004f)*(q.z-.004f)/(.086f*.086f))-1;
            d=smax(d,-std::max(oval*.058f,.022f-x),.0030f);
            float neckHole=limb(q,{-.036f,0,-.150f},{-.036f,0,-.26f},.086f,.108f);
            return smax(smax(d,-neckHole,.004f),-.178f-q.z,.004f);
        };
        int a=s.mat(rgb(h.hat0),.62f,0,FABRIC),b=s.mat(rgb(h.hat1),.60f,0,FABRIC);
        auto rim=[&](V p){V q=in(p);float o=std::sqrt(q.y*q.y/(.0585f*.0585f)+(q.z-.004f)*(q.z-.004f)/(.086f*.086f))-1;return q.x<.02f?.02f:o*.058f-.0055f;};
        lay(s,lift(solid(cloth,axis(-.155f,.115f,.0034f),axis(-.135f,.135f,.0034f),axis(-.190f,.155f,.0034f),.0009f)),flat(a),{{rim,b}});
    }
    if(h.hat!=BARE){
        bool cap=h.hat==CAP;
        int main=s.mat(rgb(h.hat0),.68f,0,FABRIC),second=s.mat(rgb(h.hat1),.66f,0,FABRIC);
        auto dome=[&](V q){
            float high=ease01(.070f,.120f,q.z),d=f.core(q)-(.0088f+.0050f*high+(cap?.0060f*high*ease01(-.01f,.06f,q.x):.0040f*high));
            float a=std::atan2(q.y,q.x+.006f),rad=std::sqrt(q.y*q.y+(q.x+.006f)*(q.x+.006f));
            d+=groove(std::abs(std::sin(3*a))*rad/3,.0012f,.0009f);
            d-=.0009f*noise(q*45.f,h.seed+50);
            if(cap)d-=.0010f*ease01(.018f,.015f,q.z-brimZ(q));
            return smax(d,brimZ(q)-q.z,.0022f);
        };
        auto brim=[&](V q){
            if(cap){
                float x=(q.x-.062f)/.108f,y=q.y/.079f,out=(std::sqrt(x*x+y*y)-1)*.079f;
                float z=brimZ({.085f,0,0})+.0015f-5.2f*q.y*q.y-.16f*(q.x-.085f);
                return smax(smax(out,(std::abs(q.z-z)-.0017f)*.85f,.0015f),std::max(.055f-q.x,-(f.core(q)-.0065f)),.001f);
            }
            float d=f.core(q)-.0088f,z=brimZ(q)+.004f-.62f*d-.0035f*std::sin(3*std::atan2(q.y,q.x)+float(h.seed%6));
            return smax(smax(d-.052f,.0010f-d,.001f),(std::abs(q.z-z)-.0016f)*.80f,.0012f);
        };
        float reach=cap?.176f:.165f;
        lay(s,lift(solid(dome,axis(-.125f,.125f,.0032f),axis(-.100f,.100f,.0032f),axis(.020f,.165f,.0032f),.0008f)),flat(main),
            {{[&](V p){V q=in(p);return cap?std::max(q.x*-.8f+.030f,q.z*-1.f+.0f):q.z-brimZ(q)-.021f;},second}});
        lay(s,lift(solid(brim,axis(cap?.045f:-.165f,reach,.0024f),axis(cap?-.088f:-.150f,cap?.088f:.150f,.0024f),axis(.000f,.100f,.0020f),.0007f)),flat(cap?main:second));
        s.sphere(out(press(dome,{-.006f,0,.150f},.0012f)),V{.0062f,.0062f,.0032f}*sc,main,24,12);
        // Stitch rows on the brim
        if(cap)for(int k=1;k<=5;k++){
            std::vector<V> l,n;float e=1-.13f*k;
            for(int j=0;j<=36;j++){
                float a=-1.35f+2.7f*j/36;V q{.062f+.108f*e*std::cos(a),.079f*e*std::sin(a),0};
                if(f.core({q.x,q.y,.066f})<.010f)continue;
                q.z=brimZ({.085f,0,0})+.0034f-5.2f*q.y*q.y-.16f*(q.x-.085f);l.push_back(out(q));n.push_back({0,0,1});
            }
            if(l.size()>3)sweep(s,l,n,.00045f,.00025f,second,5);
        }
    }
    if(h.wear==GLASSES){
        int m=s.mat(h.seed%2?rgb(0x17181b):rgb(0x4a3020),.22f,h.seed%3?0.f:.7f,PLAIN,.6f);
        for(float side:{-1.f,1.f}){
            std::vector<V> l,n;V c{.0965f,.0330f*side,.0250f};
            for(int j=0;j<44;j++){
                float a=TAU*j/44,x=std::cos(a),y=std::sin(a),k=std::pow(std::pow(std::abs(x),3.f)+std::pow(std::abs(y),3.f),-1/3.f);
                l.push_back(out(c+V{-.0050f*x*side*k*side-.004f*x*x,x*k*.0262f,y*k*.0195f}));n.push_back({1,0,0});
            }
            sweep(s,l,n,.0013f,.0014f,m,10,true);
            float y=.0600f*side;
            auto arm=curve({{.0905f,y,.0330f},{.0650f,.0745f*side*h.skull,.0345f},{.0200f,.0815f*side*h.skull,.0360f},{-.0060f,.0830f*side*h.skull,.0375f},{-.0200f,.0815f*side*h.skull,.0260f},{-.0265f,.0790f*side*h.skull,.0100f}},8);
            for(auto& p:arm)p=out(p);
            std::vector<V> an(arm.size(),V{0,side,0});sweep(s,arm,an,.0022f,.0010f,m,10);
        }
        auto br=curve({{.0985f,-.0085f,.0290f},{.1030f,-.0035f,.0325f},{.1030f,.0035f,.0325f},{.0985f,.0085f,.0290f}},6);
        for(auto& p:br)p=out(p);
        sweep(s,br,std::vector<V>(br.size(),V{0,0,1}),.0013f,.0012f,m,10);
    }
    if(h.wear==DEFENDERS){
        int shell=s.mat(rgb(h.hat0),.30f,0,PLAIN,.5f),pad=s.mat(rgb(0x18191b),.60f),steel=s.mat(rgb(0x6d7278),.30f,.9f,STEEL);
        for(float side:{-1.f,1.f}){
            float y=.0800f*h.skull;V c=out({-.004f,(y+.0075f)*side,.004f}),d{0,side,0};
            auto cup=[&](V p){V q=p-c;return smax(ball(q,{},{.0300f,.0230f,.0370f}),-(q.y*side-.0010f),.003f);};
            auto cushion=[&](V p){V q=p-c;float a=std::sqrt(q.x*q.x/(.0245f*.0245f)+q.z*q.z/(.0315f*.0315f))-1;
                V t{a*.027f,(q.y*side+.0040f),0};return std::sqrt(t.x*t.x+t.y*t.y)-.0068f;};
            auto X=axis(c.x-.036f,c.x+.036f,.0022f),Y=axis(c.y-.028f,c.y+.028f,.0022f),Z=axis(c.z-.043f,c.z+.043f,.0022f);
            lay(s,solid(cup,X,Y,Z,.0006f),flat(shell));lay(s,solid(cushion,X,Y,Z,.0006f),flat(pad));
            s.cyl(c+d*.0195f,c+d*.0255f,.0060f,steel,28);
        }
        std::vector<V> l,n;
        for(int j=0;j<=48;j++){
            float a=PI*j/48,y=std::cos(a),z=std::sin(a);
            float rise=.128f+(h.hair==CURLS?.030f:h.hair==SWEPT||h.hair==PARTED?.022f:.014f)+(h.hat!=BARE?.012f:0);
            l.push_back(out({-.004f,y*.0985f*h.skull,.016f+z*(rise-.016f)}));n.push_back(unit({0,y,z*1.1f}));
        }
        sweep(s,l,n,.0110f*sc,.0024f*sc,pad,14);
    }
    return s;
}
}
