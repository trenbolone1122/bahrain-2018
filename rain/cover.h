// Spray water on the T-cam's own cover, added to a finished wet plate. Owner: shader_engineer.
// cover::apply(rgb,f): 1920x1080 contiguous sRGB, f = BTS output frame (40..319), not a slot. Standalone C++17, one thread.
// The result depends only on the picture and f, so frames can be made in any order. No rain falls here: beads land when car
// spray reaches the lens, cling, then the airflow drives the heavier ones outwards, where they leave trails and break up.
// Each bead shows the plate itself, upside down and small, as a drop does. Glints are the plate's own lamps, not drawn flares.
// Bead sizes, counts, speeds and focus blur are authored by eye, not measured.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace cover {
namespace detail {
constexpr int W=1920,H=1080;
struct C{float r,g,b;};
inline C operator+(C a,C b){return {a.r+b.r,a.g+b.g,a.b+b.b};}
inline C operator*(C a,float k){return {a.r*k,a.g*k,a.b*k};}
inline C mix(C a,C b,float k){return a*(1-k)+b*k;}
inline float light(C c){return .2126f*c.r+.7152f*c.g+.0722f*c.b;}
inline float step(float a,float b,float x){x=std::clamp((x-a)/(b-a),0.f,1.f);return x*x*(3-2*x);}
inline uint32_t mash(uint32_t x){x^=x>>16;x*=0x7feb352du;x^=x>>15;x*=0x846ca68bu;return x^x>>16;}
struct Dice{uint32_t s;explicit Dice(uint32_t a):s(mash(a^0x9e3779b9u)){}float operator()(){s=mash(s+0x6d2b79f5u);return s*(1.f/4294967296.f);}};
inline float noise(float x,uint32_t seed){          // smooth, -1..1
    const float f=std::floor(x),a=x-f,k=a*a*(3-2*a);auto h=[&](int i){return mash(uint32_t(i)*2654435761u^seed)*(2.f/4294967296.f)-1;};
    return h(int(f))*(1-k)+h(int(f)+1)*k;
}
// Same time mapping as apex/bh_wet_take.h, taking the output frame.
inline double integral(double x){if(x<=0)return 0;if(x>=42)return x-21;const double t=x/42;return 42*t*t*t*(1-.5*t);}
inline double picture(double f){return 1116+f-.62*(integral(f-39)-integral(f-245));}

// How much spray reaches the lens: heavy in the wake of 31, light once 44 has pulled out to the right. Arrives in gusts.
inline float spray(float tau){const float p=1116+50*tau;return (1-.72f*step(1232,1268,p))*(.72f+.28f*noise(tau*5.5f,77));}
inline float allow(float x,float y,float tau){      // keeps the race and the wheel display readable
    const float a=(x-940)/400,b=(y-265)/190,c=(x-1050)/230,d=(y-950)/130,late=step(1228,1255,1116+50*tau);
    const float race=step(.55f,1.5f,a*a+b*b),dash=step(.5f,1.5f,c*c+d*d);
    return (.10f+.90f*race)*(.40f+.60f*dash)*(1-.55f*late*step(700,1500,x));
}

struct Pyramid{                                     // linear light with the clipped lamps lifted again, halved at each level
    static constexpr int L=7;std::vector<C> v[L+1];int w[L+1],h[L+1];
    C at(int l,float x,float y)const{               // x, y in full-size pixels; mirrored at the picture edge
        const float s=1.f/float(1<<l);x=x*s-.5f;y=y*s-.5f;const float fx=std::floor(x),fy=std::floor(y),a=x-fx,b=y-fy;
        auto fold=[](int i,int n){const int m=2*n;i%=m;if(i<0)i+=m;return i<n?i:m-1-i;};
        const int x0=fold(int(fx),w[l]),x1=fold(int(fx)+1,w[l]),y0=fold(int(fy),h[l])*w[l],y1=fold(int(fy)+1,h[l])*w[l];const C*p=v[l].data();
        return mix(mix(p[y0+x0],p[y0+x1],a),mix(p[y1+x0],p[y1+x1],a),b);
    }
    C get(float level,float x,float y)const{level=std::clamp(level,1.f,L-.001f);const int l=int(level);return mix(at(l,x,y),at(l+1,x,y),level-l);}
};
struct Bead{float x,y,r,dx,dy,stretch,strength;uint32_t seed;};     // dx, dy: unit direction of flow; stretch along it

struct Film{
    std::vector<C> px;Pyramid pyr;
    explicit Film(const unsigned char* rgb):px(size_t(W)*H){
        static const std::vector<float> lin=[]{std::vector<float> t(256);for(int i=0;i<256;i++){const float a=i/255.f;t[i]=a<=.04045f?a/12.92f:std::pow((a+.055f)/1.055f,2.4f);}return t;}();
        for(size_t i=0;i<px.size();i++)px[i]={lin[rgb[3*i]],lin[rgb[3*i+1]],lin[rgb[3*i+2]]};
        pyr.w[0]=W;pyr.h[0]=H;
        for(int l=1;l<=Pyramid::L;l++){
            const int pw=pyr.w[l-1],ph=pyr.h[l-1],w=pyr.w[l]=(pw+1)/2,h=pyr.h[l]=(ph+1)/2;const std::vector<C>& s=l==1?px:pyr.v[l-1];pyr.v[l].resize(size_t(w)*h);
            auto lift=[&](C c){if(l>1)return c;const float m=std::min({c.r,c.g,c.b}),q=m*m*m*m;return c*(1+9*q*q);};
            for(int y=0;y<h;y++)for(int x=0;x<w;x++){
                const int a=2*x,b=std::min(a+1,pw-1),c=2*y*pw,d=std::min(2*y+1,ph-1)*pw;
                pyr.v[l][size_t(y)*w+x]=(lift(s[c+a])+lift(s[c+b])+lift(s[d+a])+lift(s[d+b]))*.25f;
            }
        }
    }
    static float knee(float x){return x<.70f?x:.70f+.30f*(1-std::exp(-(x-.70f)/.30f));}
    static C knee(C c){const float m=std::max({c.r,c.g,c.b});return m<=.70f?c:c*(knee(m)/m);}
    // A thin wet path: it only shifts and softens the picture behind it.
    void trail(float x0,float y0,float x1,float y1,float r,float strength){
        const float ex=x1-x0,ey=y1-y0,n=std::sqrt(ex*ex+ey*ey);if(n<2||strength<.01f)return;
        const float ux=ex/n,uy=ey/n,pad=r+4;
        const int ax=std::max(0,int(std::min(x0,x1)-pad)),bx=std::min(W-1,int(std::max(x0,x1)+pad)),ay=std::max(0,int(std::min(y0,y1)-pad)),by=std::min(H-1,int(std::max(y0,y1)+pad));
        for(int y=ay;y<=by;y++)for(int x=ax;x<=bx;x++){
            const float qx=x+.5f-x0,qy=y+.5f-y0,s=(qx*ux+qy*uy)/n;if(s<0||s>1)continue;
            const float w=r*(.35f+.65f*s),t=-qx*uy+qy*ux,e=t/(w+1.6f);if(std::abs(e)>1)continue;
            const float a=strength*step(0,.35f,s)*(1-step(.45f,1,std::abs(e))),push=-e*7*r*.35f;
            const C c=pyr.get(1.6f,x+.5f-uy*push,y+.5f+ux*push);C& o=px[size_t(y)*W+x];o=mix(o,knee(c*(1.03f-.10f*e*uy)),a);
        }
    }
    void bead(const Bead& b){
        if(b.r<.7f||b.strength<.01f)return;
        Dice d(b.seed);const float p2=6.2832f*d(),p3=6.2832f*d(),p5=6.2832f*d(),a2=.05f+.11f*d(),a3=.03f+.09f*d(),a5=.05f*d(),bend=.75f+.5f*d();
        const float soft=1.7f+.24f*b.r,reach=(b.r*1.3f+soft)*b.stretch+1;     // soft: the cover sits far inside the focus distance
        if(b.x<-reach||b.y<-reach||b.x>W+reach||b.y>H+reach)return;
        const int ax=std::max(0,int(b.x-reach)),bx=std::min(W-1,int(b.x+reach)),ay=std::max(0,int(b.y-reach)),by=std::min(H-1,int(b.y+reach));
        const float view=(95+13*b.r)*bend,level=std::log2(view/b.r)-.55f;     // the part of the picture seen through the bead
        // Overhead lamps are gathered by the curved face onto the side away from them.
        const C top=pyr.get(5.6f,b.x+(960-b.x)*.25f,95);const float lamp=std::min(1.6f,light(top)*1.5f);
        for(int y=ay;y<=by;y++)for(int x=ax;x<=bx;x++){
            const float qx=x+.5f-b.x,qy=y+.5f-b.y,along=(qx*b.dx+qy*b.dy)/b.stretch,side=-qx*b.dy+qy*b.dx;
            // blunt in front, drawn out behind
            const float len=std::sqrt(along*along+side*side);if(len>b.r*1.35f+soft)continue;
            const float th=std::atan2(side,along),edge=b.r*(1+a2*std::cos(2*th+p2)+a3*std::cos(3*th+p3)+a5*std::cos(5*th+p5)),q=len/edge;
            const float a=b.strength*(1-step(-soft,soft,len-edge));if(a<.004f)continue;
            const float u=qx/edge,v=qy/edge,m=std::min(q,1.f),g=view*(.55f+.75f*m*m);
            C c=pyr.get(level,b.x-u*g,b.y-v*g);
            const float rim=step(.55f,1.05f,q),s=u*u*1.1f+(v-.52f)*(v-.52f)*4.2f;
            c=c*(1-.46f*rim*(.70f-.30f*v))+top*(lamp*.34f*std::exp(-3.2f*s));
            C& o=px[size_t(y)*W+x];o=mix(o,knee(mix(c,o,.12f)),a);
        }
    }
    void store(unsigned char* rgb)const{
        const std::vector<float>& t=tone();auto put=[&](float a){const float s=std::sqrt(std::clamp(a,0.f,1.f))*4096;const int i=int(s);return int(t[i]+(t[i+1]-t[i])*(s-i)+.5f);};
        for(size_t i=0;i<px.size();i++){rgb[3*i]=uint8_t(put(px[i].r));rgb[3*i+1]=uint8_t(put(px[i].g));rgb[3*i+2]=uint8_t(put(px[i].b));}
    }
    static const std::vector<float>& tone(){         // sRGB from the square root of linear light: even steps in the darks
        static const std::vector<float> t=[]{std::vector<float> t(4098);for(int i=0;i<4098;i++){const float r=std::min(1.f,i/4096.f),a=r*r;t[i]=255*(a<=.0031308f?12.92f*a:1.055f*std::pow(a,1/2.4f)-.055f);}return t;}();return t;
    }
};

struct Kind{int slots;float life,small,large,cling,speed;uint32_t seed;};
}

inline void apply(unsigned char* rgb,int f){
    using namespace detail;
    if(!rgb)return;
    const float tau=float((picture(f)-1116)/50),shutter=.0095f*std::max(.38f,float((picture(f+.5)-picture(f-.5))));
    Film film(rgb);
    // Slot i is refilled again and again; everything about a bead follows from (kind, slot, refill).
    const Kind kinds[]={{960,.95f,1.4f,3.85f,.80f,90,11},{204,1.15f,3.7f,7.0f,.62f,170,23},{32,1.25f,6.9f,10.6f,.34f,300,37}};
    for(const Kind& k:kinds)for(int i=0;i<k.slots;i++){
        Dice slot(k.seed*7919u+uint32_t(i));const float life=k.life*(.6f+.8f*slot()),phase=slot()*life+8;
        const float turns=(tau+phase)/life;const int n=int(turns);const float age=(turns-n)*life,born=tau-age;
        const uint32_t id=mash(k.seed*104729u+uint32_t(i)*7907u+uint32_t(n)*31u);Dice d(id);
        const float x0=-40+d()*(W+80),y0=-30+d()*(H+60),pick=d(),size=d(),grip=d(),side=d();
        if(pick>spray(born)*allow(x0,y0,born))continue;
        const float r0=k.small+(k.large-k.small)*size*size,hold=life*k.cling*(.5f+.8f*grip);
        // Air meets the cover a little below the middle and runs outwards over it.
        float ax=x0-960,ay=y0-640;const float al=std::sqrt(ax*ax+ay*ay)+60;ax/=al;ay=ay/al-.22f;const float an=std::sqrt(ax*ax+ay*ay)+1e-4f;ax/=an;ay/=an;
        auto where=[&](float a,float& x,float& y){
            const float t=std::max(0.f,a-hold),go=k.speed*(.6f+.8f*side)*(t*t*2.1f+.10f*t),sway=std::min(9.f,go*.10f)*noise(go/46+7*side,id);
            x=x0+ax*go-ay*sway;y=y0+ay*go+ax*sway;return go;
        };
        float x,y,px,py;const float go=where(age,x,y),was=where(age-shutter,px,py),fast=(go-was);
        const float land=step(0,.022f,age),end=1-step(.80f*life,life,age),shed=1-std::min(.45f,go/900);       // loses water as it runs
        const float r=r0*shed*(.55f+.45f*end)*(1+.35f*(1-step(0,.05f,age)));     // spreads as it hits, then draws together
        const bool heavy=k.seed==37;
        if(heavy&&go>3){
            float hx=x,hy=y;const int parts=7;const float span=std::min(.30f,age-hold);
            for(int s=1;s<=parts;s++){float bx,by;where(age-span*s/parts,bx,by);film.trail(bx,by,hx,hy,r*.64f*(1-.09f*(s-1)),.82f*end*(1-(s-1)/float(parts)));hx=bx;hy=by;}
            // beads pinched off along the path stay behind, then shrink away
            for(int s=1;s<=9;s++){
                const float mark=s*(17+13*side);if(mark>go)break;float lo=hold,hi=age,bx,by;for(int e=0;e<14;e++){const float m=.5f*(lo+hi);if(where(m,bx,by)<mark)lo=m;else hi=m;}
                Dice c(id+uint32_t(s)*613u);const float left=age-lo,keep=.16f+.30f*c(),fade=1-step(.4f*keep+.05f,keep+.12f,left);if(c()>.72f)continue;
                film.bead({bx+(c()-.5f)*r0*.7f,by+(c()-.5f)*r0*.7f,r0*(.15f+.17f*c())*(.6f+.4f*fade),ax,ay,1.12f,.80f*fade*end*step(0,.012f,left),mash(id+s)});
            }
        }
        const float body=std::min(.45f,go/260);
        film.bead({x,y,r,ax,ay,1+.05f+body+std::min(.8f,fast/(2*r)),land*end*(heavy?.88f:.84f),id});
    }
    film.store(rgb);
}
}
