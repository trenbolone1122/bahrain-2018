// Native 50 Hz, 1920x1080. Consume exactly one render per exposed picture; the three fully
// covered replay frames use procedural motion. Stop on the last race exposure.
#include <algorithm>
#include <cstdint>
#include <cmath>
#include <string>
#include <array>
#include <fstream>
#include <iostream>
#include <vector>
#include <stdexcept>
using namespace std;
constexpr int W=1920,H=1080,N=W*H*3;
using Image=vector<unsigned char>;
struct V{double x=0,y=0;};
static float smooth(float x){x=clamp(x,0.f,1.f);return x*x*(3.f-2.f*x);}
static Image asset(string name,int size){
    ifstream f(name,ios::binary);Image b(size);
    if(!f.read((char*)b.data(),size)||f.peek()!=EOF)throw runtime_error(name+" wrong byte count");
    return b;
}
static void mixpx(unsigned char* p,const unsigned char* a,float q){
    for(int c=0;c<3;c++)p[c]=uint8_t(p[c]+(float(a[c])-p[c])*q+.5f);
}
static void lower(Image& frame,const Image& layer,int w,int x0,int y0,float t,float off,bool onboard){
    if(t<0||off<0)return;
    const int tile=92;
    const float open=onboard?smooth((t-32)/26.f):smooth(t/20.f);
    int cap=onboard?int((w-tile)*open+tile):std::min(w,int(1.f+w*open));
    int start=0;
    for(int y=0;y<93;y++){
        for(int x=start;x<cap;x++){
            auto* dst=&frame[3*((y0+y)*W+x0+x)];
            bool badge=onboard && x>=cap-tile;
            const auto* src=&layer[4*(y*w+(badge?w-(cap-x):x))];
            float v=(src[3]/255.f)*smooth((t+.25f)/(onboard?10.f:9.f))*smooth((off+.5f)/11.f);
            if(onboard&&t<32){
                float pos=smooth((t-6.f)/12.f);
                if(x>2+pos*(tile-2))continue;
            }
            if(!onboard && t<20.f && x>cap-12){
                const unsigned char swatch[3]={uint8_t(onboard?23:242),uint8_t(onboard?216:38),uint8_t(onboard?191:30)};
                mixpx(dst,swatch,v);
            }else{
                mixpx(dst,src,v);
                const unsigned char pale[3]={193,195,199};
                float k=onboard?1.f-smooth((t-35.f)/37.f):1.f-smooth((t-15.f)/25.f);
                if(badge&&t<57.f){
                    unsigned char mint[3]={29,216,186};
                    float a=(x+y*2)%9<4?.50f:.30f;
                    if(src[1]<128)mixpx(dst,mint,v*a);
                }else if(src[0]<75&&src[1]<75)mixpx(dst,pale,v*k*.68f);
            }
        }
    }
}
static void replay(Image& frame,const Image& art,int f){
    for(int j=0;j<H;j++)for(int i=0;i<W;i++){
        int p=3*(j*W+i);
        float d=(i+.94f*j)/(W+.94f*H);
        float edge=f<1097?((f-1071+.6f)/23.f-d):(d-(f-1097+.5f)/17.f);
        float cover=smooth((edge+.034f)/.14f);
        if(f>=1094&&f<=1096)cover=1;
        if(cover>0){
            mixpx(frame.data()+p,art.data()+p,cover);
            float u=i+.94f*j-(f-1089)*133.f-1140.f;
            if(abs(u)<240.f&&i+.94f*j>857.f&&i+.94f*j<1902.f&&j>354&&j<720){
                float gain=1.f-abs(u)/240.f;gain=gain*gain*.23f*cover;
                const unsigned char hi[3]={255,248,231};mixpx(frame.data()+p,hi,gain);
            }
        }
    }
}
static void endcard(Image& frame,const Image& art,const vector<V>& circuit,int f){
    // The left edge of the picture remains fixed behind the sliding panels.
    // Midpoints measured on each source frame. The edge softens with its velocity.
    constexpr int lead[46]={21,56,102,160,231,320,421,532,646,761,870,973,1067,1154,1231,1302,1367,1425,1478,1526,1570,1610,1646,1679,1709,1736,1760,1782,1802,1821,1837,1851,1864,1875,1885,1893,1900,1906,1911,1915,1918,1920,1920,1920,1920,1920};
    constexpr int trail[46]={0,0,0,0,25,61,109,171,248,339,443,556,671,786,894,995,1087,1171,1248,1316,1380,1440,1490,1538,1580,1618,1652,1686,1714,1740,1764,1788,1808,1824,1840,1854,1866,1878,1888,1896,1902,1908,1912,1916,1918,1920};
    int n=f-1553;int front=n<46?lead[n]:1920;
    int panel=n<46?trail[n]:1920;
    int blur1=front==W?0:max(2,int(.21f*(front-lead[max(0,n-1)])));
    int blur2=panel==0||panel==W?0:max(2,int(.21f*(panel-trail[max(0,n-1)])));
    const unsigned char dark[3]={31,31,46};
    if(panel==W)frame=art;
    else for(int y=0;y<H;y++){
        int row=W*3*y;
        int first=max(panel-blur2,0);
        copy_n(art.data()+row,first*3,frame.data()+row);
        for(int x=first;x<min(W,front+blur1);x++){
            auto* px=frame.data()+row+x*3;
            mixpx(px,dark,blur1?smooth(.5f+(front-x)/(2.f*blur1)):1.f);
            if(blur2&&x<panel+blur2)mixpx(px,art.data()+row+x*3,smooth(.5f+(panel-x)/(2.f*blur2)));
        }
    }
    if(f<1598||circuit.size()<220)return;
    double t=(f-1598.)/(2045.-1598.);
    // Dot covers the highlighted straight and first three corners; slow into the hairpin.
    double a=t<=.47?144*t/.47:t<=.71?144+(t-.47)*18/.24:162+(t-.71)*53/.29;
    int k=min(int(a),214);double u=a-k;
    double x=circuit[k].x*(1-u)+circuit[k+1].x*u,y=circuit[k].y*(1-u)+circuit[k+1].y*u;
    for(int j=int(y)-23;j<int(y)+24;j++)for(int i=int(x)-23;i<int(x)+24;i++){
        double r=hypot(i-x,j-y);if(r>22)continue;
        const unsigned char white[3]={255,252,251},red[3]={228,22,31};
        auto* dst=frame.data()+3*(j*W+i);
        mixpx(dst,white,smooth(float(22-r))*.18f);
        mixpx(dst,red,smooth(float(16-r)));mixpx(dst,white,smooth(float(12-r)));
    }
}
int main(int argc,char** argv)try{
    ios::sync_with_stdio(false);cin.tie(nullptr);
    Image intro=asset("intro.bin",724*93*4),onboard=asset("onboard.bin",608*93*4);
    Image trans=asset("replay.bin",N),rgb(N);
    int plates=0;
    int begin=argc>1?stoi(argv[1]):0,end=argc>2?stoi(argv[2]):1594;
    for(int f=begin;f<end;++f){
        if(f<1094||(f>=1097 && f<1594)){
            if(!cin.read((char*)rgb.data(),N))throw runtime_error("missing plate "+to_string(f));
            plates++;
        }
        if(f>=12&&f<=321)lower(rgb,intro,724,314,915,f-12,321-f,false);
        if(f>=1138&&f<=1435)lower(rgb,onboard,608,314,915,f-1138,1435-f,true);
        if(f>=1071&&f<=1113)replay(rgb,trans,f);
        if(!cout.write((char*)rgb.data(),N))throw runtime_error("master stream closed");
    }
    if(cin.peek()!=EOF)throw runtime_error("unused input frames");
    cerr<<"COMPOSITE "<<plates<<" plates / "<<end-begin<<" frames"<<endl;
}catch(const exception& e){cerr<<e.what()<<endl;return 2;}
