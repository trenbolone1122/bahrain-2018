#include <vector>
#include <string>
#include <map>
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <cstdlib>
#include <cassert>
#include <cstring>
using namespace std;
using RGB=vector<unsigned char>;
constexpr int W=1920,H=1080,N=W*H*3;
struct Color{float r,g,b;};
constexpr Color mint{86,245,209},gold{255,187,95},paper{249,251,249},ink{8,14,21};
struct Sprite{int w,h;RGB v;};
struct Sample{float speed;int gear;float angle;};
static map<string,Sprite> type;
static map<int,Sample> data44;
static RGB pic(N),aux(N);
static void blend(int x,int y,Color c,float a){
    if((unsigned)x>=W||(unsigned)y>=H||a<=0)return;
    unsigned char *p=&pic[(y*W+x)*3];
    p[0]=int(p[0]+a*(c.r-p[0])+.5f);
    p[1]=int(p[1]+a*(c.g-p[1])+.5f);
    p[2]=int(p[2]+a*(c.b-p[2])+.5f);
}
static float lim(float x){return clamp(x,0.f,1.f);}
static float ease(float x){float u=lim(x);return u*u*(3-2*u);}
static void rect(int x,int y,int w,int h,Color c,float a){
    for(int j=0;j<h;j++)for(int i=0;i<w;i++)blend(x+i,y+j,c,a);
}
static int text(const string &key,int x,int y,float a=1.f){
    auto &s=type.at(key);
    for(int j=0;j<s.h;j++)for(int i=0;i<s.w;i++){
        auto p=s.v.data()+4*(j*s.w+i);
        if(p[3])blend(x+i,y+j,Color{float(p[0]),float(p[1]),float(p[2])},a*(p[3]/255.f));
    }
    return s.w;
}
static void shade(bool lower,float alpha,int height=282){
    if(alpha<=0)return;
    for(int y=0;y<height;y++){
        int j=lower?H-1-y:y;
        float a=alpha*ease(1-float(y)/height);
        for(int x=0;x<W;x++)blend(x,j,ink,a);
    }
}
static void tag(string name,int x,int y,float a){
    rect(x,y,5,24,name=="rig"?gold:mint,a);
    text(name,x+18,y+3,a);
}
static void cap(int f,int a,int b,string label,string note,bool hero=false){
    float k=ease(float(f-a)/13)*ease(float(b-1-f)/13);
    if(k<=0)return;
    shade(true,k*.83f,hero?350:310);
    int h=hero?918:940,dy=round(14*(1-k));
    if(!label.empty())tag(label,84,h-50+dy,k);
    if(!note.empty())text(note,note=="cars"?272:84,h+dy,k);
}
static void number(int value,int x,int y,float a){
    string s=to_string(abs(value));int n=s.size();
    for(int j=0;j<n;j++)text(string("d")+s[j],x+22*(3-n+j),y,a);
}
static void gauge(int f,float a,bool two){
    auto v=data44.at(f);
    shade(false,.75f*a,235);
    tag("rig",76,62,a);
    number(round(v.angle),72,110,a);text("degree",139,107,a);text(v.angle<0?"left":"right",165,116,a);
    rect(207,122,170,4,paper,a*.4f);
    int dot=round(83*clamp(v.angle/170.f,-1.f,1.f));
    rect(292+min(0,dot),120,abs(dot)+1,8,gold,a);
    rect(290+dot,114,5,20,paper,a);
    if(two){
        tag("board",W/2+65,62,a);
        number(round(v.speed),W/2+60,110,a);
        text("km",W/2+140,116,a);
        text("gear",W/2+224,116,a);
        number(v.gear,W/2+248,110,a);
    }
}
static void load(){
    ifstream t("labels.bin",ios::binary);char k[32];
    while(t.read(k,32)){
        Sprite s;t.read((char*)&s.w,4);t.read((char*)&s.h,4);
        s.v.resize(size_t(s.w)*s.h*4);
        if(!t.read((char*)s.v.data(),s.v.size()))throw runtime_error("incomplete label");
        type[k]=move(s);
    }
    ifstream pts("wheel.dat");string tag;int f;
    while(pts>>tag>>f){auto &d=data44[f];pts>>d.speed>>d.gear>>d.angle;}
    assert(data44.size()==376);
}
int main(int argc,char **argv)try{
    ios::sync_with_stdio(false);cin.tie(nullptr);load();
    int a=argc==2?atoi(argv[1]):0,b=argc==2?a+1:1438;
    ifstream insets("hand.rgb",ios::binary);
    RGB before(N),after(N);
    if(!ifstream("dry.rgb",ios::binary).read((char*)before.data(),N)||
       !ifstream("real.rgb",ios::binary).read((char*)after.data(),N))throw runtime_error("missing held race images");
    for(int f=a;f<b;f++){
        if(!cin.read((char*)pic.data(),N))throw runtime_error("truncated frame "+to_string(f));
        if(f<216)cap(f,0,180,"intro","headline",true);
        else if(f<405){
            // The first and last frames match the two race plates. All
            // intervening magnification is a true camera move on the mesh.
            int z=min(f-216,404-f);
            if(z<13){
                const RGB& scene=f<280?before:after;
                float w=ease((z-2)/10.f);
                for(int i=0;i<N;i++)pic[i]=int(scene[i]+(pic[i]-scene[i])*w+.5f);
            }
            cap(f,243,380,"mesh","geometry");
        }
        else if(f<603){
            float k=ease((f-404)/8.f)*ease((603.f-f)/10.f);
            shade(false,.60f*k,173);
            if(!std::getenv("BH_CG_ONLY"))tag("path",76,62,k);
            cap(f,414,593,"","cars");
        }
        else if(f<803){
            float k=ease((f-603)/12.f);
            gauge(f-603+1345,k,false);cap(f,610,801,"","hands");
        }else if(f<963){
            // Both pictures are cropped at native scale, never stretched.
            if(argc==2)insets.seekg(int64_t(f-803)*N);
            if(!insets.read((char*)aux.data(),N))throw runtime_error("missing inset");
            for(int y=0;y<H;y++){
                auto dst=pic.data()+y*W*3;
                memmove(dst+960*3,dst+510*3,960*3);
                memcpy(dst,aux.data()+y*W*3+480*3,960*3);
            }
            rect(958,0,4,H,paper,.97f);
            gauge(f-803+1385,ease((962.f-f)/10.f),true);cap(f,804,962,"","sync");
        }else if(f>=963&&f<1283){cap(f,1122,1277,"weather","frozen");}
        else if(f>=1283){cap(f,1283,1414,"exit","outside");}
        if(!cout.write((char*)pic.data(),N))throw runtime_error("stream error");
    }
}catch(const exception &e){cerr<<e.what()<<endl;return 1;}
