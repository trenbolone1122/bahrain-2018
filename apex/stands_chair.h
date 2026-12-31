#pragma once
// Moulded two-part stadium chair on a galvanised frame: separate pan and back, as in 2016 and 2018 spectator photographs.
#include "scene.h"
namespace standchair{
inline V bez(const std::vector<V>& c,float t){          // Catmull-Rom through c
    int n=int(c.size())-1;float q=std::clamp(t,0.f,1.f)*n;int i=std::min(int(q),n-1);float u=q-i;
    V a=c[std::max(i-1,0)],b=c[i],d=c[i+1],e=c[std::min(i+2,n)];
    return b+(d-a)*(.5f*u)+(a*2-b*5+d*4-e)*(.5f*u*u)+(b*3-a-d*3+e)*(.5f*u*u*u);
}
// `line` runs along the chair, `bow` lifts the outer edges towards the sitter, `roll` turns the rim away from them.
// The sheet is a rounded rectangle: extra grid lines sit in the corner zone so outline and rim stay round close up.
inline void shell(Scene& S,const std::vector<V>& line,float half,float corner,float bow,float roll,int m){
    const float T=.0045f;const int C=4,M=5,N=2*C+M;
    std::vector<V> pts;std::vector<float> arc;for(int i=0;i<=160;i++){pts.push_back(bez(line,i/160.f));arc.push_back(i?arc.back()+len(pts[i]-pts[i-1]):0);}
    const float L=arc.back(),hl=L*.5f;
    auto on=[&](float s){s=std::clamp(s,0.f,L);int i=1;while(i<160&&arc[i]<s)i++;return mix(pts[i-1],pts[i],(s-arc[i-1])/(arc[i]-arc[i-1]));};
    auto up=[&](float s){V d=unit(on(std::min(L,s+.012f))-on(std::max(0.f,s-.012f)));V n(-d.z,0,d.x);if(n.z<0)n=-n;if(std::fabs(n.z)<.5f&&n.x<0)n=-n;return n;};
    auto line1=[&](float h){std::vector<float> g;for(int i=0;i<C;i++){float q=1-float(i)/C;g.push_back(-h+corner*(1-std::sin(q*PI*.5f)));}for(int i=0;i<=M;i++)g.push_back(-h+corner+(2*h-2*corner)*i/M);for(int i=1;i<=C;i++)g.push_back(h-corner+corner*std::sin(float(i)/C*PI*.5f));return g;};
    const auto gy=line1(half),gs=line1(hl);
    auto mid=[&](float y,float s){                              // y across, s along, both from the centre
        float dy=std::max(0.f,std::fabs(y)-(half-corner)),ds=std::max(0.f,std::fabs(s)-(hl-corner)),q=std::max(dy,ds)/corner;
        if(dy>0&&ds>0){float k=std::max(dy,ds)/std::sqrt(dy*dy+ds*ds);y=std::copysign(half-corner+dy*k,y);s=std::copysign(hl-corner+ds*k,s);}
        return on(hl+s)+V(0,y,0)+up(hl+s)*(bow*(y/half)*(y/half)-roll*std::pow(std::min(1.f,q),2.4f));};
    auto nor=[&](float y,float s){const float h=.004f;V n=unit(cross(mid(std::min(half,y+h),s)-mid(std::max(-half,y-h),s),mid(y,std::min(hl,s+h))-mid(y,std::max(-hl,s-h))));return dot(n,up(hl+s))<0?-n:n;};
    const int W=N+1;std::vector<Vert> f(W*W),g(W*W);
    for(int j=0;j<W;j++)for(int i=0;i<W;i++){V p=mid(gy[i],gs[j]),n=nor(gy[i],gs[j]);UV uv{float(i)/N,float(j)/N};f[j*W+i]={p+n*(T*.5f),n,uv};g[j*W+i]={p-n*(T*.5f),-n,uv};}
    auto one=[&](Vert a,Vert b,Vert c){V k=cross(b.p-a.p,c.p-a.p);if(len(k)<2e-9f)return;if(dot(k,a.n+b.n+c.n)<0)std::swap(b,c);S.smooth(a,b,c,m);};
    auto put=[&](Vert a,Vert b,Vert c,Vert d){if(len(a.p-c.p)<=len(b.p-d.p)){one(a,b,c);one(a,c,d);}else{one(a,b,d);one(b,c,d);}};
    for(int j=0;j<N;j++)for(int i=0;i<N;i++){int k=j*W+i;put(f[k],f[k+1],f[k+W+1],f[k+W]);put(g[k],g[k+1],g[k+W+1],g[k+W]);}
    V centre=on(hl);std::vector<int> rim;for(int i=0;i<N;i++)rim.push_back(i);for(int j=0;j<N;j++)rim.push_back(j*W+N);for(int i=N;i>0;i--)rim.push_back(N*W+i);for(int j=N;j>0;j--)rim.push_back(j*W);
    const int R=int(rim.size());std::vector<V> out(R);
    for(int i=0;i<R;i++){V t=f[rim[(i+1)%R]].p-f[rim[(i+R-1)%R]].p,o=unit(cross(t,f[rim[i]].n));out[i]=dot(o,f[rim[i]].p-centre)<0?-o:o;}
    for(int i=0;i<R;i++){int k=rim[i],l=rim[(i+1)%R];Vert a=f[k],b=f[l],c=g[l],d=g[k];a.n=unit(a.n*.5f+out[i]);b.n=unit(b.n*.5f+out[(i+1)%R]);c.n=unit(c.n*.5f+out[(i+1)%R]);d.n=unit(d.n*.5f+out[i]);one(a,b,c);one(a,c,d);}
}
inline void bar(Scene& S,V a,V b,V side,float w,float h,int m){   // rectangular section from a to b
    V d=(b-a)*.5f,s=unit(side-unit(d)*dot(side,unit(d))),t=unit(cross(d,s));S.obox((a+b)*.5f,d,s*w,t*h,m);
}
inline void build(Scene& S,V colour,float rough){
    const int shellM=S.mat(colour,rough,0,PLAIN,.22f),steel=S.mat(rgb(0x9fa4a6),.42f,.85f),bolt=S.mat(rgb(0x4a4d50),.35f,.9f);
    // Pan: level under the hips, dished at the sides, rolled down at the front lip. Top surface is z = 0 at x = 0.
    shell(S,{{-.196f,0,.020f},{-.150f,0,.004f},{-.060f,0,-.0022f},{.050f,0,-.0022f},{.150f,0,.000f},{.205f,0,-.006f},{.232f,0,-.034f}},.221f,.058f,.012f,.010f,shellM);
    // Back: starts 0.21 m behind the hips, leans about 10 degrees and rolls back at the head.
    shell(S,{{-.214f,0,.070f},{-.222f,0,.130f},{-.236f,0,.220f},{-.252f,0,.310f},{-.268f,0,.366f}},.221f,.066f,.014f,.010f,shellM);
    for(float s:{-1.f,1.f}){
        const float y=s*.188f;const V side(0,1,0);
        bar(S,{-.150f,y,-.434f},{-.232f,y,-.020f},side,.006f,.019f,steel);          // rear leg
        bar(S,{-.232f,y,-.020f},{-.258f,y,.215f},side,.006f,.016f,steel);           // back upright
        bar(S,{-.226f,y,-.034f},{.165f,y,-.030f},side,.006f,.014f,steel);           // pan arm
        bar(S,{-.168f,y,-.330f},{.090f,y,-.044f},side,.005f,.011f,steel);           // brace
        S.obox({-.140f,y,-.4365f},{.052f,0,0},{0,.026f,0},{0,0,.0035f},steel);       // foot plate on the tread
        S.cyl({-.112f,y,-.433f},{-.112f,y,-.423f},.008f,bolt,6);
        S.cyl({-.263f,y-.0f,.155f},{-.250f,y,.157f},.009f,bolt,6);
    }
    S.cyl({-.176f,-.188f,-.300f},{-.176f,.188f,-.300f},.011f,steel,8,false);
    S.cyl({.060f,-.188f,-.032f},{.060f,.188f,-.032f},.010f,steel,8,false);
}
}
