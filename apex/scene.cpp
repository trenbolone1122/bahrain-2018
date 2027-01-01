#include "scene.h"
#include <stdexcept>
#include <cctype>

int Scene::mat(V color,float rough,float metal,int finish,float coat,V emission,int tex){
    mats.push_back({color,rough,metal,emission,finish,tex,coat});
    return int(mats.size())-1;
}
int Scene::texture(std::string name){
    if(name.find('/')==std::string::npos)name="assets/"+name;
    auto it=std::find(textures.begin(),textures.end(),name);
    if(it!=textures.end())return int(it-textures.begin());
    textures.push_back(name);return int(textures.size())-1;
}
void Scene::smooth(Vert a,Vert b,Vert c,int m){
    V norm=cross(b.p-a.p,c.p-a.p);
    if(dot(norm,norm)<1e-23f)return;
    if(dot(norm,a.n+b.n+c.n)<0) std::swap(b,c);
    tris.push_back({a,b,c,m});
}
void Scene::tri(V a,V b,V c,int m){
    V n=unit(cross(b-a,c-a));
    smooth({a,n,{0,0}},{b,n,{1,0}},{c,n,{0,1}},m);
}
void Scene::quad(V a,V b,V c,V d,int m,float u,float v){
    V n=unit(cross(b-a,d-a)+cross(c-b,a-b));
    if(len(n)<.5f)n=unit(cross(b-a,c-a));
    smooth({a,n,{0,0}},{b,n,{u,0}},{c,n,{u,v}},m);
    smooth({a,n,{0,0}},{c,n,{u,v}},{d,n,{0,v}},m);
}
void Scene::obox(V c,V x,V y,V z,int m){
    if(dot(cross(x,y),z)<0)z=-z;
    for(int i=0;i<3;i++){
        quad(c+z-x-y,c+z+x-y,c+z+x+y,c+z-x+y,m);
        quad(c-z-x+y,c-z+x+y,c-z+x-y,c-z-x-y,m);
        V o=x;x=y;y=z;z=o;
    }
}
void Scene::box(V c,V h,int m,float bevel){
    h={std::abs(h.x),std::abs(h.y),std::abs(h.z)};
    float r=std::min({bevel,h.x*.98f,h.y*.98f,h.z*.98f});
    if(r<1e-6f){obox(c,{h.x,0,0},{0,h.y,0},{0,0,h.z},m);return;}
    V core=h-V(r,r,r);
    // A tessellated chamfer with analytic normals based on distance to an inner box.
    for(int i=0;i<3;i++) for(int sign:{-1,1}){
        int j=(i+1)%3,k=(i+2)%3;
        const int n=r<.0015f?1:2,N=n*2+1;
        auto val=[&](int ax,int q){return q<=n?-h[ax]+r*q/n:core[ax]+r*(q-n-1)/n;};
        auto point=[&](int a,int b){
            V p;p[i]=h[i]*sign;p[j]=val(j,a);p[k]=val(k,b);
            V inner;
            for(int d=0;d<3;d++)inner[d]=std::clamp(p[d],-core[d],core[d]);
            V normal=unit(p-inner);
            return Vert{c+inner+normal*r,normal,{p[j]/(2*h[j])+.5f,p[k]/(2*h[k])+.5f}};
        };
        for(int u=0;u<N;u++)for(int v=0;v<N;v++){
            Vert a=point(u,v),b=point(u+1,v),d=point(u,v+1),e=point(u+1,v+1);
            smooth(a,b,e,m);smooth(a,e,d,m);
        }
    }
}
static V perpendicular(V n){
    return unit(cross(n,std::abs(n.z)<.84f?V{0,0,1}:V{0,1,0}));
}
void Scene::cyl(V a,V b,float radius,int m,int n,bool caps){
    if(radius<=0||len(b-a)<1e-7f)return;
    V d=unit(b-a),u=perpendicular(d),v=cross(d,u);
    V last=u;
    for(int i=0;i<n;i++){
        float f=float(i)/n,g=(i+1.f)/n;
        V next=i+1==n?u:u*std::cos(TAU*g)+v*std::sin(TAU*g);
        Vert x{a+last*radius,last,{f,0}},y{a+next*radius,next,{g,0}},z{b+next*radius,next,{g,1}},w{b+last*radius,last,{f,1}};
        smooth(x,y,z,m);smooth(x,z,w,m);
        if(caps){tri(a,y.p,x.p,m);tri(b,w.p,z.p,m);}
        last=next;
    }
}
void Scene::tube(const std::vector<V>& path,float radius,int m,int n){
    if(path.size()<2||radius<=0)return;
    std::vector<V> p;
    for(auto a:path) if(p.empty()||len(a-p.back())>1e-7f)p.push_back(a);
    if(p.size()<2)return;
    const int end=int(p.size())-1;
    bool closed=end>2&&len(p[0]-p[end])<1e-6f;
    std::vector<Vert> prev(n+1),cur(n+1),first(n+1);
    V u;float length=0;
    for(int i=0;i<=end;i++){
        V before=(i==0?(closed?p[end-1]:p[0]):p[i-1]);
        V after=(i==end?(closed?p[1]:p[end]):p[i+1]);
        V axis=unit(unit(p[i]-before)+unit(after-p[i]));
        if(len(axis)<.5f)axis=unit(after-p[i]);
        u=unit(u-axis*dot(axis,u));
        if(len(u)<.5f)u=perpendicular(axis);
        V v=cross(axis,u);
        if(i)length+=len(p[i]-p[i-1]);
        for(int j=0;j<=n;j++){
            float s=j/float(n);
            V normal=u*std::cos(TAU*s)+v*std::sin(TAU*s);
            cur[j]={p[i]+normal*radius,normal,{s,length}};
            if(closed&&i==end){cur[j]=first[j];cur[j].uv.v=length;}
        }
        if(!i)first=cur;
        if(i)for(int j=0;j<n;j++){
            smooth(prev[j],prev[j+1],cur[j+1],m);
            smooth(prev[j],cur[j+1],cur[j],m);
        }
        prev.swap(cur);
    }
    if(!closed) for(int j=0;j<n;j++){
        tri(p[0],first[j+1].p,first[j].p,m);tri(p[end],prev[j].p,prev[j+1].p,m);
    }
}
void Scene::sphere(V c,V radii,int m,int n,int s){
    V inv{1/std::max(1e-8f,radii.x),1/std::max(1e-8f,radii.y),1/std::max(1e-8f,radii.z)};
    auto pt=[&](int a,int b){
        float u=a/float(n),v=b/float(s),phi=TAU*u,theta=(v-.5f)*PI;
        V w{std::cos(phi)*std::cos(theta),std::sin(phi)*std::cos(theta),std::sin(theta)};
        return Vert{c+w*radii,unit(w*inv),{u,v}};
    };
    for(int j=0;j<s;j++)for(int i=0;i<n;i++){
        Vert a=pt(i,j),b=pt(i+1,j),e=pt(i+1,j+1),d=pt(i,j+1);
        if(j>0)smooth(a,b,e,m);
        if(j<s-1)smooth(a,e,d,m);
    }
}
void Scene::rectLight(V c,V u,V v,V e){
    if(len(cross(u,v))<1.e-10f)throw std::runtime_error("zero area light");
    int m=mat({.9f,.9f,.9f},.45f,0,PLAIN,0,e);lights.push_back({c,u,v,e,m});
    quad(c-u-v,c+u-v,c+u+v,c-u+v,m);
}
void Scene::label(std::string text,V c,V right,V up,float h,int m){
    static const char* chars="0123456789ABCDEFGHIJKLMNOPQRSTUVWXYZ-./:+_";
    static const uint8_t glyph[][7]={
    {14,17,19,21,25,17,14},{4,12,4,4,4,4,14},{14,17,1,2,4,8,31},{30,1,1,14,1,1,30},{2,6,10,18,31,2,2},
    {31,16,16,30,1,1,30},{14,16,16,30,17,17,14},{31,1,2,4,8,8,8},{14,17,17,14,17,17,14},{14,17,17,15,1,1,14},
    {14,17,17,31,17,17,17},{30,17,17,30,17,17,30},{15,16,16,16,16,16,15},{30,17,17,17,17,17,30},
    {31,16,16,30,16,16,31},{31,16,16,30,16,16,16},{15,16,16,23,17,17,15},{17,17,17,31,17,17,17},
    {14,4,4,4,4,4,14},{7,2,2,2,2,18,12},{17,18,20,24,20,18,17},{16,16,16,16,16,16,31},
    {17,27,21,21,17,17,17},{17,25,21,21,19,17,17},{14,17,17,17,17,17,14},{30,17,17,30,16,16,16},
    {14,17,17,17,21,18,13},{30,17,17,30,20,18,17},{15,16,16,14,1,1,30},{31,4,4,4,4,4,4},
    {17,17,17,17,17,17,14},{17,17,17,17,17,10,4},{17,17,17,21,21,21,10},{17,17,10,4,10,17,17},
    {17,17,10,4,4,4,4},{31,1,2,4,8,16,31},{0,0,0,31,0,0,0},{0,0,0,0,0,0,4},{1,1,2,4,8,16,16},
    {0,0,4,0,4,0,0},{0,4,4,31,4,4,0},{0,0,0,0,0,0,31}};
    for(size_t i=0;i<text.size();i++){
        auto k=std::string(chars).find(std::toupper((unsigned char)text[i]));if(k==std::string::npos)continue;
        V at=c+right*((float(i)-.5f*(text.size()-1))*.8f*h);
        for(int y=0;y<7;y++)for(int x=0;x<5;x++){
            if(!(glyph[k][y]&(16>>x)))continue;
            int end=x+1;while(end<5&&(glyph[k][y]&(16>>end)))end++;
            V p=at+right*((x-2.5f)*h*.13333f)+up*((2.5f-y)*h/7);
            V u=right*((end-x)*h*.13333f),v=up*(h/7);
            quad(p,p+u,p+u+v,p+v,m);x=end-1;
        }
    }
}
