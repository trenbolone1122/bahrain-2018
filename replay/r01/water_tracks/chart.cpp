// SI, source road frame. Exports sections or shared-edge pieces, never a renderer.
#include "bh_track.h"
#include <array>
#include <cstdint>
#include <cstdio>
#include <string>
#include <vector>

namespace {
constexpr int rows=31600, cols=1120;
constexpr float ds=.05f, dd=.025f;
using Row=std::array<float,6>;

float noise(int i,int j,unsigned salt){
    uint32_t z=unsigned(i)*0x8da6b343u ^ unsigned(j)*0xd8163841u ^ salt;
    z^=z>>16; z*=0x7feb352du; z^=z>>15; z*=0x846ca68bu; z^=z>>16;
    return float(z&65535u)/65535.f - .5f;
}

// Adjacent cells share exactly the same corner, including the sub-cell
// irregularity. The .25 m mesh pitch integrates five .05 m fluid rows.
std::array<float,6> corner(int i,int j){
    const double s=-380. + double(i)*.25 + .067*noise(i,j,7);
    const float d=-14.f+float(j)*dd+.010f*noise(i,j,23);
    const auto r=bh::road(s);
    const V p=r.p+r.left*d;
    const V n=bh::groundNormal(p.x,p.y);
    // Physical 3-D micro-relief plus a mild aggregate normal, aligned to the
    // paving not the camera. Keep the binder above rubber but below 3 mm paint.
    float z=bh::ground(p.x,p.y)+.00232f+.00018f*noise(i,j,51);
    V q=unit(n + r.left*(.103f*noise(i,j,57)) + r.forward*(.065f*noise(i,j,95)));
    return {p.x,p.y,z,q.x,q.y,q.z};
}
}

int main(int argc,char**argv){
    static_assert(sizeof(int32_t)==4 && sizeof(float)==4);
    if(argc!=2)return 1;
    if(std::string(argv[1])=="rows"){
        std::vector<Row> out;
        for(int i=0;i<rows;i++){
            auto r=bh::road(-380.+(i+.5)*.05);
            out.push_back({r.p.x,r.p.y,r.left.x,r.left.y,r.wr,r.wl});
        }
        return std::fwrite(out.data(),sizeof(Row),out.size(),stdout)==out.size()?0:2;
    }
    if(std::string(argv[1])!="pieces")return 1;
    int32_t cells[4096];
    std::vector<std::array<float,6>> out(4096*4);
    for(;;){
        const size_t size=std::fread(cells,sizeof(int32_t),4096,stdin);
        if(!size)break;
        for(size_t k=0;k<size;k++){
            const int i=cells[k]/cols,j=cells[k]%cols;
            if(cells[k]<0 || i>=rows/5)return 3;
            out[4*k+0]=corner(i,j);
            out[4*k+1]=corner(i+1,j);
            out[4*k+2]=corner(i+1,j+1);
            out[4*k+3]=corner(i,j+1);
        }
        if(std::fwrite(out.data(),sizeof(out[0]),4*size,stdout)!=4*size)return 2;
    }
    return std::ferror(stdin)||std::fflush(stdout);
}
