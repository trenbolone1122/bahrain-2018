"""Bake the existing cover kinematics on the real eight-sample race clock.

Only slot motion is reused from cover.h. No film, image, postprocessing or
lighting is passed to this solver. The near field sets a landing probability,
not the putative trajectory of a particular millimetre-scale droplet.
"""
import os,subprocess as sp,tempfile,json,hashlib
from pathlib import Path
import numpy as np

def read(p):return json.loads(p.read_text())
def sha(p):
    with p.open('rb') as h:return hashlib.file_digest(h,'sha256').hexdigest()
def solver(src):
    a=src.index('const Kind kinds[]')
    loop=src[a:src.index('film.store(rgb);',a)]
    assert loop.count('spray(born)')==1 and 'rgb' not in loop and 'pyr' not in loop
    return r"""
#include "cover.h"
#include <iostream>
#include <array>
using namespace cover::detail;
using Row=std::array<float,16>;
std::vector<std::array<double,2>> flux;
float incoming(float born){
    double t=born+2.44;
    auto i=std::lower_bound(flux.begin(),flux.end(),t,[](const auto& a,double t){return a[0]<t;});
    double q;
    if(i==flux.begin())q=flux.front()[1];
    else if(i==flux.end())q=flux.back()[1];
    else{auto p=i-1;double f=(t-(*p)[0])/((*i)[0]-(*p)[0]);q=(*p)[1]*(1-f)+(*i)[1]*f;}
    // A small ambient rain contribution, then the approaching tyre spray.
    return std::min(.96f,(.065f+.82f*std::sqrt(float(q)))*(.64f+.36f*spray(born)));
}
struct Paths{
    std::vector<Row> a;
    float tx=0,ty=0,bx=0,by=0,wr=0,wet=0;
    void trail(float x,float y,float u,float v,float r,float alpha){
        if(alpha<.012f)return;
        if(!wr){tx=u;ty=v;wr=r;wet=alpha;}
        bx=x;by=y;
    }
    void drop(Bead b,int path){
        if(b.r<.70f||b.strength<.007f)return;
        const float margin=3.f*b.r*b.stretch+10;
        if(b.x < -margin||b.x>W+margin||b.y< -margin||b.y>H+margin)return;
        Dice d(b.seed);
        // Same per-drop phases and contact-edge distortion as the previous
        // cover. Store geometry parameters, never image or lighting data.
        Row row{b.x,b.y,b.r,b.dx,b.dy,b.stretch,b.strength,float(path),
            6.2832f*d(),6.2832f*d(),6.2832f*d(),.05f+.11f*d(),.03f+.09f*d(),.05f*d(),.75f+.5f*d(),0};
        std::memcpy(&row[15],&b.seed,4);
        a.push_back(row);
    }
    void bead(Bead b){
        if(wr&&b.r>3.2f){
            const float len=std::hypot(tx-bx,ty-by);
            if(len>2.1f*b.r){
                const float ax=(tx-bx)/len,ay=(ty-by)/len;
                float length=len-1.18f*b.r;
                float radius=wr*.70f;
                drop(Bead{bx+ax*length*.5f,by+ay*length*.5f,radius,ax,ay,
                    .5f*length/radius,wet,mash(b.seed^527623u)},1);
            }
            wr=0;
        }
        drop(b,0);
    }
};
void sample(float tau,float shutter){
    Paths film;
""" +loop.replace('spray(born)','incoming(born)')+ r"""
    int count=int(film.a.size());
    std::cout.write(reinterpret_cast<char*>(&count),4);
    if(count)std::cout.write(reinterpret_cast<char*>(film.a.data()),count*sizeof(Row));
}
int main(){
    int count=0;std::cin.read(reinterpret_cast<char*>(&count),4);
    if(count!=439)return 1;
    flux.resize(count);
    std::cin.read(reinterpret_cast<char*>(flux.data()),count*16);
    std::array<double,2> in{};
    while(std::cin.read(reinterpret_cast<char*>(in.data()),16)){
        sample(float(in[0]-2.44),float(in[1]/8.));
    }
}
"""

def bake(h,driver,clock,shutter):
    with tempfile.TemporaryDirectory() as td:
        exe=Path(td)/'meniscus'
        code=solver(h.read_text())
        sp.run(['c++','-std=c++17','-O3','-include','cstring','-I',str(h.parent),'-x','c++','-','-o',str(exe)],input=code.encode(),check=True)
        times=np.column_stack([clock.ravel(),np.repeat(shutter,8)]).astype('<f8')
        packet=np.array([len(driver)],'<i4').tobytes()+driver.astype('<f8').tobytes()+times.tobytes()
        blob=sp.check_output([exe],input=packet)
        offset=0;counts=[];pieces=[]
        for i in range(len(times)):
            count=int(np.frombuffer(blob,'<i4',1,offset)[0]);offset+=4
            assert 0<count<3000
            k=np.frombuffer(blob,'<f4',16*count,offset).reshape(-1,16)
            assert np.isfinite(k[:,:15]).all()
            counts.append(count);pieces.append(k);offset+=count*64
            if not i:print('FIRST UNIT PASS',count,'camera cover paths',flush=True)
        assert offset==len(blob)
        return np.concatenate(pieces),np.r_[0,np.cumsum(counts)],hashlib.sha256(code.encode()).hexdigest()

if __name__=='__main__':
    job=Path(os.environ['BH_JOB']);jobs=job.parent;out=job/'return'
    src=jobs/read(job/'options.json')['probe'];base=jobs/'bhxbase21-ride'
    assert read(src/'result.json')['ok']
    flux=read(src/'return/lens.json')
    assert sha(src/'driver.npz')==flux['driver_sha256'] and sha(base/'camera.npz')==flux['camera_npz']
    with np.load(src/'driver.npz',allow_pickle=False) as f:
        driver=np.column_stack([f['time'],f['driver']])
    with np.load(base/'camera.npz',allow_pickle=False) as v:
        assert np.array_equal(driver[:,0],v['time'])
        clock=v['race'];tc=v['tc'];shutter=v['shutter']
    assert clock.shape==tc.shape==(439,8)
    h=Path('rain/cover.h')
    data,offset,recipe=bake(h,driver,clock,shutter)
    counts=np.diff(offset);assert len(counts)==3512 and counts.min()>0
    per=[]
    for i in range(439):
        b=data[offset[8*i+3]:offset[8*i+4]]
        per.append(dict(frame=i,source=i+1114,paths=len(b),trails=int((b[:,7]>0).sum()),
            large=int(((b[:,7]==0)&(b[:,2]>6.9)).sum()),pressure=float(driver[i,1]),
            t=float(clock[i].mean()),motion=hashlib.sha256(b.tobytes()).hexdigest()))
    assert len(set(f['motion'] for f in per))==439
    np.savez(job/'paths.npz',paths=data,offset=offset,race=clock,tc=tc)
    doc=dict(probe=src.name,probe_sha256=sha(src/'return/lens.json'),paths_sha256=sha(job/'paths.npz'),
        clock_sha256=flux['camera_npz'],header_sha256=sha(h),compiled_source=recipe,solver_sha256=sha(Path(__file__)),
        frames=439,substeps=len(counts),min_paths=int(counts.min()),max_paths=int(counts.max()),samples=per,
        description='Original seeded cover.h slot motion and contact-edge shapes. Incoming simulated spray controls replenishment; bead shape, clinging, trails and shedding are procedural, not measured impacts. Real, unretimed replay clock. No image inputs.')
    (out/'motion.json').write_text(json.dumps(doc,indent=1))
    print('VERIFIED native lens paths',len(counts),int(counts.min()),int(counts.max()),len(data),flush=True)
