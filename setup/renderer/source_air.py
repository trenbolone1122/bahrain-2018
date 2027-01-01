"""Atmosphere only. OVRTX supplies the path-traced image and metric depth."""
import ctypes as ct, csv, hashlib, subprocess as sp, tempfile, os
from pathlib import Path
import numpy as np

class Medium:
    def __init__(self,path,journal,transmission_only=False):
        with open(path) as stream:self.rows=list(csv.DictReader(stream))
        src=Path(__file__).resolve().parents[2]/'apex'
        original=(src/'shading.cuh').read_bytes()
        assert hashlib.sha256(original).hexdigest()=='5ce5b272f80789099848ae63727f0604e5cc56dbacebd9725d5715e430aa7b69'
        block=original.decode().split('if (camera) {')[-1].split('\n        }\n        if (!hit)')[0]
        assert 'float reach=' in block and 'out.L=out.L+' in block and 'tr.closest' not in block
        impl='''#include "shading.cuh"
using namespace sh;
extern "C" void air(F3 *image,const float *z,const float* v) {
    F3 o(v[0],v[1],v[2]),target(v[3],v[4],v[5]),up(v[6],v[7],v[8]);
    F3 F=unit(target-o),R=unit(cross(F,up)),U=cross(R,F);
    #pragma omp parallel for
    for(int y=0;y<1080;y++) for(int x=0;x<1920;x++){
        int i=y*1920+x;
        const F3 d=unit(F*v[9]+R*(x+.5f-960.f)+U*(540.f-y-.5f));
        const bool hit=finite1(z[i])&&z[i]>0.f;
        struct {float t;} h{z[i]};
        float travelled=0; F3 beta=f3(1.f);
        struct {F3 L;} out{f3(0.f)};
        '''+block+'''
        image[i]=out.L+image[i]*beta;
    }
}'''
        if transmission_only:
            # Scattered air is already in the full scene. Cross the same
            # medium for the lamps, but count its in-scattering only once.
            impl=impl.replace('image[i]=out.L+image[i]*beta;', 'image[i]=image[i]*beta;')
            journal('transmission_only', in_scattering=False)
        with tempfile.TemporaryDirectory() as td:
            lib=Path(td)/'air.so'
            sp.run(['g++','-pipe','-std=c++17','-fopenmp','-O3','-ffp-contract=off','-fPIC','-shared','-I'+str(src),'-x','c++','-','-o',lib],input=impl.encode(),check=True)
            self.lib=ct.CDLL(str(lib))
        self.lib.air.argtypes=[ct.c_void_p]*3;self.lib.air.restype=None
        self.journal=journal
        self.seen=False
        journal('medium',block=hashlib.sha256(block.encode()).hexdigest(),aov='PtWorldPos,PtZDepth',units='m')
    def apply(self,rgb,aux,time):
        n=round(time*50);r=self.rows[n]
        assert rgb.shape==(1080,1920,3) and rgb.flags.c_contiguous
        def vec(p):return np.array([float(r[p+'_'+k]) for k in 'xyz'])
        u=.5+(time-n/50)/float(r['shutter'])
        def pos(key):return vec('open_'+key)*(1-u)+vec('close_'+key)*u
        a=np.array([*pos('eye'),*pos('target'),*vec('up'),float(r['focal_px'])],'f4')
        world,norm=aux
        assert world.shape==norm.shape==(1080,1920,4)
        eye=a[:3]
        if not self.seen:
            self.journal('aov_probe',xyz=str(world[540,960,:3]),depth=str(norm[540,960,0]),
                         signal=float(rgb[::8,::8].std()))
        xyz=world[:,:,:3]
        good=(np.isfinite(xyz).all(axis=2)&(np.abs(xyz[:,:,0])>1.e-4))
        z=np.full((1080,1920),np.inf,'f4')
        with np.errstate(over='ignore',invalid='ignore'):
            for_world=np.sqrt(((xyz[:,:,0]-eye[0])**2+(xyz[:,:,1]-eye[1])**2+(xyz[:,:,2]-eye[2])**2))
        good&=(for_world>1)&(for_world<3000)
        z[good]=for_world[good]
        dz=norm[:,:,0].astype('f4')*(10000.-.1)+.1
        need=(~good)&(dz>1)&(dz<3000)
        z[need]=dz[need]
        if not self.seen:
            med=float(np.median(z[::8,::8]))
            focus=float(r['focus'])
            if os.environ.get('BH_WET_CUE')=='1' and r['shot']=='S1' and focus<45:
                # The close pass has a 19 m focus pull. Check the centre ray and
                # the actual camera/target separation instead of the long-shot floor.
                target_distance=float(np.linalg.norm(a[3:6]-eye))
                centre=float(np.median(z[520:560:2,940:980:2]))
                assert 15<=focus<45 and .68*focus<target_distance<1.35*focus,(n,focus,target_distance)
                assert .42*focus<centre<2.1*focus and .45*focus<med<1.65*focus,(n,focus,centre,med)
                self.journal('near_pass_probe',frame=n,focus_m=focus,target_m=target_distance,central_m=centre)
            else:
                assert 30<med<1100 and abs(med-focus)<.65*focus,med
            self.journal('medium_depth',frame=n,median_m=med,world_fraction=float(good.mean()),
                         z_fraction=float(need.mean()))
            self.seen=True
        self.lib.air(rgb.ctypes.data,z.ctypes.data,a.ctypes.data)
