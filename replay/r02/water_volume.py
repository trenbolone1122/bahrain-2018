"""Resolve a fraction of the optical support of cached Warp packets as narrow,
motion-integrated, non-emitting scattering ellipsoids. No lamp-facing geometry.
These are statistical water ensembles, not resolved microscopic interfaces.
"""
from pathlib import Path
import numpy as np
from pxr import UsdShade,Vt,Gf,Sdf

def norm(a):return np.linalg.norm(a,axis=-1)
def unit(a):return a/np.maximum(1.e-9,norm(a)[:,None])
def hash01(seed):
    s=seed.astype('u8')&0xffffffff
    s=(s^(s>>16))*2246822519&0xffffffff
    s=(s^(s>>13))*3266489917&0xffffffff
    return ((s^(s>>16))&0xffffff).astype('f4')/16777216.
def vec(a):return Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(a,dtype='f4'))
def floats(a):return Vt.FloatArray.FromNumpy(np.ascontiguousarray(a,dtype='f4'))
def quat(q):
    w=q[:,-1];x=q[:,:3]
    trial=Vt.QuatfArray.FromNumpy(np.ascontiguousarray(q,dtype='f4'))
    if abs(float(trial[0].GetReal())-w[0])>.0001 or norm(np.asarray(trial[0].GetImaginary())-x[0])>.0001:
        trial=Vt.QuatfArray.FromNumpy(np.ascontiguousarray(q[:,[3,0,1,2]],dtype='f4'))
    assert abs(float(trial[0].GetReal())-w[0])<.0001 and norm(np.asarray(trial[0].GetImaginary())-x[0])<.0001
    return trial
def setv(a,v,t,initial):
    if initial:assert a.Set(v)
    assert a.Set(v,t)
class Scatter:
    def __init__(self,stage,root,mat,cfg):
        self.cfg=cfg;T=Sdf.ValueTypeNames
        obj=stage.DefinePrim(root+'/LiquidDetail','ParticleField3DGaussianSplat')
        self.pos=obj.CreateAttribute('positions',T.Point3fArray,custom=False)
        self.size=obj.CreateAttribute('scales',T.Float3Array,custom=False)
        self.rotation=obj.CreateAttribute('orientations',T.QuatfArray,custom=False)
        self.opacity=obj.CreateAttribute('opacities',T.FloatArray,custom=False)
        self.color=obj.CreateAttribute('radiance:sphericalHarmonicsCoefficients',T.Float3Array,custom=False)
        obj.CreateAttribute('radiance:sphericalHarmonicsDegree',T.Int,custom=False,variability=Sdf.VariabilityUniform).Set(0)
        UsdShade.MaterialBindingAPI.Apply(obj).Bind(mat)
    def begin(self,q,views,size,rt):
        cfg=self.cfg
        cam=views[3];self.views=views;self.rt=rt
        self.width=float(cfg['spread']);fraction=cfg['droplet_fraction']
        ids=[];pp=[];vv=[];dd=[];self.parts=[]
        for kind,rate in enumerate((.91,.36,.66)):
            if kind==2:
                p=q['rain_p'];v=q['rain_v'];d=q['rain_d'];ident=q['rain_id']
                active=(hash01(ident+99002)<rate*fraction)&(d>.0009)
            else:
                p=q['p'];v=q['v'];d=q['diameter'];ident=q['id']
                active=(q['kind']==kind)&(hash01(ident+99002)<rate*fraction)
            ii=np.flatnonzero(active);r=p[ii]-cam[0];z=r@cam[3]
            keep=(z>1.)&(np.abs(r@cam[1])*cam[4,0]<(size[0]*.5+128.)*z+cam[4,0]*.48)&(np.abs(r@cam[2])*cam[4,0]<(size[1]*.5+128.)*z+cam[4,0]*.48)
            ix=ii[keep]
            self.parts.append(ix);pp.append(p[ix]);vv.append(v[ix]);dd.append(d[ix]);ids.append(ident[ix])
        self.p=np.concatenate(pp);self.v=np.concatenate(vv)
        self.d=np.concatenate(dd);self.ids=np.concatenate(ids)
        self.kind=np.repeat(np.arange(3),list(map(len,ids)))
        assert len(self.p)>0
        # Fixed per-packet support and dispersion. No per-frame random light.
        # Sampling moves with its packet rather than being attached to the film.
        u=hash01(self.ids+41993);b=hash01(self.ids+931);r=hash01(self.ids+17381)
        self.rnd=u
        jitter=np.column_stack([hash01(self.ids+offset)-.5 for offset in (8121,701,361)])
        self.offset=jitter*np.choose(self.kind,[.027,.085,0.]).astype('f4')[:,None]
        self.base=self.width*(.68+.60*b)*np.choose(self.kind,[.0065,.0054,.0047]).astype('f4')
        # Small diffuse kernels represent the scattered return and the
        # intervening gaps in the finer spray. Albedo stays between 0 and 1.
        c=float(cfg['contrast'])
        albedo=cfg['albedo']+(np.where(r<.22,-.27-.090*u,.17+.31*u**1.4))*c
        albedo=np.clip(albedo,.085,.94).astype('f4')
        rgb=albedo[:,None]*np.array([.95,.982,1.0],'f4')
        self.coeff=vec((rgb-.5)/.2820947918)
        return list(map(len,self.parts))
    def write(self,q,ext,k,t,dt,initial):
        cam=self.views[k];p=self.p+self.v*np.float32(dt)+self.offset
        dep=np.maximum(.1,(p-cam[0])@cam[3]);f=cam[4,0]
        lo=max(0,k-1);hi=min(7,k+1)
        # Covariance of the sub-exposure sweep in metres. Use the observer's
        # relative translation and angular velocity, including the onboard pan.
        def ray(i):
            m=self.views[i];q0=p+self.v*(np.float32(self.rt[i]-self.rt[k]))-m[0]
            return q0@m[1:4].T
        move=((ray(hi)-ray(lo))/(hi-lo))@cam[1:4]
        axis=unit(move);speed=norm(move)
        axis[speed<1.e-8]=[0,0,1]
        # Rotate the local positive Z major axis onto the trajectory tangent.
        axis[axis[:,2]<0]*=-1.
        rot=unit(np.column_stack([-axis[:,1],axis[:,0],np.zeros_like(speed),1.+axis[:,2]]))
        radius=self.base
        # The lens footprint is bounded by the local circle of confusion.
        ratio=np.minimum(1.,np.maximum(0.,(.012*dep/f)/radius))
        minor=np.sqrt(radius*radius+(.0013*ratio)**2)
        major=np.sqrt(minor*minor+speed*speed/12.).clip(0.,.090)
        scale=np.column_stack((minor,minor,major))
        fidx,midx,ridx=self.parts
        # Integral of the three-dimensional scattering kernel in the local
        # transverse plane. Take its support from, never add it to, the mother.
        area0=2.*np.pi*minor*major
        target=np.choose(self.kind,[.76,.55,.22]).astype('f4')*(.42+.58*self.rnd)
        target*=float(self.cfg['optical'])
        ext_f=.29*ext[fidx];ext_m=ext[midx]*self.cfg['extinction']
        rain_area=np.pi*.25*q['rain_d']**2
        budget=np.concatenate((.82*ext_f,.55*ext_m,5.0*rain_area[ridx]))
        area=np.minimum(budget,target*area0)
        fan,mist,rain=np.split(area,np.cumsum([len(fidx),len(midx)]))
        ext[fidx]-=fan/.29;ext[midx]-=mist/self.cfg['extinction']
        # Pool only the atmospheric optical support, as the original rain
        # population is one Monte Carlo sample per unresolved group.
        available=float(rain_area.sum(dtype='f8'))
        ratio=float(rain.sum(dtype='f8'))/available
        if ratio>.78:
            rain*=.78/ratio
            ratio=.78
        assert ext.min()>=-1.e-8
        wid=q['rain_d']*np.sqrt(1.-ratio)
        a=-np.expm1(-area/np.maximum(1.e-10,area0))
        assert (a>=0.).all() and (a<1.).all() and np.isfinite(rot).all() and np.isfinite(scale).all()
        setv(self.pos,vec(p),t,initial);setv(self.size,vec(scale),t,initial)
        setv(self.opacity,floats(a),t,initial);setv(self.rotation,quat(rot),t,initial)
        if k in (0,7):setv(self.color,self.coeff,t,initial)
        return wid,dict(droplet_samples=len(a),live_droplets=int((a>0).sum()),droplet_opacity_peak=float(a.max()),
           support_area_m2=float(area.sum(dtype='f8')),rain_area_fraction=ratio,mean_width_m=float(minor.mean()),
           sweep_length_m=float(major.mean()),maximum_sweep_m=float(major.max()))
