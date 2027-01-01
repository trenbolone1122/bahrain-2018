"""Quadrature of unresolved reflections as non-emissive 3D water caps.

Each trajectory represents a packet. Assign a small part of the packet's area to
a specular surface. Its sun-glint half-vector is picked from the actual fixture
survey. The OVRTX BSDF and scene determine the radiance, occlusion and reflection.
This is a statistical sub-pixel optical model, not a resolved spherical-drop CFD mesh.
"""
import numpy as np
from scipy.spatial import cKDTree
from pxr import UsdShade,UsdGeom,Sdf,Gf,Vt
def unit(a):return a/np.maximum(np.linalg.norm(a,axis=-1,keepdims=True),1.e-10)
def dot(a,b):return np.sum(a*b,axis=-1)
def hash01(seed):
    v=seed.astype('u8')&0xffffffff
    v=(v^(v>>16))*2246822519&0xffffffff
    v=(v^(v>>13))*3266489917&0xffffffff
    return ((v^(v>>16))&0xffffff).astype('f4')/16777216.
def vec(a):return Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(a.reshape(-1,3),dtype='f4'))
def ints(a):return Vt.IntArray.FromNumpy(np.ascontiguousarray(a.ravel(),dtype='i4'))
def setv(a,v,t,initial):
    if initial:a.Set(v)
    assert a.Set(v,float(t))
class Surface:
    def __init__(self,stage,root,lamps,cfg):
        self.cfg=cfg
        self.lamp=np.load(lamps,allow_pickle=False).astype('f4')
        assert self.lamp.shape==(1819,10)
        self.tree=cKDTree(self.lamp[:,:3])
        path=root+'/SpecularWater';T=Sdf.ValueTypeNames
        mat=UsdShade.Material.Define(stage,path);sh=UsdShade.Shader.Define(stage,path+'/Surface')
        sh.CreateIdAttr('UsdPreviewSurface')
        sh.CreateInput('diffuseColor',T.Color3f).Set(Gf.Vec3f(.019,.023,.027))
        sh.CreateInput('ior',T.Float).Set(1.333)
        # Water at normal incidence, not a near-perfect reflector. Curved
        # microfacets and the renderer handle the angular Fresnel term.
        f0=((1.333-1.)/(1.333+1.))**2
        sh.CreateInput('useSpecularWorkflow',T.Int).Set(1)
        sh.CreateInput('specularColor',T.Color3f).Set(Gf.Vec3f(f0,f0,f0))
        sh.CreateInput('roughness',T.Float).Set(cfg.get('roughness',.025))
        sh.CreateInput('emissiveColor',T.Color3f).Set(Gf.Vec3f(0.))
        mat.CreateSurfaceOutput().ConnectToSource(sh.CreateOutput('surface',T.Token))
        self.mesh=UsdGeom.Mesh.Define(stage,root+'/Reflections')
        self.mesh.CreateDoubleSidedAttr(True)
        self.mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        self.mesh.SetNormalsInterpolation('vertex')
        UsdShade.MaterialBindingAPI.Apply(self.mesh.GetPrim()).Bind(mat)
        self.sides=16
        phase=np.arange(self.sides,dtype='f4')*(2.*np.pi/self.sides)
        self.sin=np.sin(phase)[None,:,None];self.cos=np.cos(phase)[None,:,None]
    def begin(self,q,views,size,rt,width):
        self.views=views;self.rt=rt
        cam=views[3];eye=cam[0];f=cam[4,0]
        flags=[];xyz=[];vel=[];serial=[]
        factor=self.cfg.get('frequency',1.)
        for k in (0,1,2):
            if k==2:
                p=q['rain_p'];ids=q['rain_id'];v=q['rain_v']
                active=(q['rain_d']>.00145)&(hash01(ids+1921)<.105*factor)
            else:
                p=q['p'];ids=q['id'];v=q['v']
                active=(q['kind']==k)&(hash01(ids+1921)<(.24 if k==0 else .024)*factor)
            ix=np.flatnonzero(active);r=p[ix]-eye;d=r@cam[3]
            keep=(d>1.)&(np.abs(r@cam[1])*f<(size[0]*.5+125.)*d+f*.4)&(np.abs(r@cam[2])*f<(size[1]*.5+125.)*d+f*.4)
            ix=ix[keep]
            flags.append(ix);xyz.append(p[ix]);vel.append(v[ix]);serial.append(ids[ix])
        self.flags=flags;self.p=np.concatenate(xyz);self.v=np.concatenate(vel);self.ids=np.concatenate(serial)
        self.kind=np.repeat(np.array([0,1,2]),list(map(len,flags)))
        assert len(self.p)>0
        self.seed=hash01(self.ids+533)
        self.phase=hash01(self.ids+78233)*np.float32(2*np.pi)
        self.rate=265.+440.*hash01(self.ids+6437)
        # Choose one contributing physical source per cap, not a camera-facing light.
        _,near=self.tree.query(self.p,k=24,workers=4)
        lamps=self.lamp[near];r=lamps[:,:,:3]-self.p[:,None,:]
        inv=1./np.maximum(dot(r,r),.25)
        cosine=np.maximum(0.,-dot(r,lamps[:,:,3:6])*np.sqrt(inv))
        score=lamps[:,:,8]*lamps[:,:,6]*inv*cosine*(.065+1.4*cosine**8)
        peak=score.max(1)
        self.source=lamps[np.arange(len(self.p)),score.argmax(1),:3]
        self.enabled=(peak>1.e-5)
        self.strength=self.cfg.get('facets',1.)
        self.timewidth=width
        return [len(ix) for ix in flags]
    def write(self,q,ext,k,t,dt,initial):
        p=self.p+self.v*dt
        cam=self.views[k]
        outgoing=unit(cam[0]-p);incident=unit(self.source-p)
        n=unit(incident+outgoing);mu=dot(outgoing,n).clip(.12,1.)
        phase=.5+.5*np.cos(self.phase+self.rate*np.float32(self.rt[k]))
        weight=(.002+.998*phase**7)*(.27+.73*self.seed)*self.enabled
        # Keep the represented optical cross-section fixed. For the air column,
        # sample glints over groups of drops rather than enlarging every drop.
        fan,mist,rain=self.flags
        rainArea=np.pi*.25*q['rain_d']**2
        aperture=np.concatenate([.29*ext[fan]*.66,ext[mist]*.095,rainArea[rain]*2.15])
        a=aperture*weight*self.strength
        lim=np.concatenate([.29*ext[fan]*.86,ext[mist]*.25,rainArea[rain]*10.])
        a=np.minimum(a,lim)
        a=np.minimum(a,np.float32(.00082))
        # The finite support is capped before allocating it to the specular
        # lobe, so area not used by these facets stays in the diffuse return.
        depth=dot(p-cam[0],cam[3])
        limit=.67*np.maximum(.1,depth)/cam[4,0]
        a=np.minimum(a,np.pi*mu*limit**2)
        f,m,r=np.split(a,np.cumsum([len(fan),len(mist)]))
        ext[fan]-=f/.29;ext[mist]-=m
        ratio=float(r.sum(dtype='f8')/rainArea.sum(dtype='f8'))
        assert ratio<1. and ext.min()>-1.e-7
        width=q['rain_d']*np.sqrt(1.-ratio)
        radius=np.sqrt(np.maximum(0.,a)/(np.pi*mu))
        # Integrate the motion over the current shutter bin by stretching the
        # curved footprint along its apparent velocity at constant projected area.
        lo=max(k-1,0);hi=min(k+1,7)
        def project(i):
            c=self.views[i];q0=self.p+self.v*np.float32(dt+self.rt[i]-self.rt[k])-c[0]
            s=c[4,0]/np.maximum(.1,dot(q0,c[3]))
            return np.stack([s*dot(q0,c[1]),s*dot(q0,c[2])],axis=1)
        screen=(project(hi)-project(lo))/(hi-lo)
        along=screen[:,0:1]*cam[1]+screen[:,1:2]*cam[2]
        along-=outgoing*(((along*n).sum(1)/mu)[:,None])
        along=unit(along)
        across=unit(np.cross(n,along))
        speed=np.linalg.norm(screen,axis=1)*np.maximum(.1,depth)/cam[4,0]
        # Sweep the footprint over its actual one-eighth shutter interval.
        # Include foreshortening to avoid chains of eight separated dots.
        apparent=np.sqrt(np.maximum(.04,1.-dot(along,outgoing)**2))
        major=np.minimum(.10,np.sqrt(radius**2+(.60*speed/apparent)**2))
        major=np.where(radius>1.e-8,major,0.)
        minor=(radius*radius)/np.maximum(1.e-10,major)
        delta=self.cos*along[:,None,:]*major[:,None,None]+self.sin*across[:,None,:]*minor[:,None,None]
        edge=p[:,None,:]+delta-n[:,None,:]*radius[:,None,None]*.00085
        normal=unit(n[:,None,:]+unit(delta)*.0017)
        pts=np.concatenate([p[:,None,:],edge],axis=1)
        ns=np.concatenate([n[:,None,:],normal],axis=1)
        assert np.isfinite(pts).all() and np.isfinite(ns).all()
        if k in (0,7):
            i=np.arange(self.sides,dtype='i4')
            faces=np.stack([i*0,i+1,1+(i+1)%self.sides],axis=1)
            ids=faces[None,:,:]+np.arange(len(p),dtype='i4')[:,None,None]*(self.sides+1)
            setv(self.mesh.GetFaceVertexCountsAttr(),ints(np.full(len(p)*self.sides,3,'i4')),t,initial)
            setv(self.mesh.GetFaceVertexIndicesAttr(),ints(ids),t,initial)
        setv(self.mesh.GetPointsAttr(),vec(pts),t,initial);setv(self.mesh.GetNormalsAttr(),vec(ns),t,initial)
        setv(self.mesh.GetExtentAttr(),vec(np.stack([p.min(0)-.15,p.max(0)+.15])),t,initial)
        return width,dict(facets=len(p),lit_candidates=int((a>0).sum()),rain_area_fraction=ratio,
           represented_glint_area_m2=float(a.sum(dtype='f8')),peak_radius_m=float(radius.max()))
