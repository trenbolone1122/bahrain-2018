"""Closed, refractive droplets in the coordinate frame of the wet T-camera.

The original C++ sensor still resolves its own gate. This module knows no
pixels of the race image. The input is a collection of moving contact lines.
"""
import hashlib,json
from pathlib import Path
import numpy as np
from pxr import UsdGeom,UsdShade,Sdf,Vt

CAM='/World/Cars/W09_44/ReplayCam'
MESH=CAM+'/CoverWater'
def read(f):return json.loads(f.read_text())
def sha(f):
    with f.open('rb') as p:return hashlib.file_digest(p,'sha256').hexdigest()
def vec(a):return Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(a.reshape(-1,3),dtype='f4'))
def inds(a):return Vt.IntArray.FromNumpy(np.ascontiguousarray(a.ravel(),dtype='i4'))
def bind(a,v,t,initial):
    if initial:assert a.Set(v)
    assert a.Set(v,float(t))

def projector(x,y):
    # Exact inverse radial calibration used by the original 1920x1080 gate.
    x=(x-960.)/540.;y=(540.-y)/540.
    rd=np.maximum(np.hypot(x,y),1.e-8)
    k1=-.039182;k2=.000676
    # The calibrated inverse is single-valued over the whole image, but
    # a shed trail can have its centre far beyond the gate. Continue on
    # the tangent before the polynomial folds, never onto a reversed
    # branch. Even a corner plus the one-pixel Jacobian lies inside lim.
    end=3.25;u=end*end
    lim=end*(1.+u*(k1+u*k2))
    slope=1./(1.+u*(3*k1+u*5*k2))
    target=np.minimum(rd,lim);r=target.copy()
    for i in range(6):
        rr=r*r
        r=np.maximum(0.,r-(r*(1+rr*(k1+rr*k2))-target)/np.maximum(.05,1+rr*(3*k1+rr*5*k2)))
    r=np.where(rd>lim,end+(rd-lim)*slope,r)
    s=540*r/rd
    return x*s,y*s

def faces(m,n):
    # +screen y is -Y in the camera. Order the curved front towards the
    # scene, the base towards the eye, and share the perimeter vertices.
    ii=np.arange(n,dtype='i4');jj=(ii+1)%n
    tri=[np.stack((ii*0,ii+1,jj+1),axis=1)]
    for h in range(m-1):
        a=1+h*n+ii;b=1+h*n+jj
        tri.extend([np.stack((a,a+n,b+n),1),np.stack((a,b+n,b),1)])
    a=1+(m-1)*n
    tri.append(np.stack((ii*0+1+m*n,jj+a,ii+a),1))
    q=np.concatenate(tri)
    # A closed 2-manifold with balanced winding, including the contact line.
    ab=np.concatenate([q[:,[0,1]],q[:,[1,2]],q[:,[2,0]]])
    assert set(map(tuple,ab))==set(map(tuple,ab[:,::-1]))
    assert len(set(map(tuple,ab)))==len(ab) and len(ab)//2-len(q)==m*n
    return q

def material(stage,folder,settings):
    rough=float(settings['cover_blur'])
    assert .0001<rough<.35
    module=folder/'CoverWater.mdl'
    module.write_text('''mdl 1.7;
import ::df::*;
export material LensWater() = material(
    thin_walled: false,
    surface: material_surface(scattering: df::microfacet_ggx_smith_bsdf(
        roughness_u: '''+str(rough)+''', roughness_v: '''+str(rough)+''',
        tint: color(1.0), mode: df::scatter_reflect_transmit)),
    ior: color(1.333));
''')
    p='/World/Airborne/LensOptics'
    mat=UsdShade.Material.Define(stage,p);sh=UsdShade.Shader.Define(stage,p+'/Interface')
    assert sh.SetSourceAsset(Sdf.AssetPath('./'+module.name),'mdl')
    assert sh.SetSourceAssetSubIdentifier('LensWater','mdl')
    port=sh.CreateOutput('out',Sdf.ValueTypeNames.Token);port.SetRenderType('material')
    assert mat.CreateSurfaceOutput('mdl').ConnectToSource(port)
    return mat,sha(module)

class Cover:
    def __init__(self,stage,folder,jobs,settings,frames,optics):
        assert settings['base']=='bhxbase21-ride'
        motion=jobs/settings['cover']
        assert read(motion/'result.json')['ok']
        meta=read(motion/'return/motion.json')
        assert meta['header_sha256']==sha(Path('rain/cover.h'))
        assert meta['solver_sha256']==sha(Path('replay/r02/cover_motion.py'))
        assert meta['paths_sha256']==sha(motion/'paths.npz')
        assert meta['clock_sha256']==sha(jobs/settings['base']/'camera.npz')
        with np.load(motion/'paths.npz',allow_pickle=False) as d:
            assert np.array_equal(d['race'],optics['race']) and np.array_equal(d['tc'],optics['tc'])
            self.paths=d['paths'];self.offset=d['offset']
        self.pressure=[r['pressure'] for r in meta['samples']]
        self.N=int(np.diff(self.offset).reshape(-1,8)[frames].max())
        self.f=float(optics['views'][frames[0],0,4,0])
        self.scale=float(settings['cover_scale'])
        self.curve=float(settings['cover_curve'])
        self.distance=.185
        assert 1100.<self.f<1500. and .30<self.scale<4. and .05<self.curve<.85
        obj=UsdGeom.Mesh.Define(stage,MESH)
        obj.CreateDoubleSidedAttr(True);obj.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        obj.SetNormalsInterpolation(UsdGeom.Tokens.faceVarying)
        mat,mdl=material(stage,folder,settings)
        assert UsdShade.MaterialBindingAPI.Apply(obj.GetPrim()).Bind(mat)
        self.obj=obj
        self.param=dict(paths=meta['paths_sha256'],source=motion.name,clock=meta['clock_sha256'],
            script=sha(Path(__file__)),mdl=mdl,mesh=MESH,ior=1.333,distance_m=self.distance,
            model='Closed curved contact surfaces in the native camera space. Cover motion and arrival frequency are estimates driven by incoming simulated spray. No RGB layer.')
        self.n=28
        self.r=np.array([.205,.405,.595,.775,.916,1.],dtype='f4')[None,:,None]
        self.theta=(np.arange(self.n,dtype='f4')*np.float32(2*np.pi/self.n))[None,None,:]
        self.F=faces(self.r.size,self.n)
        self.V=self.r.size*self.n+2
        self.indices=self.F[None,:,:]+self.V*np.arange(self.N,dtype='i4')[:,None,None]
        obj.CreateFaceVertexCountsAttr(inds(np.full(self.indices.shape[:2],3,dtype='i4')))
        obj.CreateFaceVertexIndicesAttr(inds(self.indices))
        print('STAGE LENS geometry',self.param,self.N,flush=True)

    def write(self,n,k,t,initial):
        i=n*8+k;active=self.paths[self.offset[i]:self.offset[i+1]]
        # The index buffer is immutable over an entire packet. Extra slots
        # are placed outside the overscan, without degenerate triangles.
        a=np.empty((self.N,16),'f4');a[:len(active)]=active
        a[len(active):]=[940,530,1.,1.,0.,1.,.85,0.,0.,0.,0.,0.,0.,0.,1.,0.]
        x,y,r,ax,ay,stretch,wet,path,p2,p3,p5,a2,a3,a5,bend=a[:,:15].T[:,:,None,None]
        power=np.sqrt(np.clip(wet/.84,0.,1.))
        radius=r*self.scale*power*(1.-.25*path)
        theta=self.theta;q=self.r
        edge=1.+(.86-.56*path)*(a2*np.cos(2*theta+p2)+a3*np.cos(3*theta+p3)+a5*np.cos(5*theta+p5))
        along=np.cos(theta);side=np.sin(theta)
        w=q*radius*edge
        u=w*along*stretch*(1.-path*.22)
        v=w*side*(1.+(.08+.36*path)*along)
        # Calibrate the contact centre and local angular scale; the cover
        # is physically flat, unlike a composited image-space distortion.
        X,Y=projector(x,y)
        mx,my=projector(x+1,y);nx,ny=projector(x,y+1)
        dx=ax*u-ay*v;dy=ay*u+ax*v
        gx=X+dx*(mx-X)+dy*(nx-X);gy=Y+dx*(my-Y)+dy*(ny-Y)
        # The outer meniscus becomes thinner on a trail and as the bead sheds.
        H=self.curve*radius*bend*power*(1.-.59*path)
        height=H*(1.-q*q)*(1.+.15*q*q)*np.ones_like(gx)
        rings=np.stack((gx,gy,-height),axis=-1)
        centre=np.concatenate([X,Y,-H],axis=2)
        back=centre.copy();back[:,:,2]=0.
        pts=np.concatenate((centre,rings.reshape(self.N,-1,3),back),axis=1)
        # The back contact plane normal is +Z. Different normals meet on the
        # same vertex ring so a ray sees a closed interface, never a gap.
        along_r=rings-np.concatenate((centre[:,:,None,:].repeat(self.n,axis=2),rings[:,:-1]),axis=1)
        along_r[:,:-1]+=along_r[:,1:]
        tangent=np.roll(rings,-1,axis=2)-np.roll(rings,1,axis=2)
        normal=np.cross(along_r,tangent)
        normal/=np.maximum(np.linalg.norm(normal,axis=3,keepdims=True),1.e-13)
        ns=np.zeros_like(pts);ns[:,0,2]=-1.;ns[:,1:-1]=normal.reshape(self.N,-1,3)
        ns=ns[:,self.F,:];ns[:,-self.n:]=[0.,0.,1.]
        pts*=self.distance/self.f;pts[:,:,2]-=self.distance
        if len(active)<self.N:
            pts[len(active):,:,0]+=self.distance*1.65+np.arange(self.N-len(active))[:,None]*.00074
        assert np.isfinite(pts).all() and np.isfinite(ns).all() and np.all(pts[:,:,2]<-.018)
        assert np.max(normal[:,:,:,2])<0.
        bind(self.obj.GetPointsAttr(),vec(pts),t,initial)
        bind(self.obj.GetNormalsAttr(),vec(ns),t,initial)
        bind(self.obj.GetExtentAttr(),vec(np.stack((pts.min((0,1)),pts.max((0,1))))),t,initial)
        r=radius[:len(active),0,0];a=active
        estimate=float(np.pi*np.sum(r*r*a[:,5])/(1920*1080))
        # Keep a few true contact positions for the native first-hit audit.
        order=np.argsort(-r)
        shots=[[float(j) for j in a[ix,:3]] for ix in order[:14] if a[ix,7]==0.]
        return dict(beads=len(a)-int(a[:,7].sum()),tracks=int(a[:,7].sum()),landing_pressure=self.pressure[n],
            max_radius_px=float(r.max()),nominal_covered=estimate,largest=shots,
            input_sha256=hashlib.sha256(a.tobytes()).hexdigest())
