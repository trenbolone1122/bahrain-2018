"""Resolve part of a moving mist/fan ensemble as small, closed water surfaces.

These are representative packets, not one-to-one millimetre-scale droplets.
The only preferred direction is their velocity relative to the shutter.
Nothing in this module reads the lights, the race image or a reflection map.
"""
from pathlib import Path
import hashlib,runpy,json
import numpy as np
from pxr import UsdGeom,UsdShade,Sdf,Vt,Usd
from water_volume import hash01,unit,norm,vec,floats

def put(a,v,t,first):
    if first:assert a.Set(v)
    assert a.Set(v,float(t))
def vi(a):return Vt.IntArray.FromNumpy(np.ascontiguousarray(a.reshape(-1),dtype='i4'))
def xyz(a):return vec(a.reshape(-1,3))

def hull(steps=14,rows=5):
    # Smooth normals on a complete manifold; both ends are closed.
    phi=np.arange(steps)*(2*np.pi/steps);lat=np.arange(1,rows+1)*np.pi/(rows+1)
    r=np.sin(lat)[:,None];u,v=r*np.cos(phi),r*np.sin(phi)
    z=np.cos(lat)[:,None]*np.ones_like(u)
    pts=np.concatenate(([[0,0,1]],np.stack([u,v,z],axis=2).reshape(-1,3),[[0,0,-1]])).astype('f4')
    i=np.arange(steps,dtype='i4');j=(i+1)%steps
    trip=[np.stack((0*i,i+1,j+1),axis=1)]
    for k in range(rows-1):
        a=1+k*steps+i;b=1+k*steps+j
        trip.extend([np.stack((a,a+steps,b+steps),1),np.stack((a,b+steps,b),1)])
    a=1+(rows-1)*steps
    trip.append(np.stack((0*i+len(pts)-1,j+a,i+a),axis=1))
    f=np.concatenate(trip)
    g=pts[f];normal=np.cross(g[:,1]-g[:,0],g[:,2]-g[:,0])
    assert np.all((normal*g[:,0]).sum(1)>0)
    edges=np.concatenate((f[:,[0,1]],f[:,[1,2]],f[:,[2,0]]))
    assert len(set(map(tuple,edges)))==len(edges)
    assert set(map(tuple,edges))==set(map(tuple,edges[:,::-1]))
    return pts,f

def compute(ctx):
    job=ctx['job'];folder=ctx['folder'];out=ctx['out'];sha=ctx['sha']
    cfg=ctx['cfg'];cam=ctx['optics'];cont=ctx['facets']
    assert cfg['full'] and cfg['base']=='bhxbase21-live' and ctx['liquid'] and ctx['cover'] is None
    settings=cfg['skins']
    weight=float(settings['diffuse']);rough=float(settings['roughness'])
    group=float(settings['density']);ratio=float(settings['fraction']);limit=float(settings['max_radius'])
    assert .0<=weight<=.8 and .001<rough<.6 and 0.<group<=4. and 0.<ratio<.91 and .25<limit<=4.
    mdl=folder/'WaterParcel.mdl'
    mdl.write_text('''mdl 1.7;
import ::df::*;
export material LiquidParcel() =
let {
    bsdf clear=df::microfacet_ggx_smith_bsdf(
        roughness_u: '''+str(rough)+''',roughness_v: '''+str(rough)+''',
        tint: color(1.0),mode: df::scatter_reflect_transmit);
    bsdf entrained=df::diffuse_reflection_bsdf(tint: color(0.90,0.955,0.985),roughness: 0.28);
} in material(thin_walled: false,ior: color(1.333),
    surface: material_surface(scattering: df::weighted_layer(
        weight: '''+str(weight)+''',layer: entrained,base: clear)));
''')
    # Use the same binary layer so the existing OVRTX file hash covers the
    # additional mesh and the exact re-apportionment of the cloud below.
    layer=ctx['layer'];st=ctx['st'];root=ctx['root'];T=Sdf.ValueTypeNames
    material_path=root+'/Refraction';mat=UsdShade.Material.Define(st,material_path)
    sh=UsdShade.Shader.Define(st,material_path+'/Water')
    assert sh.SetSourceAsset(Sdf.AssetPath('./WaterParcel.mdl'),'mdl')
    assert sh.SetSourceAssetSubIdentifier('LiquidParcel','mdl')
    port=sh.CreateOutput('out',T.Token);port.SetRenderType('material')
    assert mat.CreateSurfaceOutput('mdl').ConnectToSource(port)
    mesh=UsdGeom.Mesh.Define(st,root+'/DropletBodies')
    mesh.CreateDoubleSidedAttr(True);mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    assert UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
    original=st.GetPrimAtPath(root+'/LiquidDetail')
    opacity=original.GetAttribute('opacities');scales=original.GetAttribute('scales')
    pos=original.GetAttribute('positions')
    template,faces=hull()
    report=(out if folder==job else folder)/'stage.json'
    doc=json.loads(report.read_text());first=True
    for row in doc['frames']:
        n=row['frame'];views=cam['views'][n];rt=cam['race'][n]
        path=ctx['cache']/'samples'/f'{n:04d}.npz'
        assert sha(path)==row['source']['sha256']
        with np.load(path,allow_pickle=False) as z:
            water={k:z[k] for k in z.files}
        cont.begin(water,views,[int(cam['width']),int(cam['height'])],rt)
        ids=cont.ids;kind=cont.kind
        # Stable trajectory choice, not random points regenerated per frame.
        selector=hash01(ids+9719)
        use=np.flatnonzero(selector<np.choose(kind,[.24,.091,.034])*group)
        assert len(use)>0
        serial=ids[use];types=kind[use];var=hash01(serial+77313)
        # A range of bundle sizes. The optically thick core only consumes
        # support from its own family, with any remainder left in the mist.
        breadth=.60+.9*hash01(serial+20553)
        phase=hash01(serial+50839)*np.float32(np.pi*2)
        rate=8.+30.*hash01(serial+8837)
        for k,s in enumerate(row['shutter']):
            t=s['t'];view=views[k]
            if k==0 or k==7:
                ix=faces[None,:,:]+np.arange(len(use),dtype='i4')[:,None,None]*len(template)
                put(mesh.GetFaceVertexCountsAttr(),vi(np.full(ix.shape[:2],3,'i4')),t,first)
                put(mesh.GetFaceVertexIndicesAttr(),vi(ix),t,first)
            pp=np.asarray(pos.Get(t));g=np.asarray(opacity.Get(t)).copy();sigma=np.asarray(scales.Get(t))
            assert len(pp)==len(ids)==len(g)==s['droplet_samples']
            p=pp[use];v=cont.v[use]
            distance=np.maximum(.01,(p-view[0])@view[3])
            # One ellipsoidal quadrature cell per visible moving core. Compute
            # the chord length with the actual camera pan and shutter timing.
            lo=max(k-1,0);hi=min(k+1,7)
            def motion(l):
                r=views[l];x=p+v*np.float32(rt[l]-rt[k])-r[0]
                return ((x@r[1:3].T)/np.maximum(.1,x@r[3])[:,None])*r[4,0]
            shift=(motion(hi)-motion(lo))/(hi-lo)
            velocity=shift@view[1:3]
            axis=unit(velocity);d=norm(velocity)
            axis[d<1.e-5]=view[1]
            gaze=unit(p-view[0]);side=unit(np.cross(gaze,axis))
            across=unit(np.cross(axis,side))
            # Equal-area dilation over a single sub-interval. No artificially
            # short glint and no look-up of the positions of the floodlights.
            width=distance/view[4,0];span=d*width
            native=2.*np.pi*sigma[:,0]*sigma[:,2]
            area=-np.log1p(-g)*native
            wave=.5+.5*np.cos(phase+np.float32(rt[k])*rate)
            desired=(.28+.72*var)*(.61+.39*wave)*np.choose(types,[.0019,.00145,.00024])
            desired=np.minimum(desired,np.pi*(width*limit*breadth)**2)
            desired[g[use]<=.0]=0.
            chosen=np.zeros(len(use),'f4');burn=[]
            for j in range(3):
                members=kind==j;dst=types==j
                before=float(area[members].sum(dtype='f8'))
                allow=before*ratio;need=float(desired[dst].sum())
                part=min(1.,allow/max(1.e-15,need))
                chosen[dst]=desired[dst]*part
                actual=float(chosen[dst].sum(dtype='f8'))
                scale=1.-actual/max(1.e-15,before);assert .08<scale<=1.
                after=-np.expm1(-area[members]*scale/native[members]);g[members]=after
                burn.append(actual)
            orig_total=float(area.sum(dtype='f8'))
            post=float((-np.log1p(-g)*native).sum(dtype='f8'))+sum(burn)
            assert abs(orig_total-post)<max(.00001,.0001*orig_total),(n,k,post,orig_total)
            put(opacity,floats(g),t,first)
            radius=np.sqrt(np.maximum(chosen,1.e-16)/np.pi)
            a=np.minimum(.097,np.sqrt(radius**2+(.58*span)**2))
            b=radius*radius/np.maximum(1.e-12,a)
            inactive=chosen<=.0
            a[inactive]=b[inactive]=.000001
            # Both ends of each ellipsoid are closed with smoothly varying
            # normals. The MDL is non-emitting and traces both interfaces.
            basis=np.stack((side,across,axis),axis=1).astype('f4')
            lengths=np.stack((b,b,a),axis=1)[:,:,None].astype('f4')
            pts=template@(basis*lengths)+p[:,None,:]
            normals=template@(basis/np.maximum(lengths,1.e-9))
            normals/=np.maximum(np.linalg.norm(normals,axis=2,keepdims=True),1.e-10)
            assert np.isfinite(pts).all() and np.isfinite(normals).all()
            put(mesh.GetPointsAttr(),xyz(pts),t,first)
            put(mesh.GetNormalsAttr(),xyz(normals),t,first)
            put(mesh.GetExtentAttr(),xyz(np.stack((p.min(0)-.12,p.max(0)+.12))),t,first)
            s['surfaces']=dict(count=len(use),live=int((chosen>0).sum()),optical_area_by_type=burn,
                total_before_m2=orig_total,total_after_m2=post,mean_radius_px=float(np.mean(radius/width)),
                mean_sweep_px=float(np.mean(a/width)),serial_sha256=hashlib.sha256(serial.tobytes()).hexdigest())
            if first:print('FIRST UNIT PASS liquid surfaces',s['surfaces'],flush=True)
            first=False
        if n%4==0:print('STAGE water interfaces',n,len(use),flush=True)
    assert st.GetRootLayer().Save()
    assert mesh.GetPointsAttr().GetNumTimeSamples()==8*len(doc['frames'])
    bound=UsdShade.MaterialBindingAPI(mesh.GetPrim()).ComputeBoundMaterial()[0]
    assert bound and bound.GetPath()==mat.GetPath(),(bound,mat)
    # Check the serialized file independently of the schema wrapper objects.
    verify=Usd.Stage.Open(Sdf.Layer.OpenAsAnonymous(str(layer)),Usd.Stage.LoadNone)
    saved=UsdGeom.Mesh.Get(verify,root+'/DropletBodies')
    binding=UsdShade.MaterialBindingAPI(saved.GetPrim()).ComputeBoundMaterial()[0]
    assert binding and binding.GetPath()==mat.GetPath() and binding.GetSurfaceOutput('mdl').HasConnectedSource()
    interface=UsdShade.Shader.Get(verify,material_path+'/Water')
    assert interface.GetSourceAssetSubIdentifier('mdl')=='LiquidParcel'
    assert interface.GetSourceAsset('mdl').path=='./WaterParcel.mdl'
    assert saved.GetPointsAttr().GetNumTimeSamples()==8*len(doc['frames'])
    assert saved.GetNormalsAttr().GetNumTimeSamples()==8*len(doc['frames'])
    print('VERIFIED SAVED INTERFACE',binding.GetPath(),interface.GetSourceAsset('mdl').path,flush=True)
    doc['parameters']['skins']=settings
    doc['surface_code']=sha(Path(__file__));doc['surface_mdl']=sha(mdl)
    doc['cloud_before']=doc['usd_sha256']
    doc.update(usd_sha256=sha(layer),bytes=layer.stat().st_size)
    doc['reflection']+=' A portion of each population is resolved as closed velocity-swept droplet ensembles in OVRTX. Native MDL dielectric interfaces with a diffuse wet-scattering component; no lamp selection or emission. The surfaces represent groups of drops.'
    assert doc['cloud_before']!=doc['usd_sha256']
    report.write_text(json.dumps(doc,indent=1))
    print('VERIFIED WATER SURFACES',len(doc['frames']),doc['bytes'],doc['surface_mdl'],flush=True)

if __name__=='__main__':
    compute(runpy.run_path('replay/r02/native_stage.py',run_name='__main__'))
