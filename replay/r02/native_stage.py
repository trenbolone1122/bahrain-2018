"""World-space shutter samples only. Author with USD, open in an isolated OVRTX process."""
import os,hashlib,json,io,shutil,time
from pathlib import Path
import numpy as np
from pxr import Usd, Sdf, UsdGeom, UsdShade, Vt, Gf

job=Path(os.environ['BH_JOB']);out=job/'return';jobs=job.parent
def read(p):return json.loads(p.read_text())
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
cfg=read(job/'options.json')
if os.environ.get('BH_STAGE_JOB'):cfg.update(json.loads(os.environ['BH_STAGE_JOB']))
frames=cfg['frames'];full=cfg.get('full',False)
cache=jobs/cfg['cache'];base=jobs/'nybhwetstage04/verge.usda'
if full:
    base=jobs/cfg['base']/'wet.usda'
    with np.load(base.parent/'camera.npz',allow_pickle=False) as data:
        optics={k:data[k] for k in data.files}
assert read(cache/'result.json')['ok'] and read(base.parent/'result.json')['ok']
src=read(cache/'return/world.json')
assert src['device']['is_cuda'] and src['hz']==240
records={r['frame']:r for r in src['frames']}
if not full:assert sorted(records)==list(range(850,960))
else:assert src['scene']==cfg['base'] and src['camera']['verified']
assert frames==sorted(set(frames)) and all(n in records for n in frames)
folder=Path(os.environ.get('BH_NATIVE_STAGE',str(job)));folder.mkdir(exist_ok=True,parents=True)
tmp=(folder/'water.usdc') if folder!=job else Path('/tmp')/(job.name+'-export.usdc')
stage=Usd.Stage.CreateNew(str(tmp))
stage.SetTimeCodesPerSecond(50.);stage.SetFramesPerSecond(50.)
UsdGeom.SetStageMetersPerUnit(stage,1.)
UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
stage.SetStartTimeCode(frames[0]-.25);stage.SetEndTimeCode(frames[-1]+.25)
stage.OverridePrim('/World')
root='/World/Airborne'
UsdGeom.Scope.Define(stage,root)
types=Sdf.ValueTypeNames
mist=stage.DefinePrim(root+'/TyreMist','ParticleField3DGaussianSplat')
def attr(name,t):return mist.CreateAttribute(name,t,custom=False)
mp=attr('positions',types.Point3fArray)
ms=attr('scales',types.Float3Array)
mo=attr('opacities',types.FloatArray)
mq=attr('orientations',types.QuatfArray)
mc=attr('radiance:sphericalHarmonicsCoefficients',types.Float3Array)
mist.CreateAttribute('radiance:sphericalHarmonicsDegree',types.Int,custom=False,variability=Sdf.VariabilityUniform).Set(0)
mat=UsdShade.Material.Define(stage,root+'/Scattering')
shader=UsdShade.Shader.Define(stage,root+'/Scattering/Shader')
shader.SetSourceAsset(Sdf.AssetPath('ParticleFieldSHDiffuse.mdl'),'mdl')
shader.SetSourceAssetSubIdentifier('ParticleFieldSHDiffuse','mdl')
port=shader.CreateOutput('out',types.Token)
port.SetRenderType('material')
mat.CreateSurfaceOutput('mdl').ConnectToSource(port)
UsdShade.MaterialBindingAPI.Apply(mist).Bind(mat)
def water(name,diffuse,roughness):
    path=root+'/'+name
    m=UsdShade.Material.Define(stage,path)
    sh=UsdShade.Shader.Define(stage,path+'/Shader')
    sh.CreateIdAttr('UsdPreviewSurface')
    sh.CreateInput('diffuseColor',types.Color3f).Set(Gf.Vec3f(*diffuse))
    sh.CreateInput('ior',types.Float).Set(1.333)
    sh.CreateInput('roughness',types.Float).Set(roughness)
    sh.CreateInput('metallic',types.Float).Set(0.)
    sh.CreateInput('emissiveColor',types.Color3f).Set(Gf.Vec3f(0.))
    m.CreateSurfaceOutput().ConnectToSource(sh.CreateOutput('surface',types.Token))
    return m
def points(name,material):
    obj=UsdGeom.Points.Define(stage,root+'/'+name)
    obj.SetWidthsInterpolation(UsdGeom.Tokens.vertex)
    UsdShade.MaterialBindingAPI.Apply(obj.GetPrim()).Bind(material)
    return obj
fan=points('TyreFan',water('Sheet',(.54,.60,.65),.105))
rain=points('Rain',water('Water',(.40,.45,.49),.055))
facets=None;liquid=full and cfg.get('droplet_fraction',0)>0
cover=None
if full and cfg.get('cover'):
    from cover_optics import Cover,MESH
    assert liquid and cfg['base'].endswith('-ride')
    cover=Cover(stage,folder,jobs,cfg,frames,optics)
if liquid:
    from water_volume import Scatter
    facets=Scatter(stage,root,mat,cfg)
elif full and cfg.get('facets',1.)>0:
    from water_facets import Surface
    facets=Surface(stage,root,jobs/'bhvlight01/return/lamps.npy',cfg)
def vecs(v):return Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(v,dtype='f4'))
def floats(x):return Vt.FloatArray.FromNumpy(np.ascontiguousarray(x,dtype='f4'))
def setv(a,v,t,initial):
    if initial:assert a.Set(v)
    assert a.Set(v,t)
def put(obj,p,width,t,initial):
    assert np.isfinite(p).all() and np.all(width>=0.)
    setv(obj.GetPointsAttr(),vecs(p),t,initial)
    setv(obj.GetWidthsAttr(),floats(width),t,initial)
    d=float(np.max(width))
    setv(obj.GetExtentAttr(),vecs(np.stack([p.min(0)-d,p.max(0)+d])),t,initial)
def hash01(seed):
    s=seed.astype('u8')&0xffffffff
    s=(s^(s>>16))*2246822519&0xffffffff
    s=(s^(s>>13))*3266489917&0xffffffff
    return ((s^(s>>16))&0xffffff).astype('f4')/16777216.
def offsets(ids,nn):
    key=ids[:,None].astype('i8')*1103515245+np.arange(nn)[None,:]*2654435761
    # Deterministic support samples for a single packet of unresolved drops.
    r=hash01(key)**(1./3.)
    z=hash01(key+6326231)*2.-1.
    theta=hash01(key+12652462)*np.float32(2*np.pi)
    xy=np.sqrt(1.-z*z)
    return np.stack((r*xy*np.cos(theta),r*xy*np.sin(theta),r*z),axis=2).astype('f4')
def cf(x):return np.clip(x,0.,1.)
def author(n):
    rec=records[n];buf=(cache/'samples'/f'{n:04d}.npz').read_bytes()
    assert hashlib.sha256(buf).hexdigest()==rec['sha256']
    with np.load(io.BytesIO(buf),allow_pickle=False) as a:q={k:a[k] for k in a.files}
    f,m=[np.flatnonzero(q['kind']==k) for k in [0,1]]
    assert [len(f),len(m),len(q['rain_p'])]==rec['counts']
    samples=12;cloud=offsets(q['id'][f],samples)
    albedo=np.array([.80,.85,.91],'f4')
    if full:
        albedo=np.array([.978,1.,1.025],'f4')*cfg.get('albedo',.46)
        if facets is not None:
            args=(q,optics['views'][n],[int(optics['width']),int(optics['height'])],optics['race'][n])
            facet_counts=facets.begin(*args) if liquid else facets.begin(*args,optics['shutter'][n]/8.)
    color=(albedo-.5)/.2820947918
    coeff=vecs(np.broadcast_to(color,(len(m),3)))
    rot=Vt.QuatfArray(len(m),Gf.Quatf(1.))
    stats=[];prev=None
    for k in range(8):
        dt=(k-3.5)*.001
        t=n+50.*dt
        if full:
            dt=float(optics['race'][n,k]-optics['time'][n])
            t=float(optics['tc'][n,k])
        initial=n==frames[0] and k==0
        p=q['p']+np.float32(dt)*q['v']
        age=q['age']+np.float32(dt)
        active=(age>=0)&(age<=q['lifetime'])
        tail=cf((q['lifetime']-age)/.036)*active
        young=np.exp(-12.*np.maximum(age,0.))
        ext=q['extinction']*tail*2.12*(1.-.48*young)*(1.-.33*young)
        measure={};rw=q['rain_d']
        if facets is not None:
            rw,measure=facets.write(q,ext,k,t,dt,initial)
        if cover is not None:
            measure['cover']=cover.write(n,k,t,initial)
        ageScale=np.sqrt(cf(age/.55))
        # Optical area follows litres / diameter, not a count of CG particles.
        # World-space width, independent of the number of camera pixels.
        radius=np.sqrt((.019+.097*ageScale[m])**2+.055**2)
        alpha=-np.expm1(-ext[m]*cfg.get('extinction',1.)/(2.*np.pi*radius*radius))
        assert 0.<=alpha.min()<=alpha.max()<=1.
        setv(mp,vecs(p[m]),t,initial)
        setv(ms,vecs(np.repeat(radius[:,None],3,axis=1)),t,initial)
        setv(mo,floats(alpha),t,initial)
        # Keep an orientation and a degree-0 reflectance for every slot.
        if k in (0,7):
            setv(mq,rot,t,initial);setv(mc,coeff,t,initial)
        # Split the optical area of one simulated packet, not its trajectory.
        # No new water mass. This is an unresolved ensemble, not a CFD solve.
        fw=np.sqrt(.29*ext[f]*(4./(np.pi*samples)))
        span=.010+.027*ageScale[f]
        fp=p[f,None,:]+cloud*span[:,None,None]
        put(fan,fp.reshape(-1,3),np.repeat(fw,samples),t,initial)
        rp=q['rain_p']+np.float32(dt)*q['rain_v']
        put(rain,rp,rw,t,initial)
        stats.append(dict(t=t,mist_live=int((alpha>0).sum()),fan_live=int((fw>0).sum()),rain=len(rp),
            fan_elements=len(fp)*samples,mist_peak=float(alpha.max()),mist_optical_m2=float(ext[m].sum(dtype='f8')),
            mean_fan_width_m=float(fw.mean()),mean_rain_width_m=float(q['rain_d'].mean()),**measure))
    return dict(frame=n,source=rec,shutter=stats)
start=time.perf_counter()
report=[]
for n in frames:
    report.append(author(n))
    if len(report)==1:print('FIRST UNIT PASS',n,report[0]['shutter'][0],flush=True)
    if len(report)%4==0:print('STAGE sampled',n,flush=True)
stage.GetRootLayer().Save()
layer=folder/'water.usdc'
if tmp!=layer:shutil.copyfile(tmp,layer)
st=Usd.Stage.Open(str(layer),Usd.Stage.LoadNone)
assert st.GetTimeCodesPerSecond()==50.
for name,key in [('TyreMist','positions'),('TyreFan','points'),('Rain','points')]:
    prim=st.GetPrimAtPath(root+'/'+name)
    assert UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()[0]
    a=prim.GetAttribute(key)
    assert a.GetNumTimeSamples()==8*len(frames)
    for row in report:
        for item in row['shutter']:
            t=item['t'];cnt=len(a.Get(t))
            if name=='TyreMist':
                assert cnt==row['source']['counts'][1]
                assert all(len(prim.GetAttribute(k).Get(t))==cnt for k in ['orientations','scales','opacities','radiance:sphericalHarmonicsCoefficients'])
            else:assert cnt==item['fan_elements' if name=='TyreFan' else 'rain']
if not full:assert 'WaterTracks' in base.read_text() and 'TrafficSpray' in base.read_text()
else:
    assert read(base.parent/'return/weather.json')['root']==sha(base)
    if cover is not None:
        obj=st.GetPrimAtPath(MESH)
        assert obj and obj.GetAttribute('points').GetNumTimeSamples()==8*len(frames)
        assert obj.GetAttribute('normals').GetNumTimeSamples()==8*len(frames)
        assert UsdShade.MaterialBindingAPI(obj).ComputeBoundMaterial()[0]
        assert (folder/'CoverWater.mdl').is_file()
    if liquid:
        assert not st.GetPrimAtPath(root+'/Reflections')
        group=st.GetPrimAtPath(root+'/LiquidDetail')
        assert group and UsdShade.MaterialBindingAPI(group).ComputeBoundMaterial()[0]
        assert group.GetAttribute('positions').GetNumTimeSamples()==8*len(frames)
        for row in report:
            for s in row['shutter']:
                assert all(len(group.GetAttribute(k).Get(s['t']))==s['droplet_samples'] for k in ('positions','scales','opacities','orientations','radiance:sphericalHarmonicsCoefficients'))
    elif facets is not None:
        assert st.GetPrimAtPath(root+'/Reflections').GetAttribute('points').GetNumTimeSamples()==8*len(frames)
# Separate, non-destructive overlays for the controlled exposure and isolation tests.
for mode,omit in {'all':[],'off':['TyreMist','TyreFan','Rain'],'mist':['TyreFan','Rain'],'drops':['TyreMist'],'rain':['TyreMist','TyreFan']}.items():
    if facets is not None and mode!='all':omit=omit+['LiquidDetail' if liquid else 'Reflections']
    hidden='\n'.join('        over "'+x+'" (active = false) {}' for x in omit)
    p=folder/(mode+'.usda')
    p.write_text('''#usda 1.0
(
    defaultPrim = "World"
    metersPerUnit = 1
    timeCodesPerSecond = 50
    framesPerSecond = 50
    upAxis = "Z"
    subLayers = [@./water.usdc@, @'''+str(base)+'''@]
)
over "World" {
    over "Spray" (active = false) {}
    over "TrafficSpray" (active = false) {}
    over "Airborne" {
'''+hidden+'''
    }
}
over "Render" {
    over "Camera" {
        bool omni:rtx:gaussian:skipTonemapping:enabled = false
        bool omni:rtx:rtpt:gaussian:nonStochastic:enabled = false
    }
}
''')
    assert Sdf.Layer.FindOrOpen(str(p))
    if folder==job:shutil.copyfile(p,out/p.name)
info=dict(format='World-space, non-emissive: SH diffuse Gaussian tyre mist, area-conserving tyre-fan quadrature, prescribed falling rain. Original render stage composed without its two legacy sprays.',frames=report,usd_sha256=sha(layer),bytes=layer.stat().st_size,
          stage_sha256=sha(base),author_sha256=sha(Path(__file__)),source=cache.name,author_s=time.perf_counter()-start)
if full:
    info.update(parameters={k:cfg.get(k) for k in ['albedo','facets','roughness','frequency','extinction']},
        base=base.parent.name,facet_code=sha(Path('replay/r02/water_facets.py')),
        reflection='Simulated packets sampled as non-emissive reflection caps directed toward fixture positions. Modelled high-frequency optical response; no screen-space water pass.')
    if liquid:
        info.update(parameters={k:cfg[k] for k in ('albedo','extinction','droplet_fraction','spread','contrast','optical')},
            facet_code=sha(Path('replay/r02/water_volume.py')),
            reflection='Non-emissive fine 3D scattering with per-trajectory covariance. No lamp-aimed caps. Positions from the same CUDA samples. Optical support and apparent brightness are estimates, not individual spherical-drop ray tracing.')
    if cover is not None:
        info['parameters'].update({k:cfg[k] for k in ('cover','cover_scale','cover_blur','cover_curve')})
        info['cover']=cover.param
((out if folder==job else folder)/'stage.json').write_text(json.dumps(info,indent=2))
print('VERIFIED WORLD LAYER',len(report),'frames',info['bytes'],'bytes',info['author_s'],'s',flush=True)
