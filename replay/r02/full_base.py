"""Compose only weather over the verified dry production layers, then check every camera sample."""
import csv,os,json,hashlib,re
from pathlib import Path
import numpy as np
from pxr import Usd,UsdGeom,UsdShade,Sdf,UsdUtils
job=Path(os.environ['BH_JOB']);jobs=job.parent;out=job/'return'
def read(p):return json.loads(p.read_text())
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def rows(p):
    with p.open() as f:return list(csv.DictReader(f))
cfg=read(job/'options.json');view=cfg['view'];ride=view=='ride'
dry=jobs/('bhqdetail02/ride.usdc' if ride else 'bhqbalance01/live.usdc')
old=jobs/'nybhwetstage04/crest.usda'
for f in [old,dry,jobs/'raceonly01/return',jobs/'nybhwetstage02/Batched.usdc']:
    assert read(f.parent/'result.json')['ok'],f
edit=rows(jobs/'raceonly01/return/edit.csv')
live=rows(Path('setup/targets/cameras.csv'));clocks=rows(jobs/'raceonboard01/return/onboard.csv') if ride else live[:1061]
assert len(edit)==1500 and len(clocks)==(439 if ride else 1061)
t=np.array([float(r['time']) for r in clocks]);shutter=np.array([float(r['shutter']) for r in clocks])
assert np.allclose(t,[float(r['race_time']) for r in (edit[1061:] if ride else edit[:1061])],atol=1e-8,rtol=0)
tc=np.arange(len(t))[:,None]+50.*shutter[:,None]*((np.arange(8)+.5)/8.-.5)
def replay(c):
    f=c+1114.; a=np.zeros_like(f)
    for b in (1465.,1478.,1512.,1554.):
        x=np.clip((f-b+9.)/18.,0.,1.);a+=x*x*(3.-2.*x)
    return (f-994.-a)/50.
if ride:assert np.max(np.abs(replay(np.arange(len(t)))-t))<1.e-8
exposure=replay(tc) if ride else t[:,None]+(tc-np.arange(len(t))[:,None])/50.
base=job/'weather.usda'
raw=old.read_text()
assert raw.count('../ogstraightvaluesmastercrest02/crest.usdc')==1
raw=raw.replace('../ogstraightvaluesmastercrest02/crest.usdc',os.path.relpath(dry,job))
raw=raw.replace('@./Film.png@','@../nybhwetstage04/Film.png@')
raw=raw.replace('endTimeCode = 1060','endTimeCode = '+str(len(t)-1))
for name in ['Spray','TrafficSpray']:
    first=raw.index('    def Xform "'+name+'"')
    last=raw.index('    }',first)+5
    raw=raw[:first]+raw[last:]
assert 'nybhprimary01' not in raw and 'nybhtraffic01' not in raw
base.write_text(raw)
print('STAGE composing',view,dry,flush=True)
cam_path='/World/Cars/W09_44/ReplayCam' if ride else '/World/ShotCam'
dryStage=Usd.Stage.Open(str(dry)); wet=Usd.Stage.Open(str(base))
assert wet and dryStage and not wet.GetCompositionErrors()
assert not wet.GetPrimAtPath('/World/Spray') and not wet.GetPrimAtPath('/World/TrafficSpray')
assert wet.GetPrimAtPath('/World/Track').GetVariantSet('weather').GetVariantSelection()=='wet'
assert wet.GetPrimAtPath('/World/WaterTracks')
groups=['/World/Cars/'+c for c in ('W09_44','RS18_27','MCL33_14','VJM11_31')]
for k in groups:
    assert wet.GetPrimAtPath(k).GetVariantSet('tires').GetVariantSelection()=='wet'
    for corner in ('FL','FR','RL','RR'):
        assert wet.GetPrimAtPath(k+'/Corners/'+corner+'/Upright/Axle/Spin/Tire')
for path in ['Halo','Steering/GloveL','Steering/GloveR','Helmet/Visor','Steering/Controls']:
    assert wet.GetPrimAtPath(groups[0]+'/Cockpit/'+path)
for name in ('Circuit','Climb','Pavement','Pits','Grandstands','StandLamps','Foliage','Barriers'):
    assert wet.GetPrimAtPath('/World/Track/'+name)
assert len(UsdGeom.PointInstancer.Get(wet,'/World/Track/Spectators/Copies').GetPositionsAttr().Get(0))==52167
for name in ['Gravel','GravelN','Binder','BinderN','Turf','AsphaltNormal','Cast']:
    assert any(k.endswith('/'+name+'.png') and min(s)>=4096 for k,s in read(dry.parent/'return'/(view+'-inspection.json'))['assets'].items()),name
def equal_at(path):
    a=dryStage.GetPrimAtPath(path); b=wet.GetPrimAtPath(path)
    assert a and b
    for key in a.GetProperties():
        if not key.GetName().startswith('xformOp:'):continue
        other=b.GetAttribute(key.GetName())
        assert key.GetTimeSamples()==other.GetTimeSamples()
        assert all(key.Get(z)==other.Get(z) for z in key.GetTimeSamples())
for k in groups:equal_at(k)
if ride:
    path=groups[0]+'/Cockpit/Steering/GloveL/Geometry/FABRIC_0000'
    a=dryStage.GetPrimAtPath(path).GetAttribute('points')
    b=wet.GetPrimAtPath(path).GetAttribute('points')
    assert b.GetNumTimeSamples()>300 and a.GetTimeSamples()==b.GetTimeSamples()
    for s in (218,233,246,256,268,288):assert a.Get(s)==b.Get(s)
print('VERIFIED shared transforms, terrain and cockpit',view,flush=True)
cam=UsdGeom.Camera.Get(wet,cam_path);before=UsdGeom.Camera.Get(dryStage,cam_path)
assert cam and before
width,height=(2688,1512) if ride else (1920,1080)
poses=[];signature=hashlib.sha256();posesig=hashlib.sha256()
for i,x in enumerate(tc):
    for tm in x:
        z=float(tm)
        cache=UsdGeom.XformCache(Usd.TimeCode(z))
        M=cache.GetLocalToWorldTransform(cam.GetPrim())
        assert M==cache.GetLocalToWorldTransform(before.GetPrim())
        m=np.asarray(M)
        for a,b in [(cam.GetFocalLengthAttr(),before.GetFocalLengthAttr()),(cam.GetHorizontalApertureAttr(),before.GetHorizontalApertureAttr()),(cam.GetVerticalApertureAttr(),before.GetVerticalApertureAttr()),(cam.GetFocusDistanceAttr(),before.GetFocusDistanceAttr()),(cam.GetFStopAttr(),before.GetFStopAttr())]:
            assert a.Get(z)==b.Get(z)
        f=width*float(cam.GetFocalLengthAttr().Get(z))/float(cam.GetHorizontalApertureAttr().Get(z))
        poses.append(np.vstack([m[3,:3],m[0,:3],-m[1,:3],-m[2,:3],[f,0,0]]))
        signature.update(m.tobytes())
        for k in groups:
            a=cache.GetLocalToWorldTransform(dryStage.GetPrimAtPath(k));b=cache.GetLocalToWorldTransform(wet.GetPrimAtPath(k))
            assert a==b,(z,k)
            posesig.update(np.array(a).tobytes())
    if not i:print('FIRST UNIT PASS',i,t[i],cam_path,flush=True)
poses=np.asarray(poses,dtype='f4').reshape(len(t),8,5,3)
assert np.isfinite(poses).all()
np.savez(job/'camera.npz',time=t,shutter=shutter,views=poses,tc=tc,race=exposure,width=width,height=height)
print('VERIFIED',len(poses)*8,'paired camera and car samples',flush=True)
track_samples=0
if ride:
    # Wet grooves use the *race* clock. The onboard starts during the first
    # angle, crosses a cut and has its own time remap near the end.
    rt=job/'Grooves.usdc'
    layer=Usd.Stage.CreateNew(str(rt));layer.SetFramesPerSecond(50);layer.SetTimeCodesPerSecond(50)
    UsdGeom.SetStageUpAxis(layer,'Z');UsdGeom.SetStageMetersPerUnit(layer,1.)
    live_t=np.array([float(r['time']) for r in live])
    grid=np.linspace(-.5,len(t)-.5,50001)
    align=np.interp(replay(grid),live_t,np.arange(len(live_t)))
    tracks=wet.GetPrimAtPath('/World/WaterTracks')
    for p in Usd.PrimRange(tracks):
        if not p.IsA(UsdGeom.Mesh):continue
        attr=UsdGeom.Mesh(p).GetPointsAttr()
        keys=np.array(attr.GetTimeSamples())
        if not len(keys):continue
        lo=np.searchsorted(keys,align[0]);hi=np.searchsorted(keys,align[-1],side='right')
        samples=np.unique(np.r_[align[0],keys[lo:hi],align[-1]])
        a=layer.OverridePrim(p.GetPath()).CreateAttribute('points',Sdf.ValueTypeNames.Point3fArray,custom=False)
        for original,new in zip(samples,np.interp(samples,align,grid)):
            assert a.Set(attr.Get(float(original)),float(new));track_samples+=1
    assert layer.GetRootLayer().Save() and track_samples>1000
    print('VERIFIED groove clock',track_samples,flush=True)
root=job/'wet.usda'
composition=Usd.Stage.CreateNew(str(root))
composition.GetRootLayer().subLayerPaths=(['./Grooves.usdc'] if ride else [])+['./weather.usda']
composition.SetDefaultPrim(composition.GetPrimAtPath('/World'))
composition.SetTimeCodesPerSecond(50);composition.SetFramesPerSecond(50)
composition.SetStartTimeCode(0);composition.SetEndTimeCode(len(t)-1)
UsdGeom.SetStageMetersPerUnit(composition,1.);UsdGeom.SetStageUpAxis(composition,'Z')
assert composition.GetRootLayer().Save()
st=Usd.Stage.Open(str(root))
assert st and not st.GetCompositionErrors() and st.GetPrimAtPath(cam_path).IsActive()
info=dict(dry=dry.parent.name,base=sha(base),root=sha(root),view=view,frames=len(clocks),size=[width,height],
    camera=cam_path,clock_sha256=sha(job/'camera.npz'),camera_sha256=signature.hexdigest(),
    pose_sha256=posesig.hexdigest(),same_camera_and_car_samples=len(poses)*8,groove_samples=track_samples,
    film=sha(jobs/'nybhwetstage04/Film.png'),wheels=16,halo=True,verified=True)
(out/'weather.json').write_text(json.dumps(info,indent=2))
print('VERIFIED wet base',info,flush=True)
