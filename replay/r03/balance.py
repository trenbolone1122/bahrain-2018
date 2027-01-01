from pathlib import Path
import os,json
from pxr import Usd,UsdGeom,UsdLux,Gf,Sdf
job=Path(os.environ['BH_JOB']);jobs=job.parent;out=job/'return'
src=jobs/'bhqstage02';detail=jobs/'bhqdetail02'
def jacket(view,base,end):
    st=Usd.Stage.CreateNew(str(job/(view+'.usdc')))
    st.GetRootLayer().subLayerPaths=[os.path.relpath(base,job)]
    st.SetDefaultPrim(st.GetPrimAtPath('/World'));st.SetFramesPerSecond(50);st.SetTimeCodesPerSecond(50)
    st.SetStartTimeCode(0);st.SetEndTimeCode(end);UsdGeom.SetStageUpAxis(st,'Z');UsdGeom.SetStageMetersPerUnit(st,1.)
    assert not st.GetCompositionErrors()
    return st
st=jacket('live',src/'live.usdc',1060)
def key(name,keys):
    lt=UsdLux.RectLight.Get(st,'/World/Bounce/'+name)
    assert lt
    a=lt.GetIntensityAttr()
    assert not a.GetNumTimeSamples()
    for t,value in keys:a.Set(value,t)
# The two cameras look at different faces of the same grass bank.
# Do not change the albedo, coverage or source illumination of the cars.
key('Verge',[(0,.36),(719.6,.36),(719.7,2.5),(1061,2.5)])
key('PitWall',[(0,2.85),(305.6,2.85),(305.7,8.5),(491.6,8.5),(491.7,2.85),(1061,2.85)])
assert st.GetRootLayer().Save()
(out/'live-inspection.json').write_bytes((src/'return/live-inspection.json').read_bytes())
st=jacket('bench',detail/'bench.usdc',438)
root='/World/Cars/W09_44';wheel=root+'/Cockpit/Steering'
before={path:st.GetPrimAtPath(path).IsDefined() for path in ['/World/Cars',root,wheel]}
print('CHECK initial bench definitions',before)
UsdGeom.Scope.Define(st,'/World/Cars')
if not st.GetPrimAtPath(root).IsDefined():UsdGeom.Xform.Define(st,root)
assert st.GetPrimAtPath(wheel).IsDefined()
for parent,keep in [(root,{'Cockpit','Looks'}),(root+'/Cockpit',{'Steering','Looks'})]:
    for p in st.GetPrimAtPath(parent).GetChildren():
        if p.GetName() not in keep and p.IsA(UsdGeom.Imageable):p.SetActive(False)
cam=UsdGeom.Camera.Get(st,wheel+'/BenchCamera');assert cam and cam.GetPrim().IsDefined()
for key,value in [('exposure',0.),('exposure:fStop',1.),('exposure:iso',100.),('exposure:responsivity',1.),('exposure:time',1.)]:
    cam.GetPrim().CreateAttribute(key,Sdf.ValueTypeNames.Float,custom=False).Set(value)
for name,power in [('Key',12.),('Rim',6.8),('Fill',4.2)]:
    l=UsdLux.RectLight.Get(st,wheel+'/'+name);l.CreateIntensityAttr().Set(power);l.CreateNormalizeAttr(False)
    l.GetPrim().CreateAttribute('visibleInPrimaryRay',Sdf.ValueTypeNames.Bool,custom=True).Set(False)
assert st.GetRootLayer().Save()
st=Usd.Stage.Open(str(job/'bench.usdc'))
parts=[p for p in st.Traverse() if p.IsA(UsdGeom.Mesh) and str(p.GetPath()).startswith(wheel)]
assert len(parts)>210
for s in [215,218,222]:
    c=UsdGeom.XformCache(s);camera=c.GetLocalToWorldTransform(st.GetPrimAtPath(wheel+'/BenchCamera'))
    mat=c.GetLocalToWorldTransform(st.GetPrimAtPath(wheel))
    eye=mat.GetInverse().Transform(camera.ExtractTranslation())
    assert (eye-Gf.Vec3d(.236,.159,.119)).GetLength()<.0001
    assert UsdGeom.Imageable(st.GetPrimAtPath(wheel+'/GloveL/Geometry/FABRIC_0000')).ComputeVisibility(s)!='invisible'
(out/'bench-inspection.json').write_bytes((detail/'return/bench-inspection.json').read_bytes())
print('VERIFIED wheel detail',len(parts),eye)
