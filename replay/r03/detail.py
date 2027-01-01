"""Check the composed glove on all eight shutter samples. Build a separate bench view."""
from pathlib import Path
import os,json
import numpy as np
from PIL import Image
from pxr import Usd,UsdGeom,UsdShade,UsdLux,Sdf,Gf,Vt
job=Path(os.environ['BH_JOB']);jobs=job.parent;out=job/'return'
read=lambda p:json.loads(p.read_text())
cfg=read(job/'options.json');src=jobs/cfg['stage']
assert read(src/'result.json')['ok']
root='/World/Cars/W09_44';cab=root+'/Cockpit';wheel=cab+'/Steering'
old=Usd.Stage.Open(str(jobs/'raceonboard01/onboard.usda'))
unedited=Usd.Stage.Open(str(src/'ride.usdc'))
oldkeys=old.GetPrimAtPath(wheel+'/GloveL/Geometry/FABRIC_0000').GetAttribute('points').GetTimeSamples()
data=read(jobs/'bhqhands03/return/shifts.json')
shifts=[r['stage'] for r in data['shifts']]
keys=np.array(sorted(map(float,data['keys'])))
repeat=[t for t in oldkeys if min(abs(t-x) for x in shifts)<3.5 and t not in keys]
print('CHECK intermediary keys',len(repeat),repeat[:10])
st=Usd.Stage.CreateNew(str(job/'ride.usdc'));l=st.GetRootLayer()
l.subLayerPaths=[os.path.relpath(src/'ride.usdc',job)]
st.SetDefaultPrim(st.GetPrimAtPath('/World'));st.SetFramesPerSecond(50);st.SetTimeCodesPerSecond(50)
st.SetStartTimeCode(0);st.SetEndTimeCode(438)
UsdGeom.SetStageMetersPerUnit(st,1.);UsdGeom.SetStageUpAxis(st,'Z')
pile=0
for p in Usd.PrimRange(st.GetPrimAtPath('/World/Track')):
    if not p.IsA(UsdShade.Shader):continue
    a=p.GetAttribute('inputs:file')
    if a and a.Get() and a.Get().resolvedPath.endswith('/Pile.png'):
        if not pile:
            path=jobs.parent/'replay/r01/track/textures/verge_grass.png'
            with Image.open(path) as im:g=np.asarray(im.convert('L'),dtype='f4')/255.
            assert g.shape==(4096,4096)
            def slope(ax):return sum(k*(np.roll(g,n,ax)-np.roll(g,-n,ax)) for n,k in ((1,1.1),(3,.65),(12,.22)))
            a3=np.dstack((slope(1),-slope(0),np.ones_like(g)))
            a3/=np.linalg.norm(a3,axis=-1)[:,:,None]
            Image.fromarray(np.uint8(np.rint((1+a3)*127.5))).save(job/'Pile.png',compress_level=1)
        a.Set(Sdf.AssetPath('./Pile.png'));pile+=1
occluded=[];attrlist=[]
for p in st.GetPrimAtPath(wheel+'/GloveL/Geometry').GetChildren():
    if not p.IsA(UsdGeom.Mesh):continue
    for key in ('points','normals','extent'):
        attr=p.GetAttribute(key)
        if repeat:
            original=unedited.GetAttributeAtPath(attr.GetPath())
            for t in original.GetTimeSamples():
                if t not in repeat:attr.Set(original.Get(t),t)
        if key=='points':attrlist.append(str(attr.GetPath()))
assert l.Save()
del st,l
st=Usd.Stage.Open(str(job/'ride.usdc'))
scores=[]
for s in shifts:
    mx=-1.
    for x in attrlist:
        a=st.GetAttributeAtPath(x);b=old.GetAttributeAtPath(x)
        dist=np.linalg.norm(np.array(a.Get(s))-np.array(b.Get(s)),axis=1)
        if dist.max()>mx:mx=float(dist.max());idx=int(dist.argmax());tag=x
    a=st.GetAttributeAtPath(tag);b=old.GetAttributeAtPath(tag)
    def val(t):
        return 1000*(a.Get(float(t))[idx]-b.Get(float(t))[idx]).GetLength()
    x=np.arange(s-3,s+5)[:,None]+(.0095*50)*((np.arange(8)+.5)/8.-.5)
    arc=np.array([[val(t) for t in row] for row in x])
    assert arc[0].max()<.05 and arc[-1].max()<.05 and arc[3].min()>mx*985
    means=arc.mean(axis=1);assert means[1]<means[2]<means[3]+.1 and means[4]>means[5]>means[6]
    scores.append(dict(source=s+1114,vertex=idx,attr=tag,mm=arc.tolist()))
    print('PASS shift',s+1114,means.round(3).tolist())
report=dict(interleaved_rest_times_removed=repeat,pile_textures=pile,cycles=scores)
(out/'shutter.json').write_text(json.dumps(report,indent=2))
(out/'ride-inspection.json').write_bytes((src/'return/ride-inspection.json').read_bytes())
diag=Usd.Stage.CreateNew(str(job/'bench.usdc'));L=diag.GetRootLayer()
diag.SetFramesPerSecond(50);diag.SetTimeCodesPerSecond(50);diag.SetStartTimeCode(0);diag.SetEndTimeCode(438)
UsdGeom.SetStageMetersPerUnit(diag,1.);UsdGeom.SetStageUpAxis(diag,'Z')
world=UsdGeom.Xform.Define(diag,'/World');diag.SetDefaultPrim(world.GetPrim())
car=diag.OverridePrim(root)
car.GetReferences().AddReference('./ride.usdc',root)
UsdGeom.Xformable(car).ClearXformOpOrder()
for parent,keep in [(root,{'Cockpit','Looks'}),(cab,{'Steering','Looks'})]:
    for p in diag.GetPrimAtPath(parent).GetChildren():
        if p.GetName() not in keep and p.IsA(UsdGeom.Imageable):p.SetActive(False)
path=wheel+'/BenchCamera';cam=UsdGeom.Camera.Define(diag,path)
cam.GetPrim().AddAppliedSchema('OmniSensorGenericCameraCoreAPI')
cam.GetPrim().CreateAttribute('omni:sensor:frameRate',Sdf.ValueTypeNames.Double2,custom=False).Set(Gf.Vec2d(0.,1.))
eye=Gf.Vec3d(.236,.159,.119);target=Gf.Vec3d(.052,.104,.013)
cam.MakeMatrixXform().Set(Gf.Matrix4d().SetLookAt(eye,target,Gf.Vec3d(0,0,1)).GetInverse())
cam.CreateHorizontalApertureAttr(.096);cam.CreateVerticalApertureAttr(.054)
cam.CreateFocalLengthAttr(.116);cam.CreateClippingRangeAttr(Gf.Vec2f(.003,3.));cam.CreateFStopAttr(0.)
cam.CreateShutterOpenAttr(0.);cam.CreateShutterCloseAttr(0.)
for n,eye,power in [('Key',(.38,.29,.38),3.8),('Rim',(.09,-.32,.23),2.3),('Fill',(.24,.28,-.18),1.6)]:
    lt=UsdLux.RectLight.Define(diag,wheel+'/'+n)
    lt.CreateWidthAttr(.34);lt.CreateHeightAttr(.22);lt.CreateIntensityAttr(power)
    lt.MakeMatrixXform().Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye),target,Gf.Vec3d(0,0,1)).GetInverse())
assert L.Save() and not diag.GetCompositionErrors()
(out/'bench-inspection.json').write_text(json.dumps(dict(camera=path,mode='isolated diagnostic, not replay camera')))
print('VERIFIED',len(scores),pile)
