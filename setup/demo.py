"""Author and re-open the standalone connection test. Never used for race pictures."""
from pathlib import Path
import argparse
import json
import os
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade, Vt

FPS=50
def vec(v):
    return Gf.Vec3d(*map(float, v))

def orient(q):
    x,y,z,w=map(float,q)
    return Gf.Quatf(w,x,y,z).GetNormalized()

def material(s, name, rgb, rough=.45, metal=.0):
    m=UsdShade.Material.Define(s,'/World/Looks/'+name)
    surf=UsdShade.Shader.Define(s,m.GetPath().AppendChild('Surface'))
    surf.CreateIdAttr('UsdPreviewSurface')
    for prop,typ,val in [('diffuseColor',Sdf.ValueTypeNames.Color3f,Gf.Vec3f(*rgb)),
                         ('roughness',Sdf.ValueTypeNames.Float,rough),
                         ('metallic',Sdf.ValueTypeNames.Float,metal)]:
        surf.CreateInput(prop,typ).Set(val)
    m.CreateSurfaceOutput().ConnectToSource(surf.ConnectableAPI(),'surface')
    return m

def bind(obj,mat):
    UsdShade.MaterialBindingAPI.Apply(obj.GetPrim()).Bind(mat)

def box(stage,path,xyz,size,mat):
    obj=UsdGeom.Cube.Define(stage,path)
    obj.CreateSizeAttr(1)
    obj.AddTranslateOp().Set(vec(xyz))
    obj.AddScaleOp().Set(Gf.Vec3f(*map(float,size)))
    bind(obj,mat)
    return obj

def camera(s,eye,center,fl=52):
    cam=UsdGeom.Camera.Define(s,'/World/ShotCam')
    cam.GetPrim().SetMetadata('apiSchemas',Sdf.TokenListOp.Create(prependedItems=['OmniSensorGenericCameraCoreAPI']))
    cam.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(vec(eye),vec(center),Gf.Vec3d(0,0,1)).GetInverse())
    cam.CreateHorizontalApertureAttr(36)
    cam.CreateVerticalApertureAttr(20.25)
    cam.CreateFocalLengthAttr(float(fl))
    cam.CreateClippingRangeAttr(Gf.Vec2f(.04,2000))
    cam.CreateFocusDistanceAttr(float(np.linalg.norm(np.subtract(eye,center))))
    for k,v in [('exposure',0),('exposure:time',1),('exposure:responsivity',1),('exposure:iso',100),('exposure:fStop',1)]:
        cam.GetPrim().CreateAttribute(k,Sdf.ValueTypeNames.Float,custom=False).Set(float(v))
    return cam

def pose_ops(xform):
    return xform.AddTranslateOp(),xform.AddOrientOp()

def make_fixture():
    # Deterministic unit fixture for testing USD interpolation in isolation, not vehicle dynamics.
    t=np.linspace(1.8,2.6,97)
    pos=np.stack([(t-2.2)*9,t*0,t*0+.52],-1)[:,None,:]
    wp=pos[:,:,None,:]+np.array([[1.65,.83,-.19],[1.65,-.83,-.19],[-1.65,.83,-.19],[-1.65,-.83,-.19]])
    ang=(t-1.8)*9/.33
    wq=np.stack([ang*0,np.sin(ang/2),ang*0,np.cos(ang/2)],-1)[:,None,None,:]
    return dict(time=t,pos=pos,quat=np.tile([0.,0.,0.,1.],(len(t),1,1)),
                wheel_pos=wp,wheel_quat=np.tile(wq,(1,1,4,1)),radius=np.full((1,4),.33),width=np.full((1,4),.32))

def author(cache,dest,spray=None,linkage=None,start=2.,stop=2.4,fixture=False):
    dest=Path(dest).resolve()
    dest.parent.mkdir(exist_ok=True,parents=True)
    times=cache['time']
    assert times.min()<=start<stop<=times.max()
    rows=np.where((times>=start-.03)&(times<=stop+.03))[0]
    p=cache['pos'][rows,0]
    center=p.mean(axis=0)
    spread=np.linalg.norm(p[-1]-p[0])
    assert spread>.01
    s=Usd.Stage.CreateNew(str(dest))
    s.SetTimeCodesPerSecond(FPS)
    s.SetFramesPerSecond(FPS)
    s.SetStartTimeCode(start*FPS)
    s.SetEndTimeCode(stop*FPS)
    UsdGeom.SetStageUpAxis(s,UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(s,1.)
    root=UsdGeom.Xform.Define(s,'/World')
    s.SetDefaultPrim(root.GetPrim())
    root.GetPrim().SetCustomDataByKey('demoSource','USD_INTERPOLATION_FIXTURE' if fixture else 'OVPHYSX_CACHE')
    if spray:
        s.GetRootLayer().subLayerPaths.append(os.path.relpath(Path(spray).resolve(),dest.parent))
    ground=material(s,'Floor',(.043,.055,.067),.56)
    paint=material(s,'Paint',(.86,.87,.78))
    blue=material(s,'TestBody',(.035,.28,.39),.23,.48)
    decal=material(s,'Mark',(1.,.32,.02))
    black=material(s,'Tires',(.014,.016,.018),.64)
    steel=material(s,'Linkage',(.5,.52,.54),.2,.8)
    box(s,'/World/Pad',[center[0],center[1],-.065],(110,110,.13),ground)
    for k in range(-7,8):
        box(s,f'/World/Marks/M{k+7}',[center[0]+k*3.5,center[1]+2,.002],(2,.15,.003),paint)
    vehicle=UsdGeom.Xform.Define(s,'/World/Body')
    body=pose_ops(vehicle)
    box(s,'/World/Body/Core',(0,0,.16),(3.9,1.36,.46),blue)
    box(s,'/World/Body/Nose',(1.91,0,.18),(.12,1.38,.28),decal)
    wheels=[]
    for i,k in enumerate(('FL','FR','RL','RR')):
        path='/World/'+k
        wheels.append(pose_ops(UsdGeom.Xform.Define(s,path)))
        tire=UsdGeom.Cylinder.Define(s,path+'/Tire')
        r=float(cache['radius'][0,i])
        width=float(cache['width'][0,i])
        tire.CreateRadiusAttr(r)
        tire.CreateHeightAttr(width)
        tire.CreateAxisAttr('Y')
        bind(tire,black)
        box(s,path+'/Marker',[0,0,r*.46],[.055,width+.012,r*.82],paint)
    for row in rows:
        t=float(times[row]*FPS)
        body[0].Set(vec(cache['pos'][row,0]),t)
        body[1].Set(orient(cache['quat'][row,0]),t)
        for i,(x,q) in enumerate(wheels):
            x.Set(vec(cache['wheel_pos'][row,0,i]),t)
            q.Set(orient(cache['wheel_quat'][row,0,i]),t)
    if linkage:
        # Interchange: world-space endpoints, one or more links, indexed by time.
        link=np.load(linkage)
        if 'link_in_world' in link:
            active=np.asarray(link['corners_solved'],bool).reshape(-1)
            if not active.any():raise RuntimeError('No solved corners')
            a=link['link_in_world'][:,0,active].reshape(len(link['time']),-1,3)
            b=link['link_out_world'][:,0,active].reshape(len(link['time']),-1,3)
        else:
            a,b=link['a_world'],link['b_world']
            if a.ndim==2:a=a[:,None]; b=b[:,None]
        if not np.isfinite(a).all() or not np.isfinite(b).all():raise ValueError('Invalid linkage cache')
        for i in range(a.shape[1]):
            rod=UsdGeom.Cylinder.Define(s,f'/World/Links/Arm{i}')
            rod.CreateAxisAttr('Z'); rod.CreateRadiusAttr(.025); bind(rod,steel)
            move=rod.AddTranslateOp();rot=rod.AddOrientOp()
            for t,x,y in zip(link['time'],a[:,i],b[:,i]):
                if t<start-.03 or t>stop+.03:continue
                tc=float(t*FPS)
                v=vec(y-x)
                if v.GetLength()<.001:raise ValueError('Degenerate connection')
                rod.GetHeightAttr().Set(v.GetLength(),tc)
                move.Set(vec((x+y)*.5),tc)
                rot.Set(Gf.Quatf(Gf.Rotation(Gf.Vec3d(0,0,1),v).GetQuat()),tc)
    d=UsdLux.DomeLight.Define(s,'/World/Fill')
    d.CreateIntensityAttr(1.1)
    d.CreateColorAttr(Gf.Vec3f(.63,.75,1.))
    key=UsdLux.RectLight.Define(s,'/World/Key')
    key.CreateHeightAttr(4.);key.CreateWidthAttr(7.);key.CreateIntensityAttr(65.)
    key.AddTranslateOp().Set(vec(center+[1,-2,6.7]))
    distance=(spread+7.5)*1.35
    camera(s,center+np.array([-distance*.38,-distance,.28*distance]),center,44)
    s.GetRootLayer().Save()
    del s
    verify(dest)

def verify(file):
    scene=Usd.Stage.Open(str(file))
    assert scene and scene.GetDefaultPrim().GetName()=='World'
    assert UsdGeom.GetStageUpAxis(scene)=='Z' and UsdGeom.GetStageMetersPerUnit(scene)==1.
    first,last=scene.GetStartTimeCode(),scene.GetEndTimeCode()
    samples={}
    for k in ['Body','FL','FR','RL','RR']:
        obj=UsdGeom.Xformable(scene.GetPrimAtPath('/World/'+k))
        points=[obj.ComputeLocalToWorldTransform(t).ExtractTranslation() for t in (first,last)]
        delta=(points[1]-points[0]).GetLength()
        assert delta>.001
        samples[k]=dict(displacement_m=delta,start=list(points[0]),end=list(points[1]))
    report={'layer':file.name,'source':scene.GetDefaultPrim().GetCustomDataByKey('demoSource'),
            'samples':samples,'start':first,'stop':last,'fps':scene.GetFramesPerSecond(),
            'links':bool(scene.GetPrimAtPath('/World/Links')),'spray':bool(scene.GetPrimAtPath('/World/Spray'))}
    file.with_suffix('.json').write_text(json.dumps(report,indent=2))
    print(report['source'],'standalone USD roundtrip PASS',samples['Body']['displacement_m'],'m',flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    x=p.add_mutually_exclusive_group(required=True)
    x.add_argument('--cache',type=Path);x.add_argument('--fixture',action='store_true')
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--spray',type=Path);p.add_argument('--linkage',type=Path)
    p.add_argument('--start',type=float,default=2.);p.add_argument('--stop',type=float,default=2.4)
    a=p.parse_args()
    author(make_fixture() if a.fixture else np.load(a.cache),a.out,a.spray,a.linkage,a.start,a.stop,a.fixture)
