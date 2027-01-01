"""Isolate the primary-camera term of the original one-sided luminaires.

Keep the production USD immutable. The main pass owns every lighting path
from the lamp to the ground or the car. This pass carries only the source
seen through the lens, with the complete scene present for occlusion.
"""
from pathlib import Path
import hashlib, json, os
import numpy as np
from pxr import Usd, UsdLux, UsdShade, UsdGeom, Sdf, Gf

job = Path(os.environ['BH_JOB'])
jobs = job.parent
out = job/'return'
load = lambda p: json.loads(p.read_text())
unit = load(jobs/'ogstraightvalues03/return/conversion.json')['unit']
assert unit == load(jobs/'valuesunit01/return/units.json')['values'][0][0]
assert unit > 0
source = Path('/src/apex/shading.cuh').read_bytes()
assert hashlib.sha256(source).hexdigest() == '5ce5b272f80789099848ae63727f0604e5cc56dbacebd9725d5715e430aa7b69'
assert b'if(!camera&&h.light>=0)wt*=beam' in source
T = Sdf.ValueTypeNames

def make(ride):
    name = 'raceonboard01' if ride else 'ogstraightvaluesmaster03'
    base = jobs/name
    assert load(base/'result.json')['ok']
    meta = load(base/'return/probe.json')[0]
    assert meta['weather']=='dry'
    cam = meta.get('camera','/World/ShotCam')
    layer = job/('ride.usdc' if ride else 'live.usdc')
    st = Usd.Stage.CreateNew(str(layer))
    root = st.GetRootLayer()
    root.subLayerPaths = [os.path.relpath(base/meta['path'],job)]
    world = st.GetPrimAtPath('/World')
    st.SetDefaultPrim(world)
    UsdGeom.SetStageMetersPerUnit(st,1.)
    UsdGeom.SetStageUpAxis(st,'Z')
    st.SetTimeCodesPerSecond(50)
    st.SetFramesPerSecond(50)
    st.SetStartTimeCode(0)
    st.SetEndTimeCode(meta['frames'][-1])
    camera = UsdGeom.Camera.Get(st,cam)
    assert camera and not st.GetCompositionErrors()
    if ride:
        camera.GetHorizontalApertureAttr().Set(.1344)
        camera.GetVerticalApertureAttr().Set(.0756)
    else:
        assert camera.GetFStopAttr().Get()==4
    def ink(key, energy):
        path = '/PrimaryMaterials/'+key
        mat = UsdShade.Material.Define(st,path)
        sh = UsdShade.Shader.Define(st,path+'/Surface')
        sh.CreateIdAttr('UsdPreviewSurface')
        sh.CreateInput('diffuseColor',T.Color3f).Set(Gf.Vec3f(0))
        sh.CreateInput('emissiveColor',T.Color3f).Set(energy/unit)
        sh.CreateInput('ior',T.Float).Set(1.)
        sh.CreateInput('roughness',T.Float).Set(1.)
        sh.CreateInput('metallic',T.Float).Set(0.)
        sh.CreateInput('opacity',T.Float).Set(1.)
        sh.CreateInput('useSpecularWorkflow',T.Int).Set(1)
        sh.CreateInput('specularColor',T.Color3f).Set(Gf.Vec3f(0))
        mat.CreateSurfaceOutput().ConnectToSource(sh.CreateOutput('surface',T.Token))
        return mat
    black = ink('Holdout',Gf.Vec3f(0))
    records=[]
    p0 = '/World/Track/'
    targets = {'Floodlights':1075,'StandLamps':415,'Pits':329}
    # Gather source geometry and its original material BEFORE a stronger
    # binding makes the full scene a holdout for camera rays.
    for section, expected in targets.items():
        geo = st.GetPrimAtPath(p0+section+'/Geometry')
        assert geo, section
        n=0
        for prim in geo.GetChildren():
            if not prim.GetCustomDataByKey('bridge:emitterProxy'):continue
            m = UsdGeom.Mesh(prim)
            assert m and m.ComputeVisibility()==UsdGeom.Tokens.invisible
            assert UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(0)==Gf.Matrix4d(1)
            material = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()[0]
            col = material.GetPrim().GetChild('Surface').GetAttribute('inputs:emissiveColor').Get()
            assert min(col)>=0 and max(col)>0
            counts = m.GetFaceVertexCountsAttr().Get()
            assert all(x==3 for x in counts) and len(counts)%2==0
            n+=len(counts)//2
            records.append((section,prim.GetPath(),col,len(counts)//2))
        assert n==expected,(section,n,expected)
        print('Source emitter pairs',section,n,flush=True)
    UsdShade.MaterialBindingAPI.Apply(world).Bind(black,UsdShade.Tokens.strongerThanDescendants)
    # These are not new lights. No analytical light contributes a second
    # time, and the sky and all non-emitter surfaces are black.
    lights = [p.GetPath() for p in st.Traverse() if p.HasAPI(UsdLux.LightAPI) or p.IsA(UsdLux.RectLight) or p.IsA(UsdLux.DomeLight)]
    assert len(lights)>=1820,len(lights)
    for path in lights:st.OverridePrim(path).SetActive(False)
    dst = '/LampPrimary'
    UsdGeom.Scope.Define(st,dst)
    copies=[]
    for i,(section,path,col,count) in enumerate(records):
        mesh=UsdGeom.Mesh.Define(st,dst+'/Bank%03d'%i)
        original=UsdGeom.Mesh.Get(st,path)
        for key in ('points','faceVertexCounts','faceVertexIndices','normals','extent','orientation','subdivisionScheme'):
            a=original.GetPrim().GetAttribute(key)
            if a and a.Get() is not None:
                mesh.GetPrim().CreateAttribute(key,a.GetTypeName(),custom=False).Set(a.Get())
        mesh.SetNormalsInterpolation(original.GetNormalsInterpolation())
        mesh.GetDoubleSidedAttr().Set(False)
        mat=ink('Front%03d'%i,col)
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
        xyz=np.asarray(original.GetPointsAttr().Get())
        assert np.array_equal(xyz,np.asarray(mesh.GetPointsAttr().Get()))
        copies.append(dict(source=str(path),path=str(mesh.GetPath()),count=count,emission=list(col),
                           points_sha256=hashlib.sha256(xyz.tobytes()).hexdigest()))
    assert root.Save() and not st.GetCompositionErrors()
    check=Usd.Stage.Open(str(layer))
    assert not check.GetCompositionErrors()
    assert not any(p.IsA(UsdLux.RectLight) or p.IsA(UsdLux.DomeLight) for p in check.Traverse())
    assert len(check.GetPrimAtPath(dst).GetChildren())==len(copies)
    for it in copies:
        face=UsdGeom.Mesh.Get(check,it['path'])
        assert face.ComputeVisibility()!='invisible' and not face.GetDoubleSidedAttr().Get()
        emitted=UsdShade.MaterialBindingAPI(face.GetPrim()).ComputeBoundMaterial()[0].GetPrim().GetChild('Surface').GetAttribute('inputs:emissiveColor').Get()
        assert np.allclose(np.array(emitted)*unit,it['emission'],rtol=2.e-6)
    return dict(base=name,layer=layer.name,camera=cam,original_heads=targets,unit=unit,
                removed_lights=len(lights),meshes=copies,sha256=hashlib.sha256(layer.read_bytes()).hexdigest())

data={'live':make(False)}
if load(job/'options.json').get('ride',False):
    data['ride']=make(True)
(out/'faces.json').write_text(json.dumps(data,indent=2))
print('Primary-camera layers verified',list(data),flush=True)
