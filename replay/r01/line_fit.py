"""Two dry paint binding tests over the field with the approved mount and helmet materials."""
import os,sys,subprocess as sp, json,ctypes as ct
from pathlib import Path
import numpy as np
from PIL import Image
from pxr import Usd, UsdGeom, UsdShade, Gf, Sdf, Vt
sys.path.insert(0,'/src/setup/bridge')
from bridge import _sampler
job=Path(os.environ['BH_JOB'])
out=job/'return'
prev=job.parent/'ogstraightvalues05'
read=lambda p:json.loads(p.read_text())
assert read(prev/'result.json')['ok']
source=read(prev/'return/probe.json')[0]
assert source['path']=='helmets.usdc'
foot=read(prev/'return/paving.json')['footprint']
fn=job/'enamel.so'
sp.run(['g++','-O3','-std=c++17','-ffp-contract=off','-fopenmp','-shared','-fPIC','-I/src/apex',
        str(Path(__file__).with_name('lock_pavement.cpp')),'-o',fn],check=True)
lib=ct.CDLL(str(fn))
lib.enamel.argtypes=[ct.c_int,ct.c_int,ct.c_float,ct.c_void_p]
lib.enamel.restype=None
w,h=8192,4096
data=np.empty((h,w,7),np.uint8)
lib.enamel(w,h,foot,data.ctypes.data)
for tag,arr in [('Color',data[:,:,:3]),('Grain',data[:,:,4:]),('Rough',data[:,:,[3,3,3]])]:
    Image.fromarray(arr).save(job/(tag+'.png'),compress_level=1)
print('ROADPAINT_ native chart',np.median(data[::16,::16],axis=(0,1)),flush=True)
results=[]
for variant in ['Enamel','NativeSpec','Plane','Matte']:
    dst=job/(variant+'.usda')
    st=Usd.Stage.CreateNew(str(dst))
    L=st.GetRootLayer()
    L.subLayerPaths=[os.path.relpath(prev/source['path'],job)]
    st.SetDefaultPrim(st.GetPrimAtPath('/World'))
    UsdGeom.SetStageMetersPerUnit(st,1.);UsdGeom.SetStageUpAxis(st,'Z')
    st.SetTimeCodesPerSecond(50);st.SetFramesPerSecond(50);st.SetStartTimeCode(0.);st.SetEndTimeCode(1060.)
    paint='/World/Track/Pavement'
    ids=[]
    for p in st.GetPrimAtPath(paint+'/Looks').GetChildren():
        if p.GetCustomDataByKey('bridge:finish')!='ROADPAINT':continue
        sh=UsdShade.Shader(p.GetChild('Surface'))
        color=sh.GetInput('diffuseColor')
        if not np.allclose(color.Get(),[.455,.452,.472],atol=1e-5):continue
        path=p.GetPath()
        print(variant,path,color.Get(),sh.GetInput('roughness').Get(),sh.GetInput('normal').GetAttr().GetConnections(),flush=True)
        ids.append(path)
        assert abs(sh.GetInput('roughness').Get()-.68)<1e-5 and not color.HasConnectedSource()
        if variant in ('Enamel','NativeSpec'):
            uv=UsdShade.Shader.Define(st,path.AppendChild('OriginalXY'))
            uv.CreateIdAttr('UsdPrimvarReader_float2')
            uv.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('paintST')
            stin=uv.CreateOutput('result',Sdf.ValueTypeNames.Float2)
            def tex(tag,scale=(1,1,1,1),bias=None):
                return _sampler(st,path.AppendChild('Original'+tag),stin,'./'+tag+'.png',scale,tag!='Color',bias)
            color.ConnectToSource(tex('Color'))
            sh.GetInput('normal').ConnectToSource(tex('Grain',(2,2,2,1),(-1,-1,-1,0)))
            tex('Rough')
            sh.GetInput('roughness').ConnectToSource(UsdShade.Shader.Get(st,path.AppendChild('OriginalRough')).CreateOutput('r',Sdf.ValueTypeNames.Float))
        else:
            sh.GetInput('normal').DisconnectSource()
            sh.GetInput('normal').Set(Gf.Vec3f(0,0,1))
        if variant in ('NativeSpec','Matte'):
            sh.CreateInput('useSpecularWorkflow',Sdf.ValueTypeNames.Int).Set(1)
            sh.CreateInput('specularColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(.04 if variant=='NativeSpec' else 0.))
    assert len(ids)==1,ids
    touched=[]
    for p in Usd.PrimRange(st.GetPrimAtPath(paint+'/Geometry')):
        if not p.IsA(UsdGeom.Mesh):continue
        if UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()[0].GetPath() not in ids:continue
        mesh=UsdGeom.Mesh(p)
        pts=np.asarray(mesh.GetPointsAttr().Get())
        if variant in ('Enamel','NativeSpec'):
            uv=((pts[:,:2]-[400,-18])/[272,28]).astype('f4')
            pv=UsdGeom.PrimvarsAPI(p).CreatePrimvar('paintST',Sdf.ValueTypeNames.TexCoord2fArray,UsdGeom.Tokens.vertex)
            pv.Set(Vt.Vec2fArray.FromNumpy(uv))
        touched.append(dict(mesh=str(p.GetPath()),low=pts.min(0).tolist(),high=pts.max(0).tolist(),n=len(pts)))
    assert touched and not st.GetCompositionErrors() and L.Save()
    print('STEM',variant,touched,flush=True)
    results.append(dict(source,path=dst.name,method=variant))
    del L,st
(out/'probe.json').write_text(json.dumps(results))
(out/'line.json').write_text(json.dumps(dict(meshes=touched,materials=list(map(str,ids)),source='sh::prepare ROADPAINT_',chart=[w,h])))
