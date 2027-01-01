"""Reuse the production road shader on a metric USD texture chart."""
import ctypes as ct, subprocess as sp, os, csv, json, hashlib, sys
from pathlib import Path
from PIL import Image
from pxr import Usd, UsdGeom, UsdShade, Gf, Sdf, Vt
import numpy as np
here=Path(__file__).resolve().parent
sys.path.insert(0,'/src/setup/bridge')
from bridge import _sampler

def attach(st,job):
    p=job/'road.so'
    sp.run(['g++','-std=c++17','-O3','-pipe','-fopenmp','-ffp-contract=off','-shared','-fPIC','-I/src/apex',here/'lock_pavement.cpp','-o',p],check=True)
    so=ct.CDLL(str(p))
    so.bake.argtypes=[ct.c_void_p,ct.c_int,ct.c_int,ct.c_int,ct.c_float,ct.c_void_p]
    so.bake.restype=None
    road=Path('/work/replay/r01/track/textures/road.png')
    a=np.asarray(Image.open(road).convert('RGB'),dtype='f4')/255.
    assert a.shape==(4096,4096,3)
    linear=np.ascontiguousarray(np.where(a<.04045,a/12.92,((a+.055)/1.055)**2.4),'f4')
    with open('/src/setup/targets/cameras.csv') as f:r=list(csv.DictReader(f))
    footprint=float(r[392]['focus'])/float(r[392]['focal_px'])
    w,h=16384,4096
    data=np.empty((h,w,8),'u1')
    print('Evaluating locked ASPHALT_ shader',w,h,footprint,flush=True)
    so.bake(linear.ctypes.data,4096,w,h,footprint,data.ctypes.data)
    files={}
    for name,buf in [('Color',data[:,:,:3]),('Normal',data[:,:,4:7]),('Gloss',data[:,:,[3,7,7]])]:
        file=job/('Asphalt'+name+'.png')
        Image.fromarray(buf).save(file,compress_level=1)
        files[name]=hashlib.sha256(file.read_bytes()).hexdigest()
    print('Textures ready',files,flush=True)
    count=meshes=0
    for section in ('Circuit','Pavement','Pits'):
        parent='/World/Track/'+section
        materials=set()
        for m in st.GetPrimAtPath(parent+'/Looks').GetChildren():
            if m.GetCustomDataByKey('bridge:finish')!='ASPHALT':continue
            path=m.GetPath()
            alb=m.GetChild('Albedo')
            if not alb or Path(alb.GetAttribute('inputs:file').Get().path).name!='road.png': continue
            surf=UsdShade.Shader(m.GetChild('Surface'))
            orig=surf.GetInput('roughness').Get()
            scale=tuple(alb.GetAttribute('inputs:scale').Get())
            uv=UsdShade.Shader.Define(st,path.AppendChild('SourcePosition'))
            uv.CreateIdAttr('UsdPrimvarReader_float2')
            uv.CreateInput('varname',Sdf.ValueTypeNames.Token).Set('lockST')
            stin=uv.CreateOutput('result',Sdf.ValueTypeNames.Float2)
            def tex(name,sc,bias=None):
                return _sampler(st,path.AppendChild('Lock'+name),stin,'./Asphalt'+name+'.png',sc,name!='Color',bias)
            surf.GetInput('diffuseColor').ConnectToSource(tex('Color',scale))
            surf.GetInput('normal').ConnectToSource(tex('Normal',(2,2,2,1),(-1,-1,-1,0)))
            tex('Gloss',(1,1,1,1),(orig-.90,0,0,0))
            rough=UsdShade.Shader.Get(st,path.AppendChild('LockGloss'))
            surf.GetInput('roughness').ConnectToSource(rough.CreateOutput('r',Sdf.ValueTypeNames.Float))
            materials.add(path)
            count+=1
        for m in Usd.PrimRange(st.GetPrimAtPath(parent+'/Geometry')):
            if not m.IsA(UsdGeom.Mesh):continue
            targets=m.GetRelationship('material:binding').GetTargets()
            if not targets or targets[0] not in materials:continue
            xy=np.array(UsdGeom.Mesh(m).GetPointsAttr().Get(),dtype='f4')[:,:2].copy()
            xy[:,0]=(xy[:,0]+128)/896;xy[:,1]=(xy[:,1]+16)/32
            pv=UsdGeom.PrimvarsAPI(m).CreatePrimvar('lockST',Sdf.ValueTypeNames.TexCoord2fArray,UsdGeom.Tokens.vertex)
            pv.Set(Vt.Vec2fArray.FromNumpy(xy));meshes+=1
    print('LOCKED ASPHALT binding',count,meshes,flush=True)
    assert meshes>=count>100
    (job/'return/paving.json').write_text(json.dumps(dict(width=w,height=h,footprint=footprint,source=[4096,4096],
        original='sh::prepare ASPHALT_',files=files,materials=count,meshes=meshes)))
