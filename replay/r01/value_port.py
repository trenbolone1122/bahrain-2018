"""Straight port of the exterior inputs. Retain no trial lighting or paint layers."""
from pathlib import Path
import csv,hashlib,os,json,sys
from pxr import Usd,UsdGeom,UsdShade,Sdf,UsdLux,Gf
from collections import Counter
root=Path('/src')
job=Path(os.environ['BH_JOB'])
out=job/'return'
base=job.parent
replay=base.parent/'replay/r01'
opt=json.loads((job/'options.json').read_text())
frames=list(range(384,414))+list(range(578,610))
for name in ['motionstage01','ogstraightprod01','trackusd01','ads02']:
    assert json.loads((base/name/'result.json').read_text())['ok']
sha={f:hashlib.sha256((root/'apex'/f).read_bytes()).hexdigest() for f in
     ['shading.cuh','bh_camera.cpp','bh_director.cpp','bh_light.cpp']}
assert sha['shading.cuh']=='5ce5b272f80789099848ae63727f0604e5cc56dbacebd9725d5715e430aa7b69'
src=(root/'apex/shading.cuh').read_text()
assert '.065f+1.40f*q4*q4' in src and 'q.rc = 0.03f;' in src
assert 'q.lensRadius = m.v[6] / 1920 * .0096f / 8;' in (root/'apex/bh_camera.cpp').read_text()
assert 'opt.maxDepth=8;' in (root/'apex/bh_director.cpp').read_text()
dst=job/'values.usdc'
st=Usd.Stage.CreateNew(str(dst))
L=st.GetRootLayer()
L.subLayerPaths=['../motionstage01/scene/dry.usda']
st.SetDefaultPrim(st.GetPrimAtPath('/World'))
st.SetTimeCodesPerSecond(50);st.SetFramesPerSecond(50);st.SetStartTimeCode(0);st.SetEndTimeCode(1060)
UsdGeom.SetStageMetersPerUnit(st,1.);UsdGeom.SetStageUpAxis(st,'Z')
track=st.GetPrimAtPath('/World/Track')
assert track.GetReferences().SetReferences([Sdf.Reference('../../replay/r01/track/Sakhir.usda','/World/Track')])
display=st.GetPrimAtPath('/World/Track/Display')
assert display.GetReferences().AddReference('../../replay/r01/display/Panels.usdc','/World/Track/Display')
st.OverridePrim('/World/Track/Display/Geometry').CreateAttribute('visibility',Sdf.ValueTypeNames.Token,custom=False).Set('invisible')
for k in ('Pit','Edition'): assert st.GetPrimAtPath('/World/Track/Display/'+k)
assert not st.GetPrimAtPath('/World/Bounce')
assert track.GetVariantSet('weather').GetVariantSelection()=='dry'
for k in ['Lockup31FL','Looks/Smoke','Skids','Traffic','SmokeLite']:
    prim=st.GetPrimAtPath('/World/Incidents/'+k)
    if prim:prim.SetActive(False)
# Import only the original contact geometry. Its sublayer is deliberately not copied.
chips=Sdf.Layer.FindOrOpen(str(base/'ogstraightprod01/dry.usdc'))
gain=json.loads((base/'ogstraightprod01/options.json').read_text())['gain']
assert 0<gain<=1
path='/World/OriginalContact'
UsdGeom.Xform.Define(st,path)
for n in frames:
    branch=path+'/F%04d'%n
    if not chips.GetPrimAtPath(branch):continue
    assert Sdf.CopySpec(chips,branch,L,branch)
    for m in st.GetPrimAtPath(branch+'/Looks').GetChildren():
        shader=m.GetChild('Surface')
        a=shader.GetAttribute('inputs:emissiveColor')
        a.Set(a.Get()/float(gain))
        shader.GetAttribute('inputs:roughness').Set(.6)
        shader.GetAttribute('inputs:diffuseColor').Set(Gf.Vec3f(.02))
assert st.GetPrimAtPath(path+'/F0392')
print('Original spark levels, removed multiplier',gain,flush=True)
camera=UsdGeom.Camera.Get(st,'/World/ShotCam')
assert camera
camera.GetFStopAttr().Set(4.)
with (root/'setup/targets/cameras.csv').open() as stream: rows=list(csv.DictReader(stream))
for n in frames:
    r=rows[n]
    assert abs(camera.GetFocalLengthAttr().Get(n)*.1/8-float(r['lens_radius']))<1e-6
    assert abs(camera.GetFocusDistanceAttr().Get(n)-float(r['focus']))<.001
heads=[]
for p in st.GetPrimAtPath('/World/Track/Floodlights/Lights').GetChildren():
    if not p.IsA(UsdLux.RectLight): continue
    lamp=UsdLux.RectLight(p)
    focus=UsdLux.ShapingAPI(p).GetShapingFocusAttr().Get()
    assert focus==8.
    # The original law is .065 + 1.40 cos^8. USD stores the on-axis
    # peak, with the spill expressed by the corresponding normalized tint.
    assert abs(UsdLux.ShapingAPI(p).GetShapingFocusTintAttr().Get()[0]-.065/1.465)<1e-6
    a=lamp.GetIntensityAttr()
    original=a.Get()
    assert original>=699.99
    a.Set(original*(.065+1.40))
    heads.append([p.GetName(),original,a.Get(),focus])
assert len(heads)==1075
print('Original floodlights',len(heads),flush=True)
paint=Counter();silver=[];examples=[]
for group in ('/World/Cars','/World/Traffic'):
    for car in st.GetPrimAtPath(group).GetChildren():
        looks=car.GetChild('Looks')
        assert looks,car.GetPath()
        for m in looks.GetChildren():
            if m.GetCustomDataByKey('bridge:finish')!='PAINT':continue
            sh=m.GetChild('Surface')
            sh.GetAttribute('inputs:clearcoatRoughness').Set(.03)
            paint[car.GetName()]+=1
            if car.GetName()=='W09_44' and m.GetChild('Albedo'):
                tex=Path(m.GetChild('Albedo').GetAttribute('inputs:file').Get().path).name
                if tex in ['bh_cover_v1.png','bh_monocoque_v1.png','body_airbox_v3.png']:
                    silver.append([tex,sh.GetAttribute('inputs:metallic').Get()])
            if car.GetName() in ('MCL33_14','RS18_27'):
                examples.append([car.GetName(),list(sh.GetAttribute('inputs:diffuseColor').Get())])
print('Original paint records',dict(paint),silver,flush=True)
assert len(paint)==14 and len(silver)==3 and all(abs(v-.92)<1e-5 for _,v in silver)
assert not st.GetCompositionErrors(),st.GetCompositionErrors()[:2]
st.GetPrimAtPath('/World/Track/Night').GetAttribute('xformOpOrder').Set([])
if opt.get('paving'):
    from lock_pavement import attach
    attach(st,job)
assert L.Save()
bad=['/look01/','/roadwear01/','/boards01/','/ogstraightcoat','/wet.usd']
layers=[k.identifier for k in st.GetUsedLayers()]
assert not any(x in p for p in layers for x in bad)
assert not st.GetPrimAtPath('/World/Cars/W09_44/ReplayCam')
assert not st.GetPrimAtPath('/World/Spray')
data=dict(source=sha,removed_spark_gain=gain,heads=heads,paint=dict(paint),silver=silver,swatches=examples,
          focus=8,aperture=4,bounces=8,frames=frames,overlay=False,paving=bool(opt.get('paving')))
(out/'inputs.json').write_text(json.dumps(data))
(out/'probe.json').write_text(json.dumps([dict(path=dst.name,weather='dry',frames=frames)]))
print('Checked original scene',len(layers),'layers, 62 exterior frames',flush=True)
