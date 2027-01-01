"""Trackside camera only. Test the source paint settings on the existing scene."""
import json, os, sys, hashlib
from pathlib import Path
from collections import Counter
from pxr import Usd, UsdGeom, UsdShade, Sdf
from look import _linear, _same, MAPS, PAINT, PROFILES

job=Path(os.environ['BH_JOB'])
out=job/'return'
base=job.parent/'ogstraightprod01'
assert json.loads((base/'result.json').read_text())['ok']
original=base/'dry.usdc'
source=Path('/src/apex/shading.cuh').read_bytes()
assert hashlib.sha256(source).hexdigest()=='5ce5b272f80789099848ae63727f0604e5cc56dbacebd9725d5715e430aa7b69'
assert b'q.rc = 0.03f;' in source.split(b'case PAINT_: {')[1].split(b'} break;')[0]
profiles=['source','polish']
frames=[387,392,404]
report={}
probes=[]
for profile in profiles:
    dest=job/(profile+'.usda')
    st=Usd.Stage.CreateNew(str(dest))
    layer=st.GetRootLayer()
    layer.subLayerPaths=['../ogstraightprod01/dry.usdc']
    st.SetDefaultPrim(st.GetPrimAtPath('/World'))
    st.SetFramesPerSecond(50);st.SetTimeCodesPerSecond(50)
    st.SetStartTimeCode(0);st.SetEndTimeCode(1060)
    UsdGeom.SetStageUpAxis(st,'Z');UsdGeom.SetStageMetersPerUnit(st,1.)
    assert not st.GetCompositionErrors() and UsdGeom.Camera.Get(st,'/World/ShotCam')
    assert not st.GetPrimAtPath('/World/Cars/W09_44/ReplayCam')
    assert st.GetPrimAtPath('/World/OriginalContact/F0392')
    before=st.GetLayerStack()
    changes=[]
    totals={}
    silver_maps=[]
    for group in ('/World/Cars','/World/Traffic'):
        for car in st.GetPrimAtPath(group).GetChildren():
            ident=car.GetName()
            # Derive the list from actual exterior mesh bindings. Do not
            # treat helmet inserts or lettering as metallic body paint.
            use=set()
            block=set()
            for prim in Usd.PrimRange(car):
                if not prim.IsA(UsdGeom.Mesh):continue
                path=str(prim.GetPath())
                refs=prim.GetRelationship('material:binding').GetTargets()
                if not refs:continue
                if '/Cockpit/' in path or '/Corners/' in path:
                    block.update(refs)
                else:
                    use.update(refs)
            count=Counter()
            for path in sorted(use):
                mat=st.GetPrimAtPath(path)
                if not mat or mat.GetCustomDataByKey('bridge:finish')!='PAINT':continue
                shader=mat.GetChild('Surface')
                assert shader.GetAttribute('info:id').Get()=='UsdPreviewSurface'
                if not str(path).startswith(str(car.GetPath())+'/'):raise ValueError('Unscoped paint')
                a=lambda k:shader.GetAttribute('inputs:'+k)
                def set_value(name,value):
                    attr=a(name); old=attr.Get()
                    assert old is not None and not attr.HasAuthoredConnections() and not attr.GetNumTimeSamples()
                    if isinstance(value,float):
                        if abs(old-value)<1.e-6:return
                        prev,next_=float(old),value
                    else:
                        if _same(old,value):return
                        prev,next_=list(old),list(value)
                    assert attr.Set(value)
                    changes.append([str(attr.GetPath()),prev,next_])
                    count[name]+=1
                coat=a('clearcoat').Get()
                metal=a('metallic').Get()
                rough=a('roughness').Get()
                color=a('diffuseColor')
                if coat<.65:continue
                if color.HasAuthoredConnections():
                    tex=mat.GetChild('Albedo')
                    if not tex or ident!='W09_44':continue
                    filename=Path(tex.GetAttribute('inputs:file').Get().path).name
                    if filename not in MAPS:continue
                    # Revert the prior shot-level silver reduction. Keep
                    # the original unresolved-flake broadening of the base.
                    metal=.92
                    set_value('metallic',metal)
                    assert abs(a('metallic').Get()-metal)<1e-6
                    silver_maps.append(filename)
                else:
                    c=color.Get()
                    # Reuse the source livery values already recorded by look.py.
                    for key,hex0,hex1 in PAINT.get(ident,[]):
                        if _same(c,_linear(PROFILES['relit'].get(key,hex1))) or _same(c,_linear(hex1)):
                            set_value('diffuseColor',_linear(hex0))
                    if max(c)<.025:continue
                # The old shader fixes the top interface at .03. Never
                # turn dielectric yellow, orange, red or white into chrome.
                set_value('clearcoatRoughness',.03)
                if profile=='polish' and coat>=.8 and rough<=.36:
                    set_value('roughness',max(.15,rough*.70))
                    if .045<metal<.7:
                        set_value('metallic',min(.65,metal+.12))
                if path in block:count['shared_exterior_pigment']+=1
            totals[ident]=dict(count)
    assert len(totals)==14 and totals['Car_10'] and totals['Car_20'],totals
    assert sorted(silver_maps)==sorted(MAPS),silver_maps
    assert totals['RS18_27'].get('diffuseColor',0)>0,totals
    assert not st.GetCompositionErrors() and layer.Save()
    assert all(('inputs:' in p and '/Looks/' in p and '/Track/' not in p and '/Camera' not in p) for p,_,_ in changes)
    report[profile]=dict(totals=totals,edits=changes,silver_maps=silver_maps)
    probes.append(dict(path=dest.name,weather='dry',frames=frames))
    print(profile, len(changes),'overrides',totals['Car_10'],totals['Car_20'],flush=True)
    del st,layer
(out/'coats.json').write_text(json.dumps(report,indent=2))
(out/'probe.json').write_text(json.dumps(probes))
