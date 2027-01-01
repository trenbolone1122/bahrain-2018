"""Apply the directly measured OVRTX emission-unit conversion. No artistic gain."""
import os,json,shutil
from pathlib import Path
from pxr import Usd, UsdGeom, UsdShade, Sdf, Gf
job=Path(os.environ['BH_JOB']);out=job/'return'
load=lambda p:json.loads(p.read_text())
prev=job.parent/load(job/'options.json')['base']
test=job.parent/'valuesunit01'
for p in [test,prev]:assert load(p/'result.json')['ok']
scale=load(test/'return/units.json')['values']
unit=scale[0][0]
assert unit>0 and abs(scale[1][0]*1000/unit-1)<.001
assert scale[0]==[unit,.5*unit,.25*unit]
st=Usd.Stage.CreateNew(str(job/'emission.usda'))
layer=st.GetRootLayer()
layer.subLayerPaths=[os.path.relpath(prev/'values.usdc',job)]
st.SetDefaultPrim(st.GetPrimAtPath('/World'))
UsdGeom.SetStageMetersPerUnit(st,1.)
UsdGeom.SetStageUpAxis(st,'Z')
st.SetTimeCodesPerSecond(50);st.SetFramesPerSecond(50)
st.SetStartTimeCode(0);st.SetEndTimeCode(1060)
assert not st.GetCompositionErrors()
summary={}
for key,compensate in [('/World/OriginalContact',1.),('/World/Track/Display/PanelLooks',1024.),
                       ('/World/Track/Signage/Looks',1.)]:
    root=st.GetPrimAtPath(key)
    assert root,key
    total=0;peak=0.
    for p in Usd.PrimRange(root):
        if not p.IsA(UsdShade.Shader):continue
        a=p.GetAttribute('inputs:emissiveColor')
        if not a or a.Get() is None or max(a.Get())<=0: continue
        assert not a.GetNumTimeSamples() and not a.HasAuthoredConnections()
        orig=a.Get()*compensate
        peak=max(peak,max(orig))
        assert a.Set(orig/unit)
        assert max(abs(k) for k in a.Get()*unit-orig)<.001*max(1,max(orig))
        total+=1
    summary[key]=dict(total=total,peak_source=peak)
print('Emission units',unit,summary,flush=True)
assert abs(summary['/World/OriginalContact']['peak_source']-420)<.01
assert not st.GetPrimAtPath('/World/Bounce')
assert UsdGeom.Camera.Get(st,'/World/ShotCam').GetFStopAttr().Get()==4
assert not st.GetCompositionErrors() and layer.Save()
for file in ['inputs.json','paving.json']:
    if (prev/'return'/file).is_file():shutil.copyfile(prev/'return'/file,out/file)
probe=load(prev/'return/probe.json')
probe[0]['path']='emission.usda'
(out/'probe.json').write_text(json.dumps(probe))
(out/'conversion.json').write_text(json.dumps(dict(unit=unit,patches=scale,materials=summary)))
