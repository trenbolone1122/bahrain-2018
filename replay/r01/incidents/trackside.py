"""USD transport for the original director's trackside sparks() call."""
import csv,hashlib,json,os
from pathlib import Path
import numpy as np
from pxr import Usd,UsdGeom
from onboard import generate,glow,block,ROOT

job=Path(os.environ['BH_JOB'])
out=job/'return'
base=job.parent/'roadwear01'
assert json.loads((base/'result.json').read_text())['ok']
opt=json.loads((job/'options.json').read_text())
frames=opt['frames']
assert frames==sorted(set(frames)) and 0<=frames[0]<=frames[-1]<=1060
source=(ROOT/'apex/bh_sparks.cpp').read_bytes()
digest=hashlib.sha256(source).hexdigest()
og='f82c1211510db7341a8f963e9c05f39c1f15434b73ad6b4d77485f75f99cfb0a'
if digest!=og:
    # The only allowed difference is the previously checked extra contact
    # in the timing table. Every line of the actual effect must still match.
    begin=source.index(b"    // #31's first short skid.")
    end=source.index(b'\n};',begin)+1
    assert hashlib.sha256(source[:begin]+source[end:]).hexdigest()==og
    assert b'228.54f,230.24f' in source[begin:end]
with (ROOT/'setup/targets/cameras.csv').open() as file:
    clock=list(csv.DictReader(file))
times=[float(r['time']) for r in clock]
shutters=[float(r['shutter']) for r in clock]
dst=job/'dry.usdc'
st=Usd.Stage.CreateNew(str(dst))
st.GetRootLayer().subLayerPaths=['../roadwear01/dry.usda']
st.SetDefaultPrim(st.GetPrimAtPath('/World'))
st.SetStartTimeCode(0.);st.SetEndTimeCode(1060.)
st.SetFramesPerSecond(50.);st.SetTimeCodesPerSecond(50.)
UsdGeom.SetStageUpAxis(st,'Z');UsdGeom.SetStageMetersPerUnit(st,1.)
for sub in ['Skids','Traffic','Lockup31FL','SmokeLite','Looks/Smoke']:
    path='/World/Incidents/'+sub
    if st.GetPrimAtPath(path): st.OverridePrim(path).SetActive(False)
parent='/World/OriginalContact'
UsdGeom.Xform.Define(st,parent)
gain=opt['gain']
assert 0<gain<=1
summary={}
for n,light,tris in generate(st,job.parent/'physfit02/race.npz',times,frames,shutters):
    # World space, one physical shutter, all bands and all original triangles.
    # These are sampled frames, not slots interpolated across cuts.
    branch=parent+'/F%04d'%n
    if len(tris):
        UsdGeom.Xform.Define(st,branch)
        inks=[glow(st,i,e,gain,branch) for i,e in enumerate(light)]
        block(st,n,[(n,tris)],inks,branch)
    summary[n]=dict(triangles=len(tris),bands=len(light),shutter=shutters[n],
                    xyz_sha256=hashlib.sha256(tris.tobytes()).hexdigest())
assert not st.GetCompositionErrors() and st.GetRootLayer().Save()
del st
st=Usd.Stage.Open(str(dst))
assert not st.GetCompositionErrors() and not st.GetPrimAtPath('/World/Spray')
assert not st.GetPrimAtPath('/World/Incidents/Skids').IsActive()
for n,item in summary.items():
    p=st.GetPrimAtPath(parent+'/F%04d'%n)
    if not p: assert item['triangles']==0; continue
    meshes=[UsdGeom.Mesh(k) for k in Usd.PrimRange(p) if k.IsA(UsdGeom.Mesh)]
    assert sum(len(m.GetFaceVertexCountsAttr().Get()) for m in meshes)==item['triangles']
    for mesh in meshes:
        for edge in (-25*shutters[n],25*shutters[n]):
            assert mesh.GetVisibilityAttr().Get(n+edge)=='inherited'
            assert np.isfinite(np.asarray(mesh.GetPointsAttr().Get(n+edge))).all()
if 230 in frames and digest!=og:assert summary[230]['triangles']>0
(out/'probe.json').write_text(json.dumps([dict(path=dst.name,weather='dry',frames=frames)]))
(out/'audit.json').write_text(json.dumps(dict(source=digest,original_implementation=og,
    extra_contact=digest!=og,frames=summary),indent=2))
print('Original trackside triangle totals:',{k:v['triangles'] for k,v in summary.items()},flush=True)
