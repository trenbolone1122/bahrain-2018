"""Independent live-shot contact inserts; original cars, lights and particles inherited."""
from pathlib import Path
import csv,os,json,hashlib
import numpy as np
from pxr import Usd, UsdGeom, Gf
from onboard import generate,glow,block,ROOT

job=Path(os.environ['BH_JOB'])
out=job/'return'
read=lambda p:json.loads(p.read_text())
opts=read(job/'options.json')
base=job.parent/opts.get('source','ogstraightvalues05')
assert base.name in ('ogstraightvalues05','ogstraightvalues06','ogstraightvalues07')
assert read(base/'result.json')['ok']
probe=read(base/'return/probe.json')[opts.get('variant',0)]
assert probe['weather']=='dry' and probe.get('method')!='Geometric'
frames=opts['frames']
assert frames==sorted(set(frames)) and set(frames)<=set(probe['frames'])
with (ROOT/'setup/targets/cameras.csv').open() as stream:
    clock=list(csv.DictReader(stream))
times=[float(r['time']) for r in clock]
shutters=[float(r['shutter']) for r in clock]
unit=read(job.parent/'valuesunit01/return/units.json')['values'][0][0]
assert abs(unit-1133)<.001
# car, contact window, peak thousands/s, side, height, peak phase,
# road fraction, lateral spread, cooling time. No new flash on 20/31/44.
contacts=[
    (27,389.40,400.70,7.8,.32,.91,.56,.075,.57,.96),
    (27,394.20,403.30,6.9,.05,1.03,.56,.06,.66,.89),
    (27,395.05,403.05,15.0,.08,.18,.45,.96,.23,.20),
    (10,395.15,401.75,9.5,-.18,.17,.57,.98,.26,.18),
    (10,397.10,403.75,7.0,.20,.21,.43,.98,.29,.16),
    (10,399.65,405.45,1.3,-.11,.83,.57,.05,.53,.9),
]
if opts.get('front_contact'):
    # Delay and cool the secondary fountain separately from the underside.
    # The earlier low=.98 contacts almost exclusively produced bouncing
    # debris behind the car. Use the original short-lived hot chip class,
    # with little lift and rapid cooling, during the three bright skips.
    contacts[:2]=[
        (27,389.40,400.70,4.7,.32,.86,.56,.075,.57,.94),
        (27,394.20,403.30,3.9,.05,.95,.56,.06,.66,.89),
    ]
    contacts.extend([
        (27,394.7,400.7,35.,.14,.055,.60,.02,.16,.10),
        (27,397.5,403.0,37.,-.11,.05,.40,.01,.19,.08),
        (10,396.1,399.1,23.,-.25,.06,.52,.03,.19,.08),
        (10,397.9,401.1,42.,-.08,.05,.61,.01,.18,.09),
        (10,398.5,402.2,37.,.28,.05,.39,.01,.19,.09),
    ])
dst=job/'contact.usdc'
st=Usd.Stage.CreateNew(str(dst))
layer=st.GetRootLayer()
layer.subLayerPaths=[os.path.relpath(base/probe['path'],job)]
st.SetDefaultPrim(st.GetPrimAtPath('/World'))
st.SetTimeCodesPerSecond(50);st.SetFramesPerSecond(50)
st.SetStartTimeCode(0);st.SetEndTimeCode(1060)
UsdGeom.SetStageMetersPerUnit(st,1.);UsdGeom.SetStageUpAxis(st,'Z')
assert UsdGeom.Camera.Get(st,'/World/ShotCam').GetFStopAttr().Get()==4
assert st.GetPrimAtPath('/World/OriginalContact/F0400') and not st.GetPrimAtPath('/World/Bounce')
parent='/World/SupplementalContact'
UsdGeom.Xform.Define(st,parent)
rec={}
for n,light,tris in generate(st,job.parent/'physfit02/race.npz',times,frames,shutters,contact_table=contacts):
    branch=parent+'/F%04d'%n
    rec[n]=dict(triangles=len(tris),bands=len(light),shutter=shutters[n],sha256=hashlib.sha256(tris.tobytes()).hexdigest())
    if not len(tris):continue
    assert len(light)==18 and abs(light.max()-420)<.01
    UsdGeom.Xform.Define(st,branch)
    inks=[glow(st,i,e,1/unit,branch) for i,e in enumerate(light)]
    for mat in inks:
        sh=mat.GetPrim().GetChild('Surface')
        sh.GetAttribute('inputs:roughness').Set(.6)
        sh.GetAttribute('inputs:diffuseColor').Set(Gf.Vec3f(.02))
    block(st,n,[(n,tris)],inks,branch)
    print('SUPPLEMENT',n,len(tris),flush=True)
assert rec[400]['triangles'] and not st.GetCompositionErrors() and layer.Save()
del layer,st
st=Usd.Stage.Open(str(dst))
assert not st.GetCompositionErrors() and not st.GetPrimAtPath('/World/Spray')
for n in frames:
    if not rec[n]['triangles']:continue
    prim=st.GetPrimAtPath(parent+'/F%04d'%n)
    meshes=[UsdGeom.Mesh(p) for p in Usd.PrimRange(prim) if p.IsA(UsdGeom.Mesh)]
    assert sum(len(m.GetFaceVertexCountsAttr().Get()) for m in meshes)==rec[n]['triangles']
    for mesh in meshes:
        assert all(mesh.GetVisibilityAttr().Get(n+e)=='inherited' for e in (-25*shutters[n],25*shutters[n]))
        assert all(mesh.GetVisibilityAttr().Get(n+e)=='invisible' for e in (-.6,.6))
(out/'probe.json').write_text(json.dumps([dict(probe,path=dst.name,frames=frames)]))
(out/'contact.json').write_text(json.dumps(dict(extra=contacts,source=base.name,unit=unit,frames=rec),indent=2))
