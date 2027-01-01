"""Fit the original driver's mounting offset to the live exterior field only."""
import json, os, shutil
from pathlib import Path
import numpy as np
from pxr import Usd, UsdGeom, Gf

job=Path(os.environ['BH_JOB'])
out=job/'return'
prior=job.parent/'ogstraightvalues03'
fit=job.parent/'cabinfit03'
read=lambda p:json.loads(p.read_text())
assert all(read(x/'result.json')['ok'] for x in (fit,prior))
ref=read(fit/'return/cabin.json')
shift=ref['shift_m']
assert ref['checked'] and shift==float(os.environ['WHEEL_Z']) and shift==-.14
assert abs(ref['pivot_m'][2]-.557)<1.e-6
probe=read(prior/'return/probe.json')
assert len(probe)==1 and not probe[0].get('camera') and probe[0]['weather']=='dry'
src=prior/probe[0]['path']
dst=job/'track-seat.usda'
st=Usd.Stage.CreateNew(str(dst))
layer=st.GetRootLayer()
layer.subLayerPaths=[os.path.relpath(src,job)]
st.SetDefaultPrim(st.GetPrimAtPath('/World'))
UsdGeom.SetStageMetersPerUnit(st,1.)
UsdGeom.SetStageUpAxis(st,'Z')
st.SetTimeCodesPerSecond(50);st.SetFramesPerSecond(50)
st.SetStartTimeCode(0);st.SetEndTimeCode(1060)
assert not st.GetCompositionErrors()
assert not st.GetPrimAtPath('/World/Cars/W09_44/ReplayCam')
cars=[str(c.GetPath()) for group in ('Cars','Traffic') for c in st.GetPrimAtPath('/World/'+group).GetChildren()]
assert len(cars)==14
parts=('Steering','Column','SleeveL','SleeveR','HarnessAndSuit','Helmet')
before={}
for root in cars:
    cab=root+'/Cockpit/'
    for tag in ('Steering/GloveL','Steering/GloveR','Helmet/Shell','Helmet/Visor','Halo'):
        assert st.GetPrimAtPath(cab+tag),cab+tag
    for tag in parts:
        path=cab+tag
        p=st.GetPrimAtPath(path)
        assert p and not p.IsInstanceProxy(),path
        if not UsdGeom.Xformable(p):
            assert p.GetTypeName() in ('','Scope'),(path,p.GetTypeName())
            p.SetTypeName('Xform')
        x=UsdGeom.Xformable(p)
        ops=x.GetOrderedXformOps()
        assert not x.GetResetXformStack()
        keys=list(x.GetTimeSamples())
        tests=sorted(set([0.,230.,392.,404.,590.,844.,1060.]+keys))
        old=np.array([np.array(x.GetLocalTransformation(t)) for t in tests])
        if tag=='Steering':
            assert np.max(abs(old[:,3,2]-.697))<1.e-6,(path,old[0,3,:])
        # Prefix the source mount in *car* space. Do not translate in wheel
        # coordinates, change the rotation curves, or hide any driver mesh.
        op=x.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble,'productionSeat')
        assert op.Set(Gf.Vec3d(0,0,shift)) and x.SetXformOpOrder([op]+ops)
        old[:,3,2]+=shift
        before[path]=(tests,old)
    print('Mounted',root,shift,flush=True)
assert layer.Save()
st=Usd.Stage.Open(str(dst))
assert not st.GetCompositionErrors()
worst=0.
for path,(tests,matrices) in before.items():
    x=UsdGeom.Xformable(st.GetPrimAtPath(path))
    new=np.array([np.array(x.GetLocalTransformation(t)) for t in tests])
    err=float(np.max(abs(new-matrices)))
    assert err<1.e-7,(path,err)
    worst=max(worst,err)
    if path.endswith('/Steering'):
        assert np.max(abs(new[:,3,:3]-ref['pivot_m']))<1.e-6
text=layer.ExportToString()
assert all(k not in text for k in ('visibility','def Mesh','inputs:','ShotCam','ReplayCam','Halo','/World/Track'))
assert not st.GetPrimAtPath('/World/Cars/W09_44/ReplayCam')
for fn in ('inputs.json','paving.json','conversion.json'):
    shutil.copyfile(prior/'return'/fn,out/fn)
probe[0]['path']=dst.name
(out/'probe.json').write_text(json.dumps(probe))
info=dict(source=prior.name,fit=fit.name,shift_m=shift,mount_m=ref['pivot_m'],cars=cars,
          parts=parts,matrices=sum(len(t) for t,_ in before.values()),max_error=worst)
(out/'exterior-seat.json').write_text(json.dumps(info,indent=2))
print('Seat fit verified',info,flush=True)
