"""Extend the approved 06 review to the dry edit, not a lighting re-author."""
import csv,os,json,hashlib
from pathlib import Path
from pxr import Usd,UsdGeom,UsdShade,UsdLux,Gf,Sdf
import numpy as np
from onboard import generate,block,glow,ROOT

job=Path(os.environ['BH_JOB'])
jobs=job.parent
out=job/'return'
read=lambda p:json.loads(p.read_text())
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
for name in ('ogstraightvalues09','ogstraightvalues07','ogstraightvalues05','ogstraightvalues03',
             'physfit02','linksrace01','motionstage01','ogstraightprod01','raceonboard01','raceonly01'):
    assert read(jobs/name/'result.json')['ok'],name
fit=read(jobs/'motionstage01/return/composition.json')
assert fit['newton']['passed'] and fit['frames']>=1061
for key,p in [('physics','physfit02/race.npz'),('links','linksrace01/race_links.npz')]:
    assert sha(jobs/p)==fit['sha256'][key]
assert read(jobs/'linksrace01/result.json')['race_links_sha256']==fit['sha256']['links']
proof=read(jobs/'ogstraightvalues09/return/contact.json')
assert proof['source']=='ogstraightvalues07' and len(proof['extra'])==6
assert read(jobs/'ogstraightvalues09/return/probe.json')[0]['method']=='Coating'
report=read(jobs/'ogstraightprod01/return/audit.json')
assert report['extra_contact'] and report['frames']['230']['triangles']>0
assert len(report['frames'])==1061
unit=proof['unit']
assert unit==read(jobs/'valuesunit01/return/units.json')['values'][0][0]
original=jobs/'ogstraightprod01'
gain=read(original/'options.json')['gain']
assert gain==read(jobs/'ogstraightvalues03/return/inputs.json')['removed_spark_gain']
dst=job/'master.usdc'
st=Usd.Stage.CreateNew(str(dst))
L=st.GetRootLayer()
L.subLayerPaths=['../ogstraightvalues09/contact.usdc']
st.SetDefaultPrim(st.GetPrimAtPath('/World'))
st.SetTimeCodesPerSecond(50);st.SetFramesPerSecond(50);st.SetStartTimeCode(0);st.SetEndTimeCode(1060)
UsdGeom.SetStageMetersPerUnit(st,1.);UsdGeom.SetStageUpAxis(st,'Z')
assert not st.GetCompositionErrors()
assert not st.GetPrimAtPath('/World/Bounce') and not st.GetPrimAtPath('/World/Spray')
assert st.GetPrimAtPath('/World/Track').GetVariantSet('weather').GetVariantSelection()=='dry'
assert len([p for p in st.GetPrimAtPath('/World/Track/Floodlights/Lights').GetChildren() if p.IsA(UsdLux.RectLight)])==1075
assert st.GetPrimAtPath('/World/SupplementalContact/F0400')
cam=UsdGeom.Camera.Get(st,'/World/ShotCam')
assert cam.GetFStopAttr().Get()==4
import sys
sys.path.insert(0,str(ROOT/'setup/targets'))
import camera_layer
original_clock=ROOT/'setup/targets/cameras.csv'
assert sha(original_clock)=='d2182a3644f3bf4a2f771862029b920d8a8169f3bcd29a05bc0c03d590b46c71'
with original_clock.open() as stream:clock=list(csv.DictReader(stream))
prior_clock=jobs/'motionstage01/return/lenses.csv'
assert sha(prior_clock)==fit['sha256']['cameras']
with prior_clock.open() as stream: old=list(csv.DictReader(stream))
for i in list(range(384,414))+list(range(578,610)):
    assert all(float(old[i][k])==float(clock[i][k]) for k in ('focus','shutter','focal_px','lens_radius'))
cam=camera_layer.write(st,original_clock)
camera_layer.verify(st,original_clock)
cam.GetFStopAttr().Set(4.)
st.SetEndTimeCode(1060)
frames=list(range(1061))
for n in frames:
    r=clock[n]
    assert abs(cam.GetFocalLengthAttr().Get(n)*.1/8-float(r['lens_radius']))<1e-6,(n,'lens')
    assert abs(cam.GetFocusDistanceAttr().Get(n)-float(r['focus']))<.001,(n,'focus')
print('Validated cameras, caches and lighting',flush=True)
layer=Sdf.Layer.FindOrOpen(str(original/'dry.usdc'))
assert Sdf.CreatePrimInLayer(L,Sdf.Path('/World/OriginalContact'))
assert L.GetPrimAtPath('/World/OriginalContact')
imported=[]
for n in frames:
    if not report['frames'][str(n)]['triangles']:continue
    key='/World/OriginalContact/F%04d'%n
    if st.GetPrimAtPath(key):continue
    assert layer.GetPrimAtPath(key)
    assert Sdf.CopySpec(layer,key,L,key)
    looks=st.GetPrimAtPath(key+'/Looks')
    assert len(looks.GetChildren())==18
    for mat in looks.GetChildren():
        sh=mat.GetChild('Surface')
        a=sh.GetAttribute('inputs:emissiveColor')
        a.Set((a.Get()/gain)/unit)
        sh.GetAttribute('inputs:roughness').Set(.6)
        sh.GetAttribute('inputs:diffuseColor').Set(Gf.Vec3f(.02))
    imported.append(n)
    if len(imported)%75==0:print('Imported contacts',len(imported),flush=True)
# Preserve the natural cooling tail through its last particle beyond the demo.
times=[float(r['time']) for r in clock]
shutters=[float(r['shutter']) for r in clock]
tail={}
for n,light,tris in generate(st,jobs/'physfit02/race.npz',times,list(range(400,466)),shutters,contact_table=proof['extra']):
    if n<=413:
        assert hashlib.sha256(tris.tobytes()).hexdigest()==proof['frames'][str(n)]['sha256']
        continue
    if not len(tris):continue
    branch='/World/SupplementalContact/F%04d'%n
    UsdGeom.Xform.Define(st,branch)
    inks=[glow(st,i,e,1/unit,branch) for i,e in enumerate(light)]
    for mat in inks:
        sh=mat.GetPrim().GetChild('Surface')
        sh.GetAttribute('inputs:roughness').Set(.6)
        sh.GetAttribute('inputs:diffuseColor').Set(Gf.Vec3f(.02))
    block(st,n,[(n,tris)],inks,branch)
    tail[n]=len(tris)
assert not st.GetCompositionErrors() and L.Save()
del st,L
st=Usd.Stage.Open(str(dst))
assert not st.GetCompositionErrors()
for n in frames:
    if report['frames'][str(n)]['triangles']:
        assert st.GetPrimAtPath('/World/OriginalContact/F%04d'%n)
assert st.GetPrimAtPath('/World/SupplementalContact/F0400')
assert not st.GetPrimAtPath('/World/Incidents/Skids').IsActive()
assert read(jobs/'raceonboard01/return/probe.json')[0]['frames']==list(range(439))
audit=dict(approved='ogstraightvalues09',original='ogstraightprod01',added=imported,master_camera_sha256=sha(original_clock),
           physics=fit['sha256'],tail=tail,unit=unit,sha256=sha(dst),live=1061,onboard=439,frames=1500)
(out/'master.json').write_text(json.dumps(audit,indent=2))
(out/'probe.json').write_text(json.dumps([dict(path=dst.name,weather='dry',frames=frames)]))
print('Master validated',len(imported),len(tail),audit['sha256'],flush=True)
