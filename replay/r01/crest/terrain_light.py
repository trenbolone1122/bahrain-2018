"""Isolated, explicitly linked diffuse fill, never a change to the master lights."""
from pathlib import Path
import os,json,sys,hashlib
from pxr import Usd,UsdGeom,UsdLux,Gf,Sdf
sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
from replay.r01 import climb_lighting

def read(path):return json.loads(path.read_text())
def sha(path):
    with path.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
job=Path(os.environ['BH_JOB'])
out=job/'return'
opt=read(job/'options.json')
kind=opt['kind']
assert kind in ('crest','verge')
parent=job.parent/('ogstraightvaluesmaster'+kind+'01')
report=read(parent/'return/terrain.json')
assert read(parent/'result.json')['ok']
src=parent/(kind+'.usdc')
assert sha(src)==report['sha256']
probe=read(parent/'return/probe.json')
dst=job/src.name
stage=Usd.Stage.CreateNew(str(dst))
L=stage.GetRootLayer()
L.subLayerPaths=[os.path.relpath(src,job)]
stage.SetDefaultPrim(stage.GetPrimAtPath('/World'))
UsdGeom.SetStageMetersPerUnit(stage,1.);UsdGeom.SetStageUpAxis(stage,'Z')
stage.SetTimeCodesPerSecond(50);stage.SetFramesPerSecond(50)
stage.SetStartTimeCode(0);stage.SetEndTimeCode(1060)
power=float(opt['power'])
assert 0.<power<=12.
if kind=='crest':
    stats=climb_lighting.attach(stage,power)
    targets=['/World/Track/Climb']
    lamp=stage.GetPrimAtPath(climb_lighting.PATH)
else:
    lt=UsdLux.RectLight.Define(stage,'/World/Bounce/Verge')
    lt.CreateWidthAttr(158.);lt.CreateHeightAttr(217.)
    lt.CreateColorAttr(Gf.Vec3f(1.));lt.CreateIntensityAttr(power)
    lt.CreateExposureAttr(0.);lt.CreateNormalizeAttr(False)
    lt.AddTranslateOp().Set(Gf.Vec3d(700.,-100.,45.))
    lamp=lt.GetPrim()
    targets=['/World/Track/Circuit/Geometry','/World/Track/Pavement/Geometry']
    stats={'path':str(lamp.GetPath()),'intensity':power,'specular':0.}
api=UsdLux.LightAPI(lamp)
api.CreateDiffuseAttr(1.);api.CreateSpecularAttr(0.)
lamp.CreateAttribute('visibleInPrimaryRay',Sdf.ValueTypeNames.Bool,custom=True).Set(False)
lamp.CreateAttribute('ghostFactor',Sdf.ValueTypeNames.Float,custom=True).Set(0.)
group=api.GetLightLinkCollectionAPI()
group.CreateIncludeRootAttr(False)
group.CreateExpansionRuleAttr(Usd.Tokens.expandPrims)
group.CreateIncludesRel().SetTargets([Sdf.Path(t) for t in targets])
assert all(stage.GetPrimAtPath(t) for t in targets)
assert not stage.GetCompositionErrors() and L.Save()
st=Usd.Stage.Open(str(dst))
assert not st.GetCompositionErrors()
collection=UsdLux.LightAPI(st.GetPrimAtPath(lamp.GetPath())).GetLightLinkCollectionAPI()
query=collection.ComputeMembershipQuery()
for test in targets:assert query.IsPathIncluded(Sdf.Path(test))
for test in ['/World/Cars','/World/Traffic','/World/ShotCam','/World/Track/Floodlights']:
    assert not query.IsPathIncluded(Sdf.Path(test))
stats.update(ghostFactor=0.,receivers=targets)
report.update(geometry_stage=parent.name,geometry_sha256=report['sha256'],new_lights=1,
              diffuse_fill=stats,sha256=sha(dst),lighting_options=opt)
(out/'terrain.json').write_text(json.dumps(report,indent=2))
(out/'probe.json').write_text(json.dumps(probe))
print('Checked linked fill',kind,stats,flush=True)
