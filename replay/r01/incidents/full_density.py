"""Replace the old reduced-count chip model without touching the dry take."""
from pathlib import Path
import json,os
from pxr import Usd,Sdf,UsdGeom

root=Path(os.environ['BH_JOB'])
out=root/'return'
base=Path('/work/jobs/roadwear01')
assert json.loads((base/'result.json').read_text())['ok']
dest=root/'dry.usda'
scene=Usd.Stage.CreateNew(str(dest))
scene.GetRootLayer().subLayerPaths=['../roadwear01/dry.usda']
scene.SetDefaultPrim(scene.GetPrimAtPath('/World'))
scene.SetFramesPerSecond(50.)
scene.SetTimeCodesPerSecond(50.)
scene.SetStartTimeCode(0.)
scene.SetEndTimeCode(1093.)
UsdGeom.SetStageMetersPerUnit(scene,1.)
UsdGeom.SetStageUpAxis(scene,'Z')
inc=scene.GetPrimAtPath('/World/Incidents')
assert inc.GetReferences().SetReferences([Sdf.Reference('./all.usdc','/World/Incidents')])
for name in ('Lockup31FL','Looks/Smoke','SmokeLite'):
    scene.OverridePrim('/World/Incidents/'+name).SetActive(False)
assert scene.GetRootLayer().Save()
del scene,inc
scene=Usd.Stage.Open(str(dest))
assert not scene.GetCompositionErrors() and not scene.GetPrimAtPath('/World/Spray')
assert scene.GetPrimAtPath('/World/Incidents/Skids/Car31').IsActive()
assert scene.GetPrimAtPath('/World/Incidents/Traffic/Car20').IsActive()
assert not scene.GetPrimAtPath('/World/Incidents/SmokeLite').IsActive()
report=json.loads((root/'all.json').read_text())
assert report['sparks']['trajectories']>22730 and report['counts']['228']=={}
assert report['counts']['230'].get('31',0)>0
print('PIT-STRAIGHT TRAJECTORIES',report['sparks'],flush=True)
(out/'probe.json').write_text(json.dumps([dict(path='dry.usda',weather='dry',frames=list(range(1094)))]))
