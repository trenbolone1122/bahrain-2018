"""Conservative frustum test of all paired triangles at the actual 8 shutter times.

This does not draw pixels or decide occlusion. A positive entry requires an
OVRTX camera-ray pass. Only an entirely separated frustum is grounds to skip.
"""
from pathlib import Path
import os, sys, json, hashlib
from pxr import Usd, UsdGeom
import numpy as np
sys.path.insert(0,'/src/setup/renderer')
from ovrender import sampling_plan

job=Path(os.environ['BH_JOB'])
base=job.parent/'lampfaces01'
meta=json.loads((base/'return/faces.json').read_text())
assert json.loads((base/'result.json').read_text())['ok']
out=job/'return'
result={}
for kind,info in meta.items():
    ride=kind=='ride'
    scene=base/info['layer']
    assert hashlib.sha256(scene.read_bytes()).hexdigest()==info['sha256']
    stage=Usd.Stage.Open(str(scene))
    assert not stage.GetCompositionErrors()
    cam=UsdGeom.Camera.Get(stage,info['camera'])
    lo=[];hi=[]
    for src in info['meshes']:
        m=UsdGeom.Mesh.Get(stage,src['path'])
        xyz=np.asarray(m.GetPointsAttr().Get())
        assert hashlib.sha256(xyz.tobytes()).hexdigest()==src['points_sha256']
        # Each pair forms a quad in the archived mesh. Even if the pair
        # were disconnected the bound remains conservative.
        tri=xyz[np.asarray(m.GetFaceVertexIndicesAttr().Get()).reshape(-1,6)]
        lo.append(tri.min(axis=1))
        hi.append(tri.max(axis=1))
    lo=np.vstack(lo).astype('f8'); hi=np.vstack(hi).astype('f8')
    p=(lo+hi)*.5
    r=np.linalg.norm(hi-lo,axis=1)*.5
    assert len(r)==1819
    timeline=job.parent/'raceonboard01/return/onboard.csv' if ride else Path('setup/targets/cameras.csv')
    time=sampling_plan(range(439 if ride else 1061),50,8,None,timeline)
    ans=[]
    for index,shot,cut,ts in time:
        counts=[]
        for t in ts:
            tc=Usd.TimeCode(t*50)
            xf=np.array(cam.ComputeLocalToWorldTransform(tc))
            f=cam.GetFocalLengthAttr().Get(tc)
            distance=cam.GetFocusDistanceAttr().Get(tc)
            stop=cam.GetFStopAttr().Get(tc)
            assert f>0 and distance>0
            hf=cam.GetHorizontalApertureAttr().Get(tc)
            vf=cam.GetVerticalApertureAttr().Get(tc)
            assert cam.GetHorizontalApertureOffsetAttr().Get(tc)==0
            assert cam.GetVerticalApertureOffsetAttr().Get(tc)==0
            assert np.allclose(xf[:3,:3]@xf[:3,:3].T,np.eye(3),atol=1.e-4)
            x,y,z=((p-xf[3,:3])@xf[:3,:3].T).T
            d=-z
            # Include the aperture, extra border pixels and a metric guard:
            # this may retain additional frames but cannot drop edge lights.
            lens=(f*.1/(2*stop) if stop>0 else 0)
            pad=.03+lens*(1+(np.abs(d)+r)/distance)
            a=hf*.51/f
            b=vf*.51/f
            passed=(d+r+pad>0)&(np.abs(x)<a*d+r*np.hypot(a,1)+pad)&(np.abs(y)<b*d+r*np.hypot(b,1)+pad)
            counts.append(int(passed.sum()))
        ans.append(dict(frame=index,shot=shot,counts=counts))
    groups={}
    for row in ans:
        grp=groups.setdefault(row['shot'],[0,0])
        grp[0]+=1
        grp[1]+=int(max(row['counts'])>0)
    print(kind,groups,flush=True)
    result[kind]=dict(source=info['sha256'],frames=ans,groups=groups)
(out/'frustum.json').write_text(json.dumps(result))
