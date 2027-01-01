"""Measure fixture geometry of the existing rendered scene."""
from pathlib import Path
import hashlib,json,os
from pxr import Usd,UsdGeom
import numpy as np
job=Path(os.environ['BH_JOB']);src=job.parent/'lampfaces01'
data=json.loads((src/'return/faces.json').read_text())['live']
mask=Usd.StagePopulationMask()
mask.Add('/LampPrimary')
stage=Usd.Stage.OpenMasked(str(src/data['layer']),mask)
rows=[]
for rec in data['meshes']:
    mesh=UsdGeom.Mesh.Get(stage,rec['path'])
    pts=np.asarray(mesh.GetPointsAttr().Get())
    assert hashlib.sha256(pts.tobytes()).hexdigest()==rec['points_sha256']
    idx=np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1,2,3)
    tris=pts[idx]
    assert len(idx)==rec['count']
    for pair in tris:
        a=pair[:,1]-pair[:,0];b=pair[:,2]-pair[:,0]
        cross=np.cross(a,b)
        area=float(np.linalg.norm(cross,axis=1).sum()*.5)
        n=cross.sum(axis=0);n=n/np.linalg.norm(n)
        rows.append([*pair.mean(axis=(0,1)),*n,area,*rec['emission']])
a=np.asarray(rows,float)
assert len(a)==1819 and np.isfinite(a).all()
np.save(job/'return/lamps.npy',a)
(job/'return/light.json').write_text(json.dumps(dict(count=len(a),fields='x y z nx ny nz area red green blue',source=data['sha256'],unit=data['unit']),indent=2))
print('LIGHT HEADS',len(rows))
