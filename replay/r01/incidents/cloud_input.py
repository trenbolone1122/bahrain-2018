"""Source the physical puff field and a depth scene from the actual dry prims."""
import os,json
from pathlib import Path
import numpy as np
from pxr import Usd,UsdGeom
import author

job=Path(os.environ['BH_JOB'])
args=json.loads((job/'options.json').read_text())
shared=Path('/tmp/cloud')
shared.mkdir()
base=Path('/work/jobs')
assert json.loads((base/'roadwear01/result.json').read_text())['ok']
dry=Usd.Stage.Open(str(base/'roadwear01/dry.usda'))
assert dry and not dry.GetCompositionErrors()
frames=args['frames']
count=args.get('samples',4)
assert frames==sorted(set(frames)) and min(frames)>=570 and max(frames)<720
tc=np.ravel(np.array(frames)[:,None]+.325*((np.arange(count)+.5)/count-.5))
rail,error=author.rails(base/'physfit02/race.npz')
keys=np.stack([tc,(tc-162.)/50.],axis=1)
raw=author.capture(rail,keys,False,False)
field=raw[raw['kind']==2]
assert len(field)>0 and set(field['car'])=={31}
assert field['id'].max()<=129
cloud=np.zeros((len(tc),130,5),dtype=np.float32)
cloud[field['key'],field['id'],:3]=field['point']
cloud[field['key'],field['id'],3]=field['width']
cloud[field['key'],field['id'],4]=field['tau']
print('Trajectory samples',len(field),'hub discrepancy',error,flush=True)
# Use both nearby cars at full topology for visibility. The cloud is behind
# the two leaders; include their meshes as well for the moving foreground.
with np.load('/src/setup/targets/road.npz',allow_pickle=False) as road:
    points=[np.array(road['points'],dtype='f4')]
    tri=[np.asarray(road['indices'],dtype='i4').ravel()]
    groups=[np.zeros(len(points[0]),dtype='i4')]
nodes=[]
start=len(points[0])
car_totals={}
for name in ('VJM11_31','MCL33_14','W09_44','RS18_27'):
    root=dry.GetPrimAtPath('/World/Cars/'+name)
    assert root and root.GetVariantSet('tires').GetVariantSelection()=='dry'
    total=0
    for p in Usd.PrimRange(root):
        if not p.IsA(UsdGeom.Mesh):continue
        m=UsdGeom.Mesh(p)
        if m.ComputeVisibility(590.)=='invisible':continue
        ij=np.asarray(m.GetFaceVertexIndicesAttr().Get(),dtype='i4')
        assert len(ij)==3*len(m.GetFaceVertexCountsAttr().Get())
        xyz=np.asarray(m.GetPointsAttr().Get(590.),dtype='f4').copy()
        if not len(xyz): continue
        nodes.append(p)
        points.append(xyz)
        groups.append(np.full(len(xyz),len(nodes),dtype='i4'))
        tri.append(ij+start)
        start+=len(xyz)
        total+=len(ij)//3
    car_totals[name]=total
    assert total>3000000,(name,total)
    print('Occluding triangles',name,total,flush=True)
for name,parts in [('vertices',points),('ids',groups),('faces',tri)]:
    np.save(shared/(name+'.npy'),np.concatenate(parts),allow_pickle=False)
    parts.clear()
cam=UsdGeom.Camera.Get(dry,'/World/ShotCam')
views=[]
transforms=[]
for t in tc:
    c=UsdGeom.XformCache(float(t))
    mat=np.asarray(c.GetLocalToWorldTransform(cam.GetPrim()))
    focal=1920*cam.GetFocalLengthAttr().Get(float(t))/cam.GetHorizontalApertureAttr().Get()
    views.append(np.vstack([mat[3,:3],mat[0,:3]/focal,-mat[1,:3]/focal,-mat[2,:3]]))
    transforms.append([np.eye(4)]+[np.asarray(c.GetLocalToWorldTransform(p)).T for p in nodes])
np.savez(shared/'camera.npz',frames=np.asarray(frames),tc=tc,cloud=cloud,views=np.asarray(views,'f4'),
         transforms=np.asarray(transforms,dtype='f4'),samples=count)
print('Collected',len(tc),'shutter samples',len(nodes),'meshes',flush=True)
(job/'return'/'depth-scene.json').write_text(json.dumps(car_totals,indent=2))
