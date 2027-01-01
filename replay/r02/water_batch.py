"""Batch by lifetime/material while retaining the original road vertices and times."""
import numpy as np, json,collections
from pxr import Usd,UsdGeom,Sdf,UsdShade,Vt,Gf
def repack(j):
    raw=j.parent/'filmwake02/fx/WaterTracks.usdc'
    expected=json.loads(raw.with_suffix('.json').read_text())
    src=Usd.Stage.Open(str(raw))
    assert src and not src.GetCompositionErrors()
    base='/World/WaterTracks'
    dst=Usd.Stage.CreateNew(str(j/'Batched.usdc'))
    UsdGeom.SetStageUpAxis(dst,'Z');UsdGeom.SetStageMetersPerUnit(dst,1.)
    dst.SetTimeCodesPerSecond(50);dst.SetFramesPerSecond(50)
    dst.SetStartTimeCode(0);dst.SetEndTimeCode(1093)
    dst.SetDefaultPrim(UsdGeom.Xform.Define(dst,'/World').GetPrim())
    UsdGeom.Xform.Define(dst,base)
    assert Sdf.CopySpec(src.GetRootLayer(),base+'/Looks',dst.GetRootLayer(),base+'/Looks')
    buckets=collections.defaultdict(list)
    num=0;faces=0
    for p in src.Traverse():
        if not p.IsA(UsdGeom.Mesh):continue
        mesh=UsdGeom.Mesh(p);attr=mesh.GetPointsAttr();ts=attr.GetTimeSamples()
        mat=str(p.GetRelationship('material:binding').GetTargets()[0])
        tri=np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1,6)
        assert np.array_equal(tri,np.arange(len(tri))[:,None]*4+np.array([0,1,2,0,2,3]))
        num+=1;faces+=len(tri)*2
        buckets[mat,int(ts[0]//35),int(ts[-1]//100)].append((attr,ts,mesh.GetNormalsAttr(),len(tri)))
    assert num==expected['meshes'] and faces==expected['triangles']
    print('REPACKING',num,faces,'triangles',len(buckets),'bins',flush=True)
    vec=lambda a:Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(a.reshape(-1,3),'f4'))
    ints=lambda a:Vt.IntArray.FromNumpy(np.ascontiguousarray(a.ravel(),'i4'))
    m=0;total=0;ts_total=0
    keys=set();sizes=[]
    for (mat,_,_),parts in sorted(buckets.items()):
        # Interpolate each input at the union of all original attribute keys.
        # The resulting piecewise-linear surface is identical between keys.
        path=base+'/Ink%04d'%m
        dest=UsdGeom.Mesh.Define(dst,path)
        dest.CreateSubdivisionSchemeAttr('none');dest.CreateDoubleSidedAttr(False)
        dest.CreateOrientationAttr('rightHanded')
        UsdShade.MaterialBindingAPI.Apply(dest.GetPrim()).Bind(UsdShade.Material.Get(dst,mat))
        n=sum(x[-1] for x in parts)
        dest.CreateFaceVertexCountsAttr(ints(np.full(2*n,3,'i4')))
        dest.CreateFaceVertexIndicesAttr(ints(4*np.arange(n,dtype='i4')[:,None]+np.array([0,1,2,0,2,3],'i4')))
        dest.CreateNormalsAttr(vec(np.concatenate([np.asarray(r[2].Get()) for r in parts])))
        dest.SetNormalsInterpolation('vertex')
        pt=dest.CreatePointsAttr();knots=sorted({x for item in parts for x in item[1]})
        keys.update(knots);ts_total+=len(knots)
        a=np.empty((4*n,3),'f4')
        lo=np.array([1.e6]*3);hi=-lo
        for t in knots:
            offset=0
            for attr,ts,_,cells in parts:
                if t==knots[0] or ts[0]<=t<=ts[-1]:
                    a[offset:offset+4*cells]=np.asarray(attr.Get(t))
                offset+=4*cells
            assert offset==len(a) and np.isfinite(a).all()
            pt.Set(vec(a),t)
            if t in (knots[0],knots[-1]) or t==knots[len(knots)//2]:
                lo=np.minimum(lo,a.min(0));hi=np.maximum(hi,a.max(0))
        # The extent must cover active cells even when all are collapsed at a key.
        ext=np.concatenate([np.asarray(UsdGeom.Mesh(r[0].GetPrim()).GetExtentAttr().Get()) for r in parts])
        dest.CreateExtentAttr(vec(np.stack([ext.min(0),ext.max(0)])))
        sizes.append(n);total+=n*2;m+=1
        if m%150==0:print('BATCHED',m,total,flush=True)
    assert total==faces and set(range(1094))<=keys and dst.GetRootLayer().Save()
    chk=Usd.Stage.Open(str(j/'Batched.usdc'));assert chk and not chk.GetCompositionErrors()
    assert sum(1 for p in chk.Traverse() if p.IsA(UsdGeom.Mesh))==m
    report=dict(input_meshes=num,batched_meshes=m,input_triangles=faces,output_triangles=total,unique_keys=len(keys),samples=ts_total,max_cells=max(sizes),bytes=(j/'Batched.usdc').stat().st_size)
    (j/'return/batching.json').write_text(json.dumps(report,indent=2))
    print('IDENTICAL TOPOLOGY',report,flush=True)
