"""Wet-only opaque road relief from the CUDA impulses. Run outside Warp."""
import argparse
import json
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt
from common import Path, NC, NR, HZ, check, write, timing, pieces, sha

BASE="/World/WaterTracks"
LOOKS=(("ExposedBinder",(.040,.038,.035),.89,1.19),
       ("DampAggregate",(.048,.046,.042),.85,1.21),
       ("Shoulder",(.043,.041,.038),.61,1.30))
N=1094
MARKS=(0,60,230,305,306,333,410,491,492,526,590,624,640,650,719,720,787,844,959,960,985,1093)


def noise(seed):
    # Independent of event order and camera. The same stone has the same
    # value at every later pass, including through an edit.
    v=seed.astype(np.uint32)
    v^=v>>16
    v*=np.uint32(0x7feb352d)
    v^=v>>15
    v*=np.uint32(0x846ca68b)
    v^=v>>16
    return (v&65535).astype("f4")/65535.


def intervals(history):
    """Exact onset and recovery at a spatially dithered contrast threshold.

    The relaxation is the CUDA law until *the next impulse on this cell*.
    Changing which car visits a cell later never changes its earlier state.
    """
    t,_,_=timing()
    a=history[np.lexsort((history[:,1],history[:,0]))]
    ids=a[:,0].astype("i4")
    check(ids.min()>=0 and ids.max()<NC*NR//5 and np.isfinite(a).all(),"History domain")
    seconds=a[:,1].astype("f8")/HZ-4.
    row,col=ids//NC,ids%NC
    n=.57*noise(ids+127)+.26*noise((row//3)*NC+col//2)+.17*noise((row//7)*NC+col//3+101)
    initial=a[:,2]
    diff=a[:,3]-initial
    bank=diff>0.
    # Smooth, broken shoulder: a little extra highlights the film at its
    # crest, little to none reaches the outside. Never fill the whole lane.
    threshold=(.045+.395*n)*(initial+.073)
    fraction=np.maximum(1.,abs(diff)/threshold)
    expiry=seconds+np.where(bank,1.15,5.6)*np.log(fraction)
    start=np.searchsorted(t,seconds).astype("i4")
    end=np.searchsorted(t,expiry).astype("i4")
    contiguous=ids[:-1]==ids[1:]
    end[:-1]=np.where(contiguous,np.minimum(end[:-1],start[1:]),end[:-1])
    kind=np.where(bank,2,(noise(ids+52429)>.66).astype("i4")).astype("i4")
    keep=(end>start)&(fraction>1.)
    ids,start,end,kind=[x[keep] for x in (ids,start,end,kind)]
    check(len(ids)>0,"No visible film")
    join=(ids[:-1]==ids[1:])&(kind[:-1]==kind[1:])&(end[:-1]==start[1:])
    first=np.r_[True,~join]
    last=np.r_[~join,True]
    ids,start,end,kind=ids[first],start[first],end[last],kind[first]
    check(np.all((ids[:-1]!=ids[1:])|(end[:-1]<=start[1:])),"Overlapping sheet intervals")
    # Local lifetime cohorts. Time samples are still exact, NOT binned:
    # grouping bounds the number of point arrays each mesh must store.
    bucket=((start//7)*80+end//16)*3+kind
    order=np.argsort(bucket,kind="stable")
    return tuple(x[order] for x in (ids,start,end,kind,bucket))


def vec(a):
    return Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(a.reshape(-1,3),"f4"))


def ints(a):
    return Vt.IntArray.FromNumpy(np.ascontiguousarray(a.ravel(),"i4"))


def material(stage,name,rgb,rough,ior):
    loc=BASE+"/Looks/"+name
    m=UsdShade.Material.Define(stage,loc)
    s=UsdShade.Shader.Define(stage,loc+"/Surface")
    s.CreateIdAttr("UsdPreviewSurface")
    s.CreateInput("diffuseColor",Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    for prop,v in (("roughness",rough),("ior",ior),("metallic",0.),("clearcoat",0.),("opacity",1.)):
        s.CreateInput(prop,Sdf.ValueTypeNames.Float).Set(v)
    m.CreateSurfaceOutput().ConnectToSource(s.CreateOutput("surface",Sdf.ValueTypeNames.Token))
    return m


def visible(start,end):
    return (np.bincount(start,minlength=N+1)-np.bincount(end,minlength=N+1)).cumsum()[:N]


def emit(stage,path,mat,cells,bank,birth,death):
    points=np.ascontiguousarray(cells[:,:,:3])
    if bank:
        points[:,:,2]+=.00025
    normals=cells[:,:,3:]
    count=len(points)
    q=points[:,1:]-points[:,:1]
    tri=np.stack([np.cross(q[:,0],q[:,1]),np.cross(q[:,1],q[:,2])],axis=1)
    check(tri[:,:,2].min()>0 and np.isfinite(points).all() and normals[:,:,2].min()>.88,
          "Inverted road patch")
    area=.5*tri[:,:,2].sum(axis=1)
    mesh=UsdGeom.Mesh.Define(stage,path)
    mesh.CreateDoubleSidedAttr(False)
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateOrientationAttr("rightHanded")
    mesh.CreateFaceVertexCountsAttr(ints(np.full(2*count,3,"i4")))
    faces=4*np.arange(count,dtype="i4")[:,None]+np.array([0,1,2,0,2,3],"i4")
    mesh.CreateFaceVertexIndicesAttr(ints(faces))
    mesh.CreateNormalsAttr(vec(normals))
    mesh.SetNormalsInterpolation("vertex")
    mesh.CreateExtentAttr(vec(np.stack((points.min((0,1)),points.max((0,1))))))
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
    attr=mesh.CreatePointsAttr()
    # Collapse onto each patch's OWN upstream edge. No vertices travel
    # between cars or chase the camera; the open channel stays fixed.
    flat=points[:,[0,0,3,3]].copy()
    a=np.r_[birth,death[death<N]]
    frames=np.unique(np.r_[a-1,a])
    keys=set()
    for f in frames:
        active=(birth<=f)&(f<death)
        pos=vec(np.where(active[:,None,None],points,flat))
        attr.Set(pos,float(f))
        keys.add(int(f))
        if f==305 and 306 in frames:
            attr.Set(pos,305.499999)
        if f==306 and 305 in frames:
            attr.Set(pos,305.5)
    return keys,area


def build(history,exe,out,full=True):
    ids,birth,death,kind,bucket=intervals(history)
    stats={name:visible(birth[kind==j],death[kind==j]) for j,(name,*_) in enumerate(LOOKS)}
    alive=np.stack(list(stats.values())).sum(axis=0)
    check(not full or (alive.min()>0 and len(ids)>100000 and all(x.max()>0 for x in stats.values())),
          "Missing swept channels or ridges")
    print("Film optical elements",len(ids),"active",int(alive.min()),int(alive.max()),flush=True)
    stage=Usd.Stage.CreateNew(str(out))
    stage.SetFramesPerSecond(50.)
    stage.SetTimeCodesPerSecond(50.)
    stage.SetStartTimeCode(0.)
    stage.SetEndTimeCode(N-1.)
    UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage,1.)
    world=UsdGeom.Xform.Define(stage,"/World")
    stage.SetDefaultPrim(world.GetPrim())
    root=UsdGeom.Xform.Define(stage,BASE)
    root.GetPrim().SetDocumentation("World-space, 120 Hz shared tire-film finite volumes; wet replay only.")
    UsdGeom.Scope.Define(stage,BASE+"/Looks")
    mats=[material(stage,*look) for look in LOOKS]
    keys=set()
    meshes=0
    bounds=np.r_[0,np.flatnonzero(np.diff(bucket))+1,len(ids)]
    pref=-1
    area=np.zeros(len(ids),"f4")
    # The C++ geometry walk is deliberately batched separately from the
    # lifetime groups, so the source road is not resampled once per frame.
    unique,inv=np.unique(ids,return_inverse=True)
    print("Unique road quads",len(unique),flush=True)
    geom=np.empty((len(unique),4,6),"f4")
    for a in range(0,len(unique),150000):
        sl=slice(a,a+150000)
        geom[sl]=pieces(exe,unique[sl])
    for lo,hi in zip(bounds[:-1],bounds[1:]):
        for a in range(lo,hi,8192):
            sl=slice(a,min(a+8192,hi))
            group=int(birth[a]//7)
            scope=BASE+f"/Sweep_{7*group:04d}"
            if group!=pref:
                UsdGeom.Scope.Define(stage,scope)
                pref=group
            idx=int(kind[a])
            path=scope+f"/{LOOKS[idx][0]}_{meshes:06d}"
            times,area[sl]=emit(stage,path,mats[idx],geom[inv[sl]],idx==2,birth[sl],death[sl])
            meshes+=1
            keys.update(times)
            if meshes%2000==0:
                print("Authored meshes",meshes,flush=True)
    all_keys=set(range(N)).issubset(keys)
    check(not full or all_keys,"Lost frame coverage")
    stage.GetRootLayer().Save()
    del stage
    curve=(np.bincount(birth,weights=area,minlength=N+1)-
           np.bincount(death,weights=area,minlength=N+1)).cumsum()[:N]
    info=dict(full=full,meshes=meshes,frames=N,all_frame_keys=all_keys,history_samples=len(history),
              unique_cells=len(unique),quad_intervals=len(ids),triangles=2*len(ids),
              min_live=int(alive.min()),max_live=int(alive.max()),min_area_m2=float(curve.min()),
              max_area_m2=float(curve.max()),material_cells={k:int(v.max()) for k,v in stats.items()},
              samples={str(i):dict(active=int(alive[i]),channel=int(alive[i]-stats["Shoulder"][i]),
                                  ridge=int(stats["Shoulder"][i]),area_m2=float(curve[i])) for i in MARKS},
              bytes=out.stat().st_size,sha256=sha(out))
    print("USDC authored",info["meshes"],info["triangles"],info["bytes"],flush=True)
    return info


def verify(path,info):
    check(path.stat().st_size==info["bytes"] and sha(path)==info["sha256"],"Crate digest changed")
    stage=Usd.Stage.Open(str(path))
    check(stage and stage.GetDefaultPrim().GetPath()==Sdf.Path("/World") and
          UsdGeom.GetStageUpAxis(stage)=="Z" and UsdGeom.GetStageMetersPerUnit(stage)==1. and
          stage.GetStartTimeCode()==0. and stage.GetEndTimeCode()==N-1. and
          stage.GetTimeCodesPerSecond()==stage.GetFramesPerSecond()==50. and not stage.GetCompositionErrors(),
          "Incorrect film stage")
    root=stage.GetPrimAtPath(BASE)
    mesh_count=tris=0
    keys=set()
    mats=set()
    probes=0
    for p in Usd.PrimRange(root):
        if p.IsA(UsdShade.Shader):
            shader=UsdShade.Shader(p)
            check(shader.GetIdAttr().Get()=="UsdPreviewSurface" and
                  shader.GetInput("opacity").Get()==1.,"Non-opaque film")
        if not p.IsA(UsdGeom.Mesh):
            continue
        mesh=UsdGeom.Mesh(p)
        mat=UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()[0]
        check(mat and str(mat.GetPath()).startswith(BASE+"/Looks/"),"Unbound patch")
        mats.add(mat.GetPrim().GetName())
        attr=mesh.GetPointsAttr()
        times=attr.GetTimeSamples()
        keys.update(times)
        fc=mesh.GetFaceVertexCountsAttr().Get()
        check(len(times)>=2 and len(fc)>0 and len(fc)%2==0 and
              mesh.GetSubdivisionSchemeAttr().Get()=="none","Missing animated triangles")
        tris+=len(fc)
        if mesh_count%79==0:
            live=False
            for f in times:
                pos=np.asarray(attr.Get(f))
                check(len(pos)==len(fc)*2 and np.isfinite(pos).all(),"Malformed points")
                q=pos.reshape(-1,4,3)
                area=np.cross(q[:,1]-q[:,0],q[:,2]-q[:,0])[:,2]
                check(area.min()>=0,"Inverted time sample")
                live|=bool(np.any(area>1.e-6))
                probes+=1
            check(live,"Empty lifetime group")
        mesh_count+=1
    check(mesh_count==info["meshes"] and tris==info["triangles"] and
          (not info["full"] or (len(mats)==len(LOOKS) and set(range(N))<=keys and
                                {305.499999,305.5}<=keys)), "Reopen mismatch")
    print("USDC PASS",mesh_count,tris,len(keys),probes,flush=True)
    return dict(ok=True,root=BASE,meshes=mesh_count,triangles=tris,time_keys=len(keys),
                points_reads=probes,materials=sorted(mats),frames=N,sha256=info["sha256"])


def fixture(exe,directory):
    from solve import fixture as reference
    _,oracle=reference()
    ids=np.arange(525,550)+NC*4404
    a=np.zeros((len(ids)*3,4),"f4")
    a[:,0]=np.tile(ids,3)
    a[:,1]=np.repeat([809.,817.,833.],len(ids))
    a[:,2]=.4
    a[:,3]=np.tile(np.where((ids%NC)>543,.74,.10),3)
    a[len(ids):2*len(ids),3]=.07
    out=directory/"fixture.usdc"
    report=build(a,exe,out,False)
    check(report["samples"]["305"]["active"]>0 and report["samples"]["306"]["active"]>0,
          "Fixture missed the edit")
    verify(out,report)
    print("USD fixture PASS",oracle.tolist(),flush=True)


if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("mode",choices=("fixture","build","verify"))
    ap.add_argument("work",type=Path)
    ap.add_argument("--chart",type=Path)
    a=ap.parse_args()
    layer=a.work/"WaterTracks.usdc"
    report=a.work/"WaterTracks.json"
    if a.mode=="fixture":
        fixture(a.chart or a.work/"chart",a.work)
    elif a.mode=="build":
        write(report,build(np.load(a.work/"history.npy",allow_pickle=False),a.work/"chart",layer))
    else:
        write(a.work/"reopen.json",verify(layer,json.loads(report.read_text())))
