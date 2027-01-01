"""Local CPU geometry QA only: no path tracing, submission or image writes.

Build a small in-memory fixture from the actual physfit02 body tracks,
approximating the unavailable FL hub and speed solely for local testing.
The production builder takes the exact puff tracks in incidents01 instead.
"""
import argparse
import csv
import json
from pathlib import Path
import tempfile

import cv2
import numpy as np
from pxr import Usd, UsdGeom

if __package__:
    from . import author as a, smoke_lite as s
else:
    import author as a
    import smoke_lite as s

CAMERAS = a.ROOT/"setup/targets/cameras.csv"


def fixture():
    with np.load(a.ROOT/"setup/records/physfit02/projection.npz",allow_pickle=False) as data:
        assert list(data["car"]) == [44,14,31,27]
        t,f,axis = data["time"],data["front_pos"],data["front_pos"]-data["asset_pos"]
    yaw = np.unwrap(np.arctan2(axis[...,1],axis[...,0]),axis=0)
    velocity = np.gradient(f,t,axis=0)
    speed = np.linalg.norm(velocity[...,:2],axis=-1)
    h = f[...,:2]+np.stack((-np.sin(yaw),np.cos(yaw)),axis=-1)*.814
    states = np.concatenate([f,yaw[...,None],speed[...,None],h],axis=2)
    ticks = np.column_stack((t,states.reshape(len(t),-1))).astype("<f8")
    keys = a.clock(CAMERAS)
    raw = a.capture(ticks,keys,True,False)
    src = Usd.Stage.CreateInMemory()
    src.SetTimeCodesPerSecond(50.)
    src.SetFramesPerSecond(50.)
    UsdGeom.SetStageUpAxis(src,"Z")
    UsdGeom.SetStageMetersPerUnit(src,1.)
    for p in ("/World",s.BASE,s.BASE+"/Skids",s.BASE+"/Traffic"):
        UsdGeom.Xform.Define(src,p)
    a.smoke(src,keys[:,0],raw[raw["kind"]==2],a.material(src,"Smoke",texture=Path("absent.png")))
    # Keep just two real spark exposures (foreground and background).
    keep = (raw["kind"]!=2) & np.isin(np.rint(keys[raw["key"],0]),[410,526])
    mats = [a.material(src,"Warm",(7.8,4.45,2.15)),a.material(src,"Hot",(24.,18.8,12.6))]
    a.sparks(src,keys[:,0],raw[keep],mats)
    # Projection-only velocity estimates can change the exact focal count.
    # Compare with the input fixture, not a count from the production race.
    expected = {}
    for name,frame,cars in (("Skids",526,[27,31,44]),("Traffic",410,[10,20])):
        expected[name] = int(np.count_nonzero(keep & np.isin(raw["car"],cars)
                                            & (keys[raw["key"],0]==frame)))
    return src,expected


def project(row,points):
    vec = lambda name: np.array([float(row[name+"_"+i]) for i in "xyz"])
    eye = vec("eye")
    z = vec("target")-eye
    z /= np.linalg.norm(z)
    x = np.cross(z,vec("up"))
    x /= np.linalg.norm(x)
    y = np.cross(x,z)
    v = points-eye
    return [960.,540.]+np.stack([v@x,-v@y],axis=-1)*(float(row["focal_px"])/(v@z))[...,None]


def screen_check(src,dry,frame,row,records):
    # Count the old overlapping quadrilaterals, ignoring scene occlusion.
    old = UsdGeom.Mesh.Get(src,s.OLD)
    q = np.array(old.GetPointsAttr().Get(frame)).reshape(-1,4,3)
    q = q[np.ptp(q,axis=1).max(axis=1)>.0001]
    depth = np.zeros((1080,1920),np.int16)
    for uv in np.rint(project(row,q)).astype(np.int32):
        x,y,w,h = cv2.boundingRect(uv)
        a0,b0 = max(x,0),max(y,0)
        a1,b1 = min(1920,x+w),min(1080,y+h)
        if a0>=a1 or b0>=b1:
            continue
        tile = np.zeros((b1-b0,a1-a0),np.uint8)
        cv2.fillConvexPoly(tile,uv-[a0,b0],1)
        depth[b0:b1,a0:a1] += tile
    stats = dict(old_quads=len(q),old_overlap_max=int(depth.max()),
                 old_covered_px=int(np.count_nonzero(depth)))
    if records:
        image = cv2.imread(str(records/f"{frame:06d}.jpg"),cv2.IMREAD_GRAYSCALE)
        assert image.shape==depth.shape
        for n in [1,4,8,16,32,64]:
            region = depth>=n
            if region.any():
                stats[f"old_black_pct_at_least_{n}_quads"] = round(float((image[region]<=10).mean()*100),2)

    # Sum the projected area of individual grains (upper bound, not alpha,
    # no clipping behind cars or the road, counting overlap multiple times).
    points = []
    for j in range(130):
        mesh = UsdGeom.Mesh.Get(dry,s.LITE+f"/Puff{j:03d}/Scatter")
        if mesh.ComputeVisibility(frame)=="invisible":
            continue
        p = np.asarray(mesh.GetPointsAttr().Get(frame))
        mn,mx = np.asarray(mesh.GetExtentAttr().Get(frame))
        assert np.all(p>=mn-1.e-5) and np.all(p<=mx+1.e-5)
        mat = np.asarray(mesh.ComputeLocalToWorldTransform(frame))
        points.append(p@mat[:3,:3]+mat[3,:3])
    xyz = np.concatenate(points).reshape(-1,3,3)
    uv = project(row,xyz)
    edges = np.roll(uv,-1,axis=1)-uv
    a0,a1 = edges[:,0],edges[:,1]
    area = np.abs(a0[:,0]*a1[:,1]-a0[:,1]*a1[:,0])*.5
    px = np.floor(uv.mean(axis=1)).astype(int)
    ok = (px[:,0]>=0)&(px[:,0]<1920)&(px[:,1]>=0)&(px[:,1]<1080)
    total = np.bincount(px[ok,1]*1920+px[ok,0],weights=area[ok],minlength=1920*1080)
    peak = cv2.blur(total.reshape(1080,1920),(15,15),borderType=cv2.BORDER_CONSTANT)
    stats.update(new_triangle_count=len(uv),new_area_px=round(float(total.sum()),1),
                 new_peak_mean_area_15px=round(float(peak.max()),3),
                 new_max_edge_px=round(float(np.linalg.norm(edges,axis=2).max()),3))
    return stats


def check(records):
    src,expected = fixture()
    with (a.ROOT/"setup/records/motionstage01/lenses.csv").open(newline="") as file:
        rows = list(csv.DictReader(file))
    with tempfile.TemporaryDirectory(dir=a.HERE) as tmp:
        out = Path(tmp)/"SmokeLite.usdc"
        report = s.build(src,out)
        assert report["bytes"]<2_000_000
        # Mirror the actual external reference and strongest-layer layout.
        base = Usd.Stage.CreateInMemory()
        base.SetTimeCodesPerSecond(50.)
        base.DefinePrim(s.BASE,"Xform").GetReferences().AddReference(
            src.GetRootLayer().identifier,s.BASE)
        dry = Usd.Stage.CreateInMemory()
        dry.SetTimeCodesPerSecond(50.)
        dry.GetRootLayer().subLayerPaths = [str(out),base.GetRootLayer().identifier]
        assert not dry.GetCompositionErrors()
        for p in (s.OLD,s.OLD_MAT):
            assert not dry.GetPrimAtPath(p).IsActive()
        # USD may list the empty asset path, denoting internal references.
        assert not any(Usd.Stage.Open(str(out)).GetRootLayer().GetExternalReferences())
        t,xyz,integral = s.field(src)
        for j in range(130):
            mesh = UsdGeom.Mesh.Get(dry,s.LITE+f"/Puff{j:03d}/Scatter")
            born = t[int(np.argmax(integral[:,j]>1.e-9))]
            assert np.allclose(mesh.GetPointsAttr().GetTimeSamples(),born+s.AGES,rtol=0,atol=1.e-6)
            for frame in (580,590,600,625,640):
                if mesh.ComputeVisibility(frame)=="invisible":
                    continue
                p = np.asarray(mesh.ComputeLocalToWorldTransform(frame))[3,:3]
                assert np.linalg.norm(p-xyz[np.searchsorted(t,frame),j])<.00301
        for name,f in (("Skids",526),("Traffic",410)):
            hits = 0
            for prim in Usd.PrimRange(src.GetPrimAtPath(s.BASE+"/"+name)):
                if prim.IsA(UsdGeom.Mesh):
                    mesh = UsdGeom.Mesh(prim)
                    after = UsdGeom.Mesh.Get(dry,prim.GetPath())
                    before = np.asarray(mesh.GetPointsAttr().Get(f))
                    assert np.array_equal(before,np.asarray(after.GetPointsAttr().Get(f)))
                    hits += int((np.ptp(before.reshape(-1,6,3),axis=1).max(axis=1)>0).sum())
            report[f"preserved_{name}_{f}"] = hits
            assert hits == expected[name] and hits>0
        report["projections"] = {str(k):screen_check(src,dry,k,rows[k],records) for k in (590,640)}
        print(json.dumps(report,indent=2))


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--records",type=Path,help="Optional fullcheck01-0 JPEG directory")
    check(p.parse_args().records)
