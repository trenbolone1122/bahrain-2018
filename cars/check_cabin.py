"""Local CPU regression for the onboard layer; no renderer or persistent geometry.

Use 30 Hz control samples for a proxy of the 120 Hz race stream. The emitted
layer only exists in a temporary directory and samples the original geometry
at a large triangle stride. The C++ arm solve and cuff measurements always
operate on the full-resolution geometry. Production uses the composed USD
steering keys, NOT this reconstructed test signal.
"""
import argparse
import csv
import json
from pathlib import Path
import sys
import tempfile
import zipfile

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, Vt
from scipy.spatial import Delaunay

import cabin as c

sys.path.insert(0, str(c.HERE.parent / "replay/r01"))
import race_only as shot

RECORDS = c.HERE.parent / "setup/records"
STRIDE = 16384


def signal():
    with (RECORDS / "raceonly01/onboard.csv").open() as f:
        recorded = np.array([float(r["time"]) for r in csv.DictReader(f)])
    frames = np.arange(len(recorded))
    assert np.allclose(shot.replay_seconds(frames), recorded)
    edge = 25 * shot.DT
    grid = np.linspace(-edge, frames[-1]+edge, 100001)
    clock = shot.replay_seconds(grid)
    native = np.arange(-480, 2239)/120.
    native = native[(native > clock[0]) & (native < clock[-1])]
    ticks = np.sort(np.r_[(frames[:, None] + [-edge, 0, edge]).ravel(), np.interp(native, clock, grid)])
    ticks = ticks[np.r_[True, np.diff(ticks) > 1e-7]]
    assert len(ticks) == 2283
    with np.load(RECORDS / "physfit02/driver.npz", allow_pickle=False) as d:
        a = d["wheel_steer"][:, 0, :2].mean(1)*10.
        steer = np.interp(shot.replay_seconds(ticks), d["time"], a)
    return ticks, steer


def quat(angle):
    return Gf.Quatd(float(np.cos(angle*.5)), Gf.Vec3d(*(c.AXIS*np.sin(angle*.5))))


def fixture(exe, path, ticks, steer):
    stage = Usd.Stage.CreateNew(str(path))
    stage.SetTimeCodesPerSecond(50)
    stage.SetFramesPerSecond(50)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(438)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    root = UsdGeom.Xform.Define(stage, c.ROOT).GetPrim()
    root.CreateAttribute("rig:assetId", Sdf.ValueTypeNames.Token).Set("W09_44")
    tires = root.GetVariantSets().AddVariantSet("tires")
    tires.AddVariant("dry")
    tires.SetVariantSelection("dry")
    shot.Camera.write(stage, None)
    for part in ("Halo", "Steering/Controls", "Helmet/Shell", "Helmet/Visor"):
        UsdGeom.Xform.Define(stage, c.CAB+"/"+part)
    wheel = UsdGeom.Xform.Define(stage, c.CAB+"/Steering")
    move = wheel.AddTranslateOp()
    spin = wheel.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
    for t, a in zip([Usd.TimeCode.Default(), *ticks.tolist()], np.r_[steer[0], steer]):
        move.Set(Gf.Vec3d(*c.COLUMN), t)
        spin.Set(quat(a), t)
    rig = Sdf.Layer.FindOrOpen(str(RECORDS / "carrig01/W09_44-rig.usd"))
    for side in ("L", "R"):
        suffix = "/Cockpit/Sleeve"+side
        old = rig.GetPrimAtPath("/Car"+suffix)
        arm = UsdGeom.Xform.Define(stage, c.ROOT+suffix)
        xf = arm.AddTransformOp()
        xf.Set(old.attributes["xformOp:transform"].default)
        for t in (0.,438.):
            xf.Set(Gf.Matrix4d(1.).SetTranslate(Gf.Vec3d(t,0.,0.)), t)
        for tag in ("rig:inboard", "rig:outboard"):
            arm.GetPrim().CreateAttribute(tag, Sdf.ValueTypeNames.Double3).Set(old.attributes[tag].default)
    for name, chunks in c.reference(exe, STRIDE):
        for i, (pos, norm, idx) in enumerate(chunks):
            mesh = UsdGeom.Mesh.Define(stage, c.CAB+"/"+name+f"/Geometry/probe_{i:04d}")
            mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(pos))
            mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(norm))
            mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
            mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(idx))
            mesh.CreateFaceVertexCountsAttr([3]*(len(idx)//3))
    assert stage.GetRootLayer().Save()


def projection(exe, before, after):
    with c.stream(exe, "projection", lift=0) as f:
        shell, wheel = [c.array(f, c.count(f)*3).reshape(-1, 3) for _ in range(2)]
    w, h = 1430., 804.
    result = {}
    for name, path in (("before", before), ("after", after)):
        stage = Usd.Stage.Open(str(path))
        assert stage.GetEndTimeCode() == 438 and stage.GetFramesPerSecond() == 50.
        assert stage.GetTimeCodesPerSecond() == 50. and stage.GetDefaultPrim().GetName() == "World"
        cam = UsdGeom.Camera.Get(stage, shot.CAM)
        focal = cam.GetFocalLengthAttr().Get()/cam.GetVerticalApertureAttr().Get()*h
        inv = np.asarray(cam.GetLocalTransformation().GetInverse())

        def project(points, prim, t):
            branch = stage.GetPrimAtPath(c.CAB+"/"+prim)
            pose = UsdGeom.Xformable(branch)
            x = np.asarray(pose.GetLocalTransformation(t)) if pose else np.eye(4)
            p = np.c_[points, np.ones(len(points))] @ x @ inv
            return np.column_stack([w/2+focal*p[:,0]/-p[:,2], h/2-focal*p[:,1]/-p[:,2]])

        hp = project(shell, "Helmet", 0.)
        hull = Delaunay(hp)
        result[name] = {"shell_top_y": round(float(hp[:,1].min()), 2)}
        for tick in (166, 340, 380):
            controls = project(wheel, "Steering", tick)
            on_screen = np.all((controls >= 0) & (controls < [w,h]), axis=1)
            visible = on_screen & (hull.find_simplex(controls) < 0)
            result[name][tick] = dict(in_frame_no_shell_pct=round(float(100*visible.mean()), 2),
                                      pivot_xy=project(np.zeros((1,3)), "Steering", tick)[0].round(2).tolist())
    assert result["after"][166]["in_frame_no_shell_pct"] > result["before"][166]["in_frame_no_shell_pct"]
    return result


def test(exe, quick):
    ticks, steer = signal()
    idx, err = c.select(exe, ticks, steer, .0008)
    print(f"Proxy: {len(ticks)} -> {len(idx)} poses; peak witness error {err*1000:.4f} mm", flush=True)
    if quick:
        selection = np.unique([0, np.argmax(steer), np.argmin(steer), *(np.searchsorted(ticks,[166,340,380])), len(ticks)-1])
        ticks, steer = ticks[selection], steer[selection]
    with tempfile.TemporaryDirectory(prefix="test-cabin-") as temp:
        src = Path(temp) / "base" / "onboard.usdc"
        dst = Path(temp) / "refit" / "onboard.usdc"
        src.parent.mkdir()
        dst.parent.mkdir()
        fixture(exe, src, ticks, steer)
        untouched = src.read_bytes()
        stats = c.bake(src, dst, _exe=exe, _stride=STRIDE)
        assert src.read_bytes() == untouched and stats["source"] == "../base/onboard.usdc"
        assert stats["meshes"] == 41 and stats["min_cuff_overlap_mm"] > 41.99
        try:
            c.bake(src, dst, _exe=exe, _stride=STRIDE)
        except FileExistsError:
            pass
        else:
            raise AssertionError("Overwrote an existing layer")
        stats["projection_1430x804"] = projection(exe, src, dst)
        print(json.dumps(stats, indent=2))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--quick", action="store_true")
    p.add_argument("--exe", type=Path)
    args = p.parse_args()
    if args.exe:
        test(args.exe.resolve(strict=True), args.quick)
    else:
        with zipfile.ZipFile(c.BUNDLE) as bundle:
            assert all(bundle.read(n) == (c.HERE.parent / "apex" / n).read_bytes() for n in c.SRC)
        with c.solver(packed=True) as helper:
            test(helper, args.quick)
