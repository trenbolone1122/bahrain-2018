"""Bake the W09 #44 onboard refit on a fresh binary layer, not the asset.

    python cars/cabin.py old/onboard.usda new/onboard.usdc --report new/cabin.json

No camera, exterior, controls, material, tire, track or other car changes.
The source must already compose the dry shot and its animated steering ops.
Only an in-memory population mask is used for baking; the resulting stage
opens normally, with the whole race and timeline inherited by sublayer.

The solver reads apex/ directly, or its small text-only source bundle made
with "python cars/cabin.py --pack" for a worker mounting just cars/ and setup/.
"""
from __future__ import annotations

import argparse
from contextlib import contextmanager
import json
import os
from pathlib import Path
import struct
import subprocess as sp
import tempfile
import zipfile

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, Vt

if __package__:
    from .spec import COLUMN, COLUMN_AXIS
else:
    from spec import COLUMN, COLUMN_AXIS


HERE = Path(__file__).resolve().parent
ROOT = "/World/Cars/W09_44"
CAB = ROOT + "/Cockpit"
PARTS = ("Column", "HarnessAndSuit", "Steering/GloveL", "SleeveL", "Steering/GloveR", "SleeveR")
SRC = ("scene.h", "scene.cpp", "wheel_mount.h", "pilot.cpp", "pilot_rig.h",
       "driver_head.h", "wrist_lab/pilot_sleeve.h", "glove_cuff.h", "cockpit.cpp",
       "cockpit_parts.h", "livery_art.h", "bh_camera.h", "optix_api.h")
BUNDLE = HERE / "cabin_sources.zip"
LIFT = -.140
TARGET = Gf.Vec3d(*COLUMN) + Gf.Vec3d(0, 0, LIFT)
AXIS = np.array(COLUMN_AXIS)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def pack():
    """Transport only the unedited source dependencies, never original assets."""
    with zipfile.ZipFile(BUNDLE, "x") as z:
        for name in SRC:
            z.writestr(zipfile.ZipInfo(name), (HERE.parent / "apex" / name).read_bytes(),
                       compress_type=zipfile.ZIP_DEFLATED, compresslevel=9)
    print(BUNDLE, BUNDLE.stat().st_size)


@contextmanager
def solver(*, packed=False):
    with tempfile.TemporaryDirectory(prefix="bh-cabin-") as temp:
        work = Path(temp)
        apex = HERE.parent / "apex"
        if packed or not all((apex / f).is_file() for f in SRC):
            apex = work / "apex"
            with zipfile.ZipFile(BUNDLE) as z:
                require(tuple(z.namelist()) == SRC, "Unexpected cabin source bundle")
                for name in SRC:
                    path = apex / name
                    path.parent.mkdir(exist_ok=True, parents=True)
                    path.write_bytes(z.read(name))
        exe = work / "cabin"
        sp.run(["g++", "-std=c++17", "-O2", "-pipe", "-ffp-contract=off", "-pthread",
                "-fdata-sections", "-ffunction-sections", "-Wl,--gc-sections", "-I", str(apex),
                "-I", str(HERE.parent / "setup/bridge"), "-I", str(HERE), str(HERE / "cabin.cpp"),
                str(apex / "scene.cpp"), "-o", str(exe)], check=True)
        yield exe


@contextmanager
def stream(exe, mode, data=b"", stride=1, lift=LIFT):
    # The helper consumes its whole request before writing anything. The
    # potentially large replies are read one *mesh*, not one file, at a time.
    with sp.Popen([str(exe), mode, str(stride)], stdin=sp.PIPE, stdout=sp.PIPE,
                  env=dict(os.environ, WHEEL_Z=str(lift))) as process:
        try:
            with process.stdin:
                process.stdin.write(data)
            yield process.stdout
            require(not process.stdout.read(1), f"Unexpected {mode} data")
            if process.wait():
                raise RuntimeError(f"{mode} failed with code {process.returncode}")
        except BaseException:
            if process.poll() is None:
                process.kill()
            raise


def array(f, n, dtype="<f"):
    a = f.read(n * 4)
    require(len(a) == n * 4, f"Short cabin stream: expected {n*4}, received {len(a)}")
    return np.frombuffer(a, dtype=dtype)


def count(f):
    return int(array(f, 1, "<I")[0])


def encode(values):
    return struct.pack("<I", len(values)) + np.asarray(values, "<f").tobytes()


def angle(q):
    w, xyz = q.GetReal(), np.asarray(q.GetImaginary())
    d = xyz @ AXIS
    require(np.linalg.norm(xyz - AXIS*d) < 1e-6 and abs(w*w+d*d - 1) < 1e-6,
            "Steering changed axis or lost normalization")
    return 2 * np.arctan2(d, w)


def select(exe, ticks, values, tolerance):
    """Subdivide until every measured joint, cuff and finger witness fits."""
    with stream(exe, "landmarks", encode(values)) as f:
        n = count(f)
        y = array(f, len(ticks)*n*3).reshape(len(ticks), n, 3).astype(float)
    require(np.isfinite(y).all(), "Nonfinite arm pose")
    keep = {0, len(ticks)-1}
    stack = [(0, len(ticks)-1)]
    worst = 0.
    while stack:
        lo, hi = stack.pop()
        if hi-lo < 2:
            continue
        u = ((ticks[lo+1:hi]-ticks[lo])/(ticks[hi]-ticks[lo]))[:, None, None]
        diff = y[lo+1:hi] - (y[lo] + u*(y[hi]-y[lo]))
        error = np.linalg.norm(diff, axis=-1).max(axis=1)
        peak = int(np.argmax(error))
        if error[peak] > tolerance or abs(values[hi]-values[lo]) > np.deg2rad(6):
            mid = lo + 1 + peak
            if error[peak] <= tolerance:
                mid = (lo+hi)//2
            keep.add(mid)
            stack.extend([(lo, mid), (mid, hi)])
        else:
            worst = max(worst, float(error[peak]))
    return sorted(keep), worst


def reference(exe, stride=1):
    """Read data in bridge block order. QA fixtures can sample whole triangles."""
    with stream(exe, "bind", stride=stride, lift=0) as f:
        for name in PARTS:
            blocks = []
            for _ in range(count(f)):
                nf, nv = count(f), count(f)
                points, normals = array(f, 6*nv).reshape(2, nv, 3)
                index = array(f, 3*nf, "<i")
                blocks.append((points, normals, index))
            yield name, blocks


def bind(stage, exe, stride):
    """Prove the regeneration really corresponds to this capture, corner by corner."""
    meshes, request, errors = [], bytearray(), []
    for name, blocks in reference(exe, stride):
        geo = stage.GetPrimAtPath(CAB + "/" + name + "/Geometry")
        require(geo, f"Missing geometry for {name}")
        children = sorted((p for p in geo.GetChildren() if p.IsA(UsdGeom.Mesh)),
                          key=lambda p: int(p.GetName().rsplit("_", 1)[1]))
        require(len(children) == len(blocks), f"{name}: mismatched geometry blocks")
        request.extend(struct.pack("<I", len(blocks)))
        section = []
        for prim, (points, normals, index) in zip(children, blocks):
            mesh = UsdGeom.Mesh(prim)
            pos, norm, faces = mesh.GetPointsAttr(), mesh.GetNormalsAttr(), mesh.GetFaceVertexIndicesAttr()
            require(not (pos.GetNumTimeSamples() or norm.GetNumTimeSamples() or faces.GetNumTimeSamples()),
                    f"{prim.GetPath()}: source is already deformed")
            require(mesh.GetNormalsInterpolation() == UsdGeom.Tokens.vertex, "Expected vertex normals")
            actual_index = np.asarray(faces.Get())
            actual_pos, actual_norm = np.asarray(pos.Get()), np.asarray(norm.Get())
            require(len(actual_index) == len(index) and actual_pos.shape == actual_norm.shape,
                    f"{prim.GetPath()}: changed topology")
            pe = float(np.max(np.abs(actual_pos[actual_index]-points[index])))
            ne = float(np.max(np.abs(actual_norm[actual_index]-normals[index])))
            require(pe < 1.e-5 and ne < .0005,
                    f"{prim.GetPath()}: changed bind pose; point/normal mismatch {pe:g}/{ne:g}")
            errors.append(pe)
            ids = np.full(len(actual_pos), len(index), dtype="<I")
            np.minimum.at(ids, actual_index, np.arange(len(index), dtype="<I"))
            require(int(ids.max()) < len(index), "Unreferenced source vertex")
            request.extend(struct.pack("<II", len(index)//3, len(ids)))
            request.extend(ids.tobytes())
            section.append((mesh, len(ids)))
        meshes.append(section)
    return meshes, request, max(errors)


def write_meshes(f, meshes, tc):
    for section in meshes:
        for mesh, size in section:
            data = array(f, size*6).reshape(2, size, 3)
            require(np.isfinite(data).all(), f"Nonfinite posed vertex {mesh.GetPath()}")
            bounds = np.stack([data[0].min(0), data[0].max(0)])
            for attr, values in ((mesh.GetPointsAttr(), data[0]), (mesh.GetNormalsAttr(), data[1]),
                                 (mesh.GetExtentAttr(), bounds)):
                require(attr.Set(Vt.Vec3fArray.FromNumpy(values), tc), f"Cannot write {attr.GetPath()}")


def refit(stage, exe, error_mm=.8, *, _stride=1):
    car, cam = (stage.GetPrimAtPath(p) for p in (ROOT, ROOT+"/ReplayCam"))
    require(car and not car.IsInstance() and car.GetAttribute("rig:assetId").Get() == "W09_44",
            "Expected the reference to the prepared W09_44")
    require(car.GetVariantSet("tires").GetVariantSelection() == "dry", "Expected dry onboard")
    require(cam and cam.IsA(UsdGeom.Camera), "Missing car-parented ReplayCam")
    require(stage.GetEditTarget().GetLayer() == stage.GetRootLayer() and
            len(stage.GetRootLayer().subLayerPaths) == 1 and not stage.GetRootLayer().rootPrims,
            "Use only a new empty jacket with one sublayer")
    require(.1 <= error_mm <= 1.5, "Choose a landmark tolerance from .1 to 1.5 mm")
    for path in ("Halo", "Helmet/Shell", "Helmet/Visor", "Steering/Controls"):
        require(stage.GetPrimAtPath(CAB+"/"+path), "Missing "+path)
    wheel = stage.GetPrimAtPath(CAB + "/Steering")
    orient, translate = (wheel.GetAttribute("xformOp:"+k) for k in ("orient", "translate"))
    require(list(wheel.GetAttribute("xformOpOrder").Get()) == ["xformOp:translate", "xformOp:orient"],
            "Unexpected steering pivot ops")
    ticks = np.asarray(orient.GetTimeSamples())
    require(len(ticks) > 1 and ticks[0] <= stage.GetStartTimeCode() and
            ticks[-1] >= stage.GetEndTimeCode(), "Steering samples do not span shot")
    times = [Usd.TimeCode.Default(), *ticks.tolist()]
    require(np.max(np.abs(np.array([translate.Get(t) for t in times])-np.array(COLUMN))) < 1.e-6,
            "Expected the unmodified z=.697 m mount")
    quats = [orient.Get(t) for t in times]
    angles = np.array([angle(q) for q in quats])
    keep, max_error = select(exe, ticks, angles[1:], error_mm*.001)
    samples = [0] + [1+i for i in keep]
    meshes, mapping, bind_error = bind(stage, exe, _stride)
    print(f"Validated {sum(map(len,meshes))} meshes. "
          f"{len(keep)} adaptive poses/{len(ticks)} controls, plus default.", flush=True)

    # The anonymous sculpt and visor remain a single rigid assembly. Parent
    # over-specs may be typeless when all source meshes are in nested branches.
    helmet = stage.GetPrimAtPath(CAB + "/Helmet")
    if not UsdGeom.Xformable(helmet):
        require(helmet.GetTypeName() in ("", "Scope"), "Unexpected helmet parent")
        helmet.SetTypeName("Xform")
    head = UsdGeom.Xformable(helmet)
    require(not head.GetOrderedXformOps(), "Helmet is already displaced")
    head.AddTranslateOp(opSuffix="seatFit").Set(Gf.Vec3d(0, 0, LIFT))
    # Don't re-key the controls. Their original sampled rotation stays intact.
    translate.Set(TARGET)
    for side in ("L", "R"):
        arm = stage.GetPrimAtPath(CAB + "/Sleeve" + side)
        xf = UsdGeom.Xformable(arm)
        require(list(arm.GetAttribute("xformOpOrder").Get()) == ["xformOp:transform"],
                f"{side}: unexpected old sleeve motion")
        xf.ClearXformOpOrder()  # supersede the shoulder-to-wrist preview stretch
        xf.AddTranslateOp(opSuffix="seatFit").Set(TARGET)
        spin = xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble, "seatFit")
        for t, q in zip(times, quats):
            spin.Set(q, t)
        for tag in ("rig:inboard", "rig:outboard"):
            marker = arm.GetAttribute(tag)
            require(marker, f"{side}: missing sleeve bind marker")
            marker.Set(marker.Get() + Gf.Vec3d(0, 0, LIFT))

    with stream(exe, "pose", encode(angles[samples])+mapping, _stride) as f:
        write_meshes(f, meshes[:2], Usd.TimeCode.Default())
        for i, j in enumerate(samples):
            write_meshes(f, meshes[2:], times[j])
            if (i+1) % 40 == 0:
                print("Baked", i+1, "of", len(samples), flush=True)
        length_error, overlap, ratio = map(float, array(f, 3))
    require(tuple(orient.GetTimeSamples()) == tuple(ticks) and
            all(orient.Get(t) == q for t, q in zip(times, quats)), "Changed wheel rotation")
    pivot_error = max((translate.Get(t)-TARGET).GetLength() for t in times)
    require(pivot_error < 1.e-7, "A weaker animated mount is still active")
    return dict(source_keys=len(ticks), pose_keys=len(keep), default_pose=True,
                shift_m=LIFT, pivot_m=list(TARGET), pivot_error_m=pivot_error,
                upper_arm_m=.318, forearm_m=.258, max_length_error_mm=length_error*1000,
                max_bind_error_mm=bind_error*1000, min_cuff_overlap_mm=overlap*1000,
                max_inner_radius_fraction=ratio, max_witness_error_mm=max_error*1000,
                steer_deg=np.rad2deg([angles.min(), angles.max()]).tolist(),
                moving_vertices=sum(n for section in meshes[2:] for _, n in section),
                meshes=sum(map(len, meshes)), camera=str(cam.GetPath()))


def stage_for(layer):
    mask = Usd.StagePopulationMask()
    mask.Add(ROOT)
    stage = Usd.Stage.OpenMasked(layer, mask)
    require(stage and not stage.GetCompositionErrors(), f"Cannot compose {layer}")
    return stage


def check(stage, stats):
    """Validate the active layer after reopening, without flattening the race."""
    layer = stage.GetRootLayer()
    for path in ("Halo", "SeatAndCoaming", "MirrorL", "MirrorR", "Steering/Controls",
                 "Helmet/Shell", "Helmet/Visor"):
        require(not layer.GetPrimAtPath(CAB+"/"+path), f"Unintended edit to {path}")
    require(not layer.GetPrimAtPath(ROOT+"/ReplayCam"), "Overrode replay camera")
    require(not layer.GetPropertyAtPath(CAB+"/Steering.xformOp:orient"), "Overrode steering")
    steer = UsdGeom.Xformable(stage.GetPrimAtPath(CAB+"/Steering"))
    probes = [0., 166., 340., 380., float(stage.GetEndTimeCode())]
    for side in ("R","L"):
        arm = UsdGeom.Xformable(stage.GetPrimAtPath(CAB+"/Sleeve"+side))
        for t in probes:
            a = np.asarray(arm.GetLocalTransformation(t))
            b = np.asarray(steer.GetLocalTransformation(t))
            require(np.max(abs(a-b)) < 1.e-7, "Sleeve and glove are not in one rotating frame")
    for name in PARTS[2:]:
        for child in stage.GetPrimAtPath(CAB+"/"+name+"/Geometry").GetChildren():
            if child.IsA(UsdGeom.Mesh):
                for attr in ("points", "normals", "extent"):
                    require(child.GetAttribute(attr).GetNumTimeSamples() == stats["pose_keys"],
                            f"Lost animation at {child.GetPath()}.{attr}")


def bake(source, output, error_mm=.8, *, _exe=None, _stride=1):
    """The public API. Arguments with an underscore are for the CPU fixture only."""
    src = Path(source).resolve(strict=True)
    dst = Path(output).absolute()
    if os.path.lexists(dst):
        raise FileExistsError(f"Refusing to replace {dst}")
    dst = dst.parent.resolve(strict=True) / dst.name
    require(dst.suffix == ".usdc", "Use .usdc to avoid a huge ASCII layer")
    if _exe is None:
        with solver() as exe:
            return bake(src, dst, error_mm, _exe=exe)
    base = Sdf.Layer.FindOrOpen(str(src))
    rel = os.path.relpath(src, dst.parent).replace(os.sep, "/")
    layer = Sdf.Layer.CreateNew(str(dst))
    try:
        for key in ("defaultPrim", "framesPerSecond", "timeCodesPerSecond", "startTimeCode",
                    "endTimeCode", "upAxis", "metersPerUnit", "kilogramsPerUnit", "renderSettingsPrimPath"):
            if base.pseudoRoot.HasInfo(key):
                layer.pseudoRoot.SetInfo(key, base.pseudoRoot.GetInfo(key))
        layer.subLayerPaths = [rel if rel.startswith("../") else "./"+rel]
        stage = stage_for(layer)
        stats = refit(stage, _exe, error_mm, _stride=_stride)
        require(not stage.GetCompositionErrors() and layer.Save(), f"Could not write {dst}")
        del stage, layer
        check(stage_for(str(dst)), stats)
        stats.update(source=rel, output_bytes=dst.stat().st_size, checked=True)
        return stats
    except BaseException:
        dst.unlink(missing_ok=True)
        raise


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("source", type=Path, nargs="?")
    p.add_argument("output", type=Path, nargs="?")
    p.add_argument("--error-mm", type=float, default=.8)
    p.add_argument("--report", type=Path)
    p.add_argument("--pack", action="store_true")
    args = p.parse_args()
    if args.pack:
        return pack()
    if not args.source or not args.output:
        p.error("expected source and output")
    if args.report and os.path.lexists(args.report):
        raise FileExistsError(args.report)
    result = json.dumps(bake(args.source, args.output, args.error_mm), indent=2)
    if args.report:
        with args.report.open("x") as f:
            f.write(result+"\n")
    print(result, flush=True)


if __name__ == "__main__":
    main()
