"""Relocate the Turn 1 Color Edition cabinet and only its own LED artwork.

An optional, stationary USD correction. The preferred input is the animated
SakhirDisplay.usda; the old static SakhirPilot.usda works for A/B isolation.
The pose is fitted to the clip, not a surveyed position. Never flatten.
"""
import argparse
from collections import Counter
import json
import os
from pathlib import Path
import sys

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt


TRACK = "/World/Track"
SIGNS = TRACK + "/Signage"
HOUSING = SIGNS + "/ColorEdition"
DISPLAY = TRACK + "/Display"
EDITION = DISPLAY + "/Edition"
PIT = DISPLAY + "/Pit"
ENTRY, DELTA = "SakhirBoards.usda", "BoardEdits.usdc"
MASK = Usd.StagePopulationMask([SIGNS, DISPLAY])
T = UsdGeom.Tokens
# bh_sign.cpp, editionFace() followed by the builder's lift() on T1.
OLD = np.array([738.9185181, 16.85857391, 4.775000095])
RIGHT = np.array([.9991612434, -.04095038772, 0.])
UP = np.array([0., 0., 1.])
EXPECTED = {"STEEL": 11*44, "PAINT": 44, "PLAIN": 2}
CENTER, YAW, SIZE = (761.10, 51.46, 4.62), -23.21, (24.74, 1.88)


def require(ok, message):
    if not ok:
        raise ValueError(message)


def relative(path, folder):
    p = Path(os.path.relpath(path, folder)).as_posix()
    return p if p.startswith("../") else "./"+p


def wrapper(original, path, strong=None):
    """Preserve root-only metadata, not the source layer's sublayer list."""
    require(original.is_file() and not os.path.lexists(path), f"Bad input or existing output: {path}")
    source = Sdf.Layer.FindOrOpen(str(original))
    layer = Sdf.Layer.CreateNew(str(path))
    for key in source.pseudoRoot.ListInfoKeys():
        if key not in ("subLayers", "subLayerOffsets"):
            layer.pseudoRoot.SetInfo(key, source.pseudoRoot.GetInfo(key))
    layer.subLayerPaths = [relative(x, path.parent) for x in ([strong] if strong else [])+[original]]
    # Keep an explicit Track spec so compose.py can also reference this root.
    Sdf.CreatePrimInLayer(layer, TRACK)
    return layer


def basis(r):
    r = r / np.linalg.norm(r)
    return np.stack((r, UP, np.cross(r, UP)))


SOURCE = basis(RIGHT)


def pose(center, yaw, size):
    require(np.isfinite([*center, yaw, *size]).all() and min(size) > 0, "Invalid panel parameters")
    a = np.radians(yaw)
    dest = basis(np.array((np.cos(a), np.sin(a), 0.)))
    # Feet are seated on bh_track.h's z=3 plateau, not a general height map.
    ends = center + np.array([[-1.], [1.]]) * dest[0] * size[0]/2
    require(np.all(ends[:, 0] > 706) and np.all(ends[:, 1] > -12) and
            np.all(ends[:, :2] < [859, 69]) and center[2]-size[1]/2 > 3.1,
            "Expected an upright board above the flat T1 pad")
    m = np.eye(4)
    m[:3, :3] = SOURCE.T @ np.diag([size[0]/22.25, size[1]/1.58, 1.]) @ dest
    m[3, :3] = center-OLD @ m[:3, :3]  # Gf uses row vectors
    return m, dest


def faces(mesh):
    counts = np.asarray(mesh.GetFaceVertexCountsAttr().Get())
    require(np.all(counts == 3), f"Non-triangular batch at {mesh.GetPath()}")
    return np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(len(counts), 3)


def select(xyz, tri):
    # All three vertices must be inside the cabinet's oriented envelope.
    # The deepest geometry is the 45 mm galvanized tube at 130 mm setback.
    r, z, n = ((xyz-OLD) @ SOURCE.T).T
    inside = ((np.abs(r) <= 11.126) & (z >= -1.141) & (z <= .791) &
              (n >= -.154) & (n <= .001))
    return inside[tri].all(axis=1)


def topology(mesh, tri):
    mesh.CreateFaceVertexCountsAttr().Set(Vt.IntArray.FromNumpy(np.full(len(tri), 3, np.int32)))
    mesh.CreateFaceVertexIndicesAttr().Set(Vt.IntArray.FromNumpy(tri.ravel()))


def assign(prim, m):
    xf = UsdGeom.Xformable(prim)
    require(xf and not xf.GetOrderedXformOps(), f"Unexpected pre-existing transform: {prim.GetPath()}")
    xf.AddTransformOp().Set(Gf.Matrix4d(m.tolist()))


def housing(stage, m):
    require(not stage.GetPrimAtPath(HOUSING), "Do not double-apply the cabinet correction")
    body = UsdGeom.Xform.Define(stage, HOUSING)
    assign(body.GetPrim(), m)
    changes, counts = [], Counter()
    for prim in stage.GetPrimAtPath(SIGNS+"/Geometry").GetChildren():
        mesh = UsdGeom.Mesh(prim)
        bounds = np.asarray(mesh.GetExtentAttr().Get())
        if bounds[1, 0] < 727 or bounds[0, 0] > 751 or bounds[1, 1] < 16 or bounds[0, 1] > 18:
            continue
        xyz, tri = np.asarray(mesh.GetPointsAttr().Get()), faces(mesh)
        which = select(xyz, tri)
        if not which.any():
            continue
        material = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()[0]
        finish = material.GetPrim().GetCustomDataByKey("bridge:finish")
        counts[finish] += int(which.sum())
        st = UsdGeom.PrimvarsAPI(prim).GetPrimvar("st")
        require(finish in EXPECTED and mesh.GetNormalsInterpolation() == T.vertex and
                st and not st.IsIndexed() and st.GetInterpolation() == T.vertex and
                not UsdGeom.Xformable(prim).GetOrderedXformOps(), f"Unexpected batch {prim.GetPath()}")
        match = tri[which]
        idx = np.unique(match)
        points = xyz[idx].copy()
        if finish == "STEEL":
            # The posts originally ended inside the rail, now they stand free.
            # Translate only their lower chamfer rings, keeping bevels intact.
            feet = points[:, 2] < OLD[2]-1.11
            require(feet.any(), "Missing feet")
            points[feet, 2] += (2.98-m[3, 2])/m[2, 2] - points[:, 2].min()
        new = UsdGeom.Mesh.Define(stage, HOUSING+"/"+prim.GetName())
        new.CreateSubdivisionSchemeAttr(mesh.GetSubdivisionSchemeAttr().Get())
        new.CreateOrientationAttr(mesh.GetOrientationAttr().Get())
        new.CreateDoubleSidedAttr(mesh.GetDoubleSidedAttr().Get())
        new.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points))
        new.CreateExtentAttr(Vt.Vec3fArray.FromNumpy(np.stack((points.min(0), points.max(0)))))
        new.CreateDisplayColorAttr(mesh.GetDisplayColorAttr().Get())
        new.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(np.asarray(mesh.GetNormalsAttr().Get())[idx]))
        new.SetNormalsInterpolation(T.vertex)
        coords = UsdGeom.PrimvarsAPI(new).CreatePrimvar("st", st.GetTypeName(), T.vertex)
        coords.Set(Vt.Vec2fArray.FromNumpy(np.asarray(st.Get())[idx]))
        topology(new, np.searchsorted(idx, match).astype(np.int32))
        UsdShade.MaterialBindingAPI.Apply(new.GetPrim()).Bind(material)
        # The shared source point, normal, st and material buffers are untouched.
        # Unlike holeIndices, these topology opinions work for non-subdiv RTX meshes.
        if which.all():
            mesh.CreateVisibilityAttr().Set(T.invisible)
        else:
            topology(mesh, tri[~which])
        changes.append(dict(batch=prim.GetName(), finish=finish, moved=len(match),
                            unchanged=int((~which).sum())))
    require(counts == EXPECTED, f"Cabinet identification failed: {counts}")
    return changes


def artwork(stage, m):
    old = stage.GetPrimAtPath(DISPLAY+"/Geometry")
    edition = stage.GetPrimAtPath(EDITION)
    if edition:
        require(stage.GetPrimAtPath(PIT) and UsdGeom.Imageable(old).ComputeVisibility() == T.invisible,
                "Expected animated pit and T1 panels with the frozen drawing hidden")
        assign(edition, m)
        return dict(animated=True, moved=[EDITION], fixed=[PIT])
    moved, fixed = [], []
    for prim in old.GetChildren():
        x = np.asarray(UsdGeom.Mesh(prim).GetPointsAttr().Get())[:, 0]
        if x.min() > 720:
            assign(prim, m)
            moved.append(str(prim.GetPath()))
        else:
            require(x.max() < 0, "Ambiguous static pit/T1 split")
            fixed.append(str(prim.GetPath()))
    require(len(moved) == 24 and len(fixed) == 2, "Unrecognized static snapshot")
    return dict(animated=False, moved=moved, fixed=fixed)


def verify_pose(stage, info, weather):
    require(not stage.GetCompositionErrors() and stage.GetDefaultPrim().GetPath() == "/World" and
            stage.GetTimeCodesPerSecond() == stage.GetFramesPerSecond() == 50 and
            UsdGeom.GetStageUpAxis(stage) == "Z" and UsdGeom.GetStageMetersPerUnit(stage) == 1,
            "Composition, scale or timebase error")
    require(stage.GetPrimAtPath(TRACK).GetVariantSet("weather").GetVariantSelection() == weather,
            f"Wrong weather: {weather}")
    m, dest = pose(info["center"], info["yaw"], info["size"])
    for path in [HOUSING]+info["art"]["moved"]+info["art"]["fixed"]:
        xf = UsdGeom.Xformable(stage.GetPrimAtPath(path))
        wanted = np.eye(4) if path in info["art"]["fixed"] else m
        require(xf and not xf.TransformMightBeTimeVarying() and
                np.allclose(np.asarray(xf.ComputeLocalToWorldTransform(0)), wanted, rtol=0, atol=1e-8),
                f"Incorrect pose at {path}")
    for item in info["housing"]:
        mesh = UsdGeom.Mesh.Get(stage, HOUSING+"/"+item["batch"])
        require(mesh and mesh.ComputeVisibility() == T.inherited and len(faces(mesh)) == item["moved"]
                and UsdShade.MaterialBindingAPI(mesh.GetPrim()).ComputeBoundMaterial()[0],
                f"Missing panel faces or material: {item}")
        points = np.asarray(mesh.GetPointsAttr().Get()) @ m[:3, :3] + m[3, :3]
        if item["finish"] == "PLAIN":
            q = (points-info["center"]) @ dest.T
            require(np.allclose(np.abs(q), [info["size"][0]/2, info["size"][1]/2, 0],
                                atol=.0002, rtol=0), "Face does not fit the intended corners")
        if item["finish"] == "STEEL":
            require(abs(points[:, 2].min()-2.98) < 1e-5, "Floating support")
    if info["art"]["animated"]:
        for frame, state in [(60, "Pirelli"), (75, "White"), (205, "DHL"),
                             (844, "Step_060"), (846, "Step_000"), (985, "Step_060"),
                             (1000, "Step_000")]:
            path = EDITION if state.startswith("Step_") else PIT
            prim = stage.GetPrimAtPath(path)
            require(prim.GetAttribute("display:drawing").Get(frame) == state and
                    UsdGeom.Imageable(prim.GetChild(state)).ComputeVisibility(frame) == T.inherited,
                    f"Wrong panel at frame {frame}")


def verify_split(before, after, changes):
    """Compare every original triangle, not just the new branch totals."""
    changed = {item["batch"] for item in changes}
    kept = 0
    for old in before.GetPrimAtPath(SIGNS+"/Geometry").GetChildren():
        src, dst = UsdGeom.Mesh(old), UsdGeom.Mesh.Get(after, old.GetPath())
        tri = faces(src)
        xyz = np.asarray(src.GetPointsAttr().Get())
        wanted = tri[~select(xyz, tri)] if old.GetName() in changed else tri
        if len(wanted):
            require(np.array_equal(wanted, faces(dst)) and
                    np.array_equal(xyz, np.asarray(dst.GetPointsAttr().Get())) and
                    dst.ComputeVisibility() == src.ComputeVisibility(), f"Modified neighbours: {old.GetPath()}")
        else:
            require(dst.ComputeVisibility() == T.invisible, f"Second cabinet: {old.GetPath()}")
        kept += len(wanted)
    return kept


def shots(pilots, folder, entry, info):
    sys.path.insert(0, str(Path(__file__).resolve().parents[3]/"setup/targets"))
    import camera_layer
    records = json.loads((pilots/"return/probe.json").read_text())
    require([r["weather"] for r in records] == ["dry", "wet"], "Expected two matched pilots")
    target = folder/"return/probe.json"
    require(not os.path.lexists(target), "Refusing to replace a prior probe")
    target.parent.mkdir(parents=True, exist_ok=True)
    for item in records:
        mode = item["weather"]
        name = "matched-"+mode+".usdc"
        require(item["path"] == name, "Unexpected shot convention")
        path = folder/name
        layer = wrapper(pilots/name, path)
        # Stronger explicit list, not additive; the prior track is not drawn twice.
        ref = relative(entry, folder)
        layer.GetPrimAtPath(TRACK).referenceList.explicitItems = [Sdf.Reference(ref, TRACK)]
        layer.Save()
        del layer
        stage = Usd.Stage.Open(str(path))
        verify_pose(stage, info, mode)
        camera_layer.verify(stage, pilots/"lenses.csv")
        require(bool(stage.GetPrimAtPath("/World/Spray")) == item["spray"] and
                all(stage.GetPrimAtPath("/World/Cars/"+key) for key in item["car_ids"]),
                f"Lost spray or chassis in {mode}")
        item.update(path=path.name, track=ref, linked_layers=len(stage.GetUsedLayers()),
                    size=path.stat().st_size, camera_checks=1094*3,
                    edition_pose="stationary", animated_boards=info["art"]["animated"])
        del stage
    target.write_text(json.dumps(records, indent=2, allow_nan=False)+"\n")
    return [dict(weather=i["weather"], path=i["path"], layers=i["linked_layers"],
                 camera_checks=i["camera_checks"]) for i in records]


def projected(stage, cam):
    """Screen-space diagnostics, never fed back into the asset or the renderer."""
    samples = {}
    for frame in (60, 74, 75, 204, 205, 230, 720, 742, 787, 818, 844, 846, 894,
                  960, 985, 1000, 1045, 1060):
        branch = PIT if frame < 306 else EDITION
        drawing = stage.GetPrimAtPath(branch).GetAttribute("display:drawing").Get(frame)
        root = stage.GetPrimAtPath(branch+"/"+drawing)
        require(UsdGeom.Imageable(root).ComputeVisibility(frame) == T.inherited, f"Hidden ad at {frame}")
        cache = UsdGeom.XformCache(Usd.TimeCode(frame))
        view = np.asarray(cache.GetLocalToWorldTransform(cam.GetPrim()))
        focal = cam.GetFocalLengthAttr().Get(frame)*1920/cam.GetHorizontalApertureAttr().Get()
        parts = []
        for prim in root.GetChild("Geometry").GetChildren():
            xyz = np.asarray(UsdGeom.Mesh(prim).GetPointsAttr().Get())
            # The title is the only lit geometry to the right of the face centre.
            # Use every point on the lit pit LED rectangle, not just its letters.
            if branch == EDITION and np.min((xyz-OLD) @ SOURCE[0]) <= 0:
                continue
            world = np.asarray(cache.GetLocalToWorldTransform(prim))
            parts.append(xyz @ world[:3, :3]+world[3, :3])
        delta = np.vstack(parts)-view[3, :3]
        local = delta @ view[:3, :3].T
        require(local[:, 2].max() < 0, f"Ad behind lens at {frame}")
        uv = [960., 540.] + local[:, :2]*[-focal, focal]/local[:, 2:]
        box = np.r_[uv.min(0), uv.max(0)]
        samples[str(frame)] = dict(state=drawing, region="pit" if branch == PIT else "title",
                                   xyxy=box.round(2).tolist())
    return samples


def reopen(track, out, pilots=None, shot_dir=None):
    """Read-only check in a new process after committing the sparse overrides."""
    info = json.loads((out/"boards.json").read_text())
    entry = out/ENTRY
    stage = Usd.Stage.OpenMasked(str(entry), MASK)
    require(info["ok"] and list(stage.GetRootLayer().subLayerPaths) ==
            ["./"+DELTA, relative(track, out)] and stage.GetRootLayer().GetPrimAtPath(TRACK),
            "Track entry is not a portable sparse wrapper")
    kept = verify_split(Usd.Stage.OpenMasked(str(track), MASK), stage, info["housing"])
    require(kept == info["unchanged_signage_triangles"], "Neighbour face count changed")
    for mode in ("dry", "wet"):
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            stage.GetPrimAtPath(TRACK).GetVariantSet("weather").SetVariantSelection(mode)
        verify_pose(stage, info, mode)
    result = dict(unchanged_signage_triangles=kept, weather=["dry", "wet"], shots=[])
    if pilots:
        sys.path.insert(0, str(Path(__file__).resolve().parents[3]/"setup/targets"))
        import camera_layer
        records = json.loads((shot_dir/"return/probe.json").read_text())
        require([i["weather"] for i in records] == ["dry", "wet"], "Unexpected pilot order")
        for item in records:
            file = shot_dir/item["path"]
            shot = Usd.Stage.Open(str(file))
            layer = shot.GetRootLayer()
            refs = list(layer.GetPrimAtPath(TRACK).referenceList.GetAppliedItems())
            require(refs == [Sdf.Reference(relative(entry, shot_dir), TRACK)] and
                    list(layer.subLayerPaths) == [relative(pilots/item["path"], shot_dir)],
                    f"Unexpected shot linkage: {file}")
            verify_pose(shot, info, item["weather"])
            camera_layer.verify(shot, pilots/"lenses.csv")
            if info["art"]["animated"]:
                boxes = projected(shot, UsdGeom.Camera.Get(shot, camera_layer.PATH))
                require(result.setdefault("projected_xyxy_1080p_before_occlusion", boxes) == boxes,
                        "Different housing or lens across weather")
            result["shots"].append(dict(weather=item["weather"], camera_checks=1094*3,
                                        size=file.stat().st_size, layers=len(shot.GetUsedLayers())))
            del shot, layer
    result["ok"] = True
    return result


def build(track, out, center=CENTER, yaw=YAW, size=SIZE, pilots=None, shot_dir=None):
    require(track.is_file() and not os.path.lexists(out), "Use an existing track and a new output")
    require(bool(pilots) == bool(shot_dir), "Use --pilots and --shot-dir together")
    matrix, _ = pose(center, yaw, size)
    out.mkdir(parents=True)
    entry = out/ENTRY
    delta = Sdf.Layer.CreateNew(str(out/DELTA))
    layer = wrapper(track, entry, out/DELTA)
    stage = Usd.Stage.OpenMasked(layer, MASK)
    require(stage and not stage.GetCompositionErrors(), "Cannot compose the source board")
    info = dict(source=relative(track, out), entry=ENTRY, usd=Usd.GetVersion(),
                center=list(center), yaw=yaw, size=list(size), local_to_world=matrix.tolist())
    with Usd.EditContext(stage, delta):
        info["housing"] = housing(stage, matrix)
        info["art"] = artwork(stage, matrix)
    delta.Save()
    layer.Save()
    del delta, layer, stage
    stage = Usd.Stage.OpenMasked(str(entry), MASK)
    info["unchanged_signage_triangles"] = verify_split(Usd.Stage.OpenMasked(str(track), MASK),
                                                      stage, info["housing"])
    for mode in ("dry", "wet", "dry"):
        verify_pose(stage, info, mode)
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            stage.GetPrimAtPath(TRACK).GetVariantSet("weather").SetVariantSelection(
                "wet" if mode == "dry" else "dry")
    info.update(override_bytes=(out/DELTA).stat().st_size, shots=[])
    if pilots:
        info["shots"] = shots(pilots, shot_dir, entry, info)
    info["ok"] = True
    (out/"boards.json").write_text(json.dumps(info, indent=2, allow_nan=False)+"\n")
    return info


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--track", type=Path, required=True)
    cli.add_argument("--out", type=Path, required=True)
    cli.add_argument("--center", nargs=3, type=float, default=CENTER)
    cli.add_argument("--yaw", type=float, default=YAW, help="Right tangent yaw in degrees from +X")
    cli.add_argument("--size", nargs=2, type=float, default=SIZE, metavar=("WIDTH", "HEIGHT"))
    cli.add_argument("--pilots", type=Path)
    cli.add_argument("--shot-dir", type=Path)
    cli.add_argument("--verify-only", action="store_true")
    arg = cli.parse_args()
    require(bool(arg.pilots) == bool(arg.shot_dir), "Use --pilots and --shot-dir together")
    opts = dict(track=arg.track.absolute(), out=arg.out.absolute(),
                pilots=arg.pilots.absolute() if arg.pilots else None,
                shot_dir=arg.shot_dir.absolute() if arg.shot_dir else None)
    report = reopen(**opts) if arg.verify_only else build(**opts, center=arg.center,
                                                         yaw=arg.yaw, size=arg.size)
    print(json.dumps(report, allow_nan=False), flush=True)
