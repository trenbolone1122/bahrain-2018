"""Convert one physical spray cache to editable, time-sampled USD in metres.

Constant-topology octahedral parcels are the default RTX path. --points
exports native USD Points plus IDs, widths and velocities for other tools.
This conversion is deliberately independent of Warp and the physics SDK.
"""

import argparse
import heapq
import json
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt

NAMES = ("Fan", "Mist")
BASE = "/World/Spray"
FACES = np.array([0,2,4, 2,1,4, 1,3,4, 3,0,4,
                  2,0,5, 1,2,5, 3,1,5, 0,3,5], np.int32)


def material(stage, label, rgb, opacity):
    mat = UsdShade.Material.Define(stage, BASE + "/Looks/" + label)
    shader = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild("Surface"))
    shader.CreateIdAttr("UsdPreviewSurface")
    for prop, typ, value in (
        ("diffuseColor", Sdf.ValueTypeNames.Color3f, Gf.Vec3f(*rgb)),
        ("emissiveColor", Sdf.ValueTypeNames.Color3f, Gf.Vec3f(.010, .015, .022)),
        ("roughness", Sdf.ValueTypeNames.Float, .37 if label == "Fan" else .78),
        ("metallic", Sdf.ValueTypeNames.Float, 0.),
        ("ior", Sdf.ValueTypeNames.Float, 1.333),
        ("opacity", Sdf.ValueTypeNames.Float, float(opacity))):
        shader.CreateInput(prop, typ).Set(value)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def as_vecs(v):
    return Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(v, dtype=np.float32).reshape(-1, 3))


def unit(v):
    return v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1.e-10)


def parcels(point, v, diameter, stretch):
    """Six distinct world vertices per representative packet, major axis along v."""
    half = diameter[:, None] * .5
    speed = np.linalg.norm(v, axis=1, keepdims=True)
    a = np.where(speed > .001, unit(v), np.array([1, 0, 0], np.float32))
    ref = np.zeros_like(a)
    ref[:, 2] = 1.
    ref[np.abs(a[:, 2]) > .96] = (0., 1., 0.)
    b = unit(np.cross(ref, a))
    c = np.cross(a, b)
    a *= half + np.minimum(speed * stretch, .060)
    b *= half
    c *= half
    return point[:, None, :] + np.stack((a, -a, b, -b, c, -c), axis=1)


class Topology:
    """Interval colouring by physical ID, never by transient array index.

    Keep a collapsed point sample on either side of every particle. A recycled
    slot therefore interpolates between two zero-area shapes, never between
    two distant live parcels. Surviving particles retain the same six vertices.
    """
    def __init__(self, cache, frame_of_row, kind, fraction):
        row = np.flatnonzero(cache["kind"] == kind)
        ids, first, inv, counts = np.unique(cache["ids"][row], return_index=True,
                                             return_inverse=True, return_counts=True)
        inv = inv.ravel()
        if not len(ids):
            raise ValueError(f"No samples for {NAMES[kind]}")
        begin = frame_of_row[row[first]]
        end = begin + counts - 1
        last = np.zeros(len(ids), dtype=np.int64)
        np.maximum.at(last, inv, frame_of_row[row])
        if not np.array_equal(end, last):
            raise ValueError("A particle is duplicated or disappears and reappears in the cache")
        keep = np.random.Generator(np.random.PCG64(8104+kind)).random(len(ids)) < fraction
        if not keep.any():
            raise ValueError("Retention too small; no particles left")
        busy, free, capacity = [], [], 0
        assignment = np.full(len(ids), -1, np.int32)
        for j in np.argsort(begin, kind="stable"):
            if not keep[j]:
                continue
            while busy and busy[0][0] + 3 <= begin[j]:
                _, slot = heapq.heappop(busy)
                heapq.heappush(free, slot)
            if free:
                slot = heapq.heappop(free)
            else:
                slot = capacity
                capacity += 1
            assignment[j] = slot
            heapq.heappush(busy, (end[j], slot))
        ok = keep[inv]
        self.rows = row[ok]
        self.slots = assignment[inv[ok]]
        fi = frame_of_row[self.rows]
        self.birth = fi == begin[inv[ok]]
        self.death = fi == end[inv[ok]]
        self.capacity = capacity
        self.kept = int(keep.sum())
        self.offsets = np.r_[0, np.cumsum(np.bincount(fi, minlength=len(cache["frame"])))]

    def span(self, i):
        return slice(self.offsets[i], self.offsets[i+1])

    def geometry(self, cache, i, scale, stretch):
        sl = self.span(i)
        row = self.rows[sl]
        points = cache["points"]
        dest = np.empty((self.capacity, 6, 3), np.float32)
        dest[:] = points[row[0]] if len(row) else 0.
        # Collapse to first/last actual position, not a place off screen.
        for neighbour, mask in ((i-1, self.death), (i+1, self.birth)):
            if 0 <= neighbour < len(self.offsets)-1:
                other = self.span(neighbour)
                relevant = mask[other]
                source = self.rows[other][relevant]
                dest[self.slots[other][relevant]] = points[source, None, :]
        dest[self.slots[sl]] = parcels(points[row], cache["velocities"][row],
                                        cache["widths"][row] * scale, stretch)
        return dest.reshape(-1, 3)


def as_layer(stage, cache, opt):
    frames = cache["frame"]
    fi = np.repeat(np.arange(len(frames), dtype=np.int32), np.diff(cache["offsets"]))
    if len(fi) != len(cache["points"]):
        raise ValueError("Inconsistent sparse offsets")
    fps = float(cache["fps"])
    # A skipped piece of race time is a cut, not a change in velocity. Keep
    # each side's half-shutter on its own local clock. These extra mesh keys
    # do not change the integer output frame IDs or the main 50 Hz timeline.
    skipped = np.flatnonzero(np.diff(cache["t"]) > 1.5/fps)
    guards = {}
    for i in skipped:
        guards.setdefault(i, []).append(float(frames[i]) + .499999)
        guards.setdefault(i+1, []).append(float(frames[i+1]) - .5)
    stage.SetFramesPerSecond(fps)
    stage.SetTimeCodesPerSecond(fps)
    stage.SetStartTimeCode(float(frames[0]))
    stage.SetEndTimeCode(float(frames[-1]))
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    root = UsdGeom.Xform.Define(stage, BASE).GetPrim()
    root.SetCustomDataByKey("effect", "wet-only physical spray parcels; world metres; dry car trajectories")
    UsdGeom.Scope.Define(stage, BASE + "/Looks")
    info = dict(fps=fps, frame_start=int(frames[0]), frame_end=int(frames[-1]),
                frames=len(frames), time_samples=len(frames)+2*len(skipped),
                cut_guard_after_frames=frames[skipped].tolist(),
                mode="Points" if opt.points else "Mesh",
                scale=opt.scale, fraction=opt.fraction, stretch_s=opt.stretch,
                fan_opacity=opt.fan_opacity, mist_opacity=opt.mist_opacity)
    for k, label in enumerate(NAMES):
        layout = Topology(cache, fi, k, opt.fraction)
        path = BASE + "/" + label
        mat = material(stage, label, (.79,.88,.98) if not k else (.71,.79,.86),
                       opt.mist_opacity if k else opt.fan_opacity)
        if opt.points:
            obj = UsdGeom.Points.Define(stage, path)
            obj.SetWidthsInterpolation(UsdGeom.Tokens.vertex)
        else:
            obj = UsdGeom.Mesh.Define(stage, path)
            indices = np.arange(layout.capacity, dtype=np.int32)[:, None]*6 + FACES
            obj.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(indices.size//3, 3, np.int32)))
            obj.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(indices.ravel()))
            obj.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
            obj.CreateDoubleSidedAttr(False)
        UsdShade.MaterialBindingAPI.Apply(obj.GetPrim()).Bind(mat)
        positions = obj.GetPointsAttr()
        extents = obj.GetExtentAttr()
        for i, frame in enumerate(frames):
            sl = layout.span(i)
            row = layout.rows[sl]
            padding = 0.
            if opt.points:
                p = cache["points"][row]
                ids = cache["ids"][row].astype(np.int64)
                widths = cache["widths"][row] * opt.scale
                padding = float(widths.max(initial=0))*.5
            else:
                p = layout.geometry(cache, i, opt.scale, opt.stretch)
            for tc in sorted([float(frame), *guards.get(i, [])]):
                xyz = p
                if tc != float(frame):
                    xyz = p.copy()
                    delta = cache["velocities"][row] * ((tc - float(frame))/fps)
                    if opt.points:
                        xyz += delta
                    else:
                        xyz.reshape(-1, 6, 3)[layout.slots[sl]] += delta[:, None, :]
                if opt.points:
                    obj.GetWidthsAttr().Set(Vt.FloatArray.FromNumpy(widths.astype(np.float32)), tc)
                    obj.GetIdsAttr().Set(Vt.Int64Array.FromNumpy(ids), tc)
                    obj.GetVelocitiesAttr().Set(as_vecs(cache["velocities"][row]), tc)
                if not np.isfinite(xyz).all():
                    raise ValueError(f"Nonfinite vertices in {path} at {tc}")
                extent = ([xyz.min(axis=0)-padding, xyz.max(axis=0)+padding]
                          if len(xyz) else np.zeros((2, 3)))
                positions.Set(as_vecs(xyz), tc)
                extents.Set(as_vecs(extent), tc)
        info[label] = dict(kept_ids=layout.kept, parcel_samples=len(layout.rows),
                           max_active=int(np.max(np.diff(layout.offsets))),
                           fixed_slots=None if opt.points else layout.capacity)
    return info


def verify(stage, info):
    if (not stage or UsdGeom.GetStageMetersPerUnit(stage) != 1.
            or UsdGeom.GetStageUpAxis(stage) != "Z"
            or stage.GetTimeCodesPerSecond() != info["fps"]):
        raise ValueError("Unit or clock mismatch")
    for label in NAMES:
        prim = stage.GetPrimAtPath(BASE + "/" + label)
        if not prim or prim.GetTypeName() != info["mode"]:
            raise ValueError(f"Missing or mistyped {label}")
        material_obj, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
        if not material_obj or not material_obj.ComputeSurfaceSource()[0]:
            raise ValueError("Missing PreviewSurface material")
        points = prim.GetAttribute("points")
        if points.GetNumTimeSamples() != info["time_samples"]:
            raise ValueError("Lost USD time samples")
        for tc in (info["frame_start"], (info["frame_start"]+info["frame_end"])//2,
                   info["frame_end"]):
            p = np.asarray(points.Get(float(tc)))
            if not np.isfinite(p).all():
                raise ValueError("Invalid USD point values")
            if info["mode"] == "Mesh" and len(p) != 6*info[label]["fixed_slots"]:
                raise ValueError("Nonconstant topology")
    info.update(status="PASS", reopened=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("cache", type=Path)
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--points", action="store_true", help="alternative native USD Points cache")
    ap.add_argument("--scale", type=float, default=1., help="visible parcel diameter multiplier")
    ap.add_argument("--fraction", type=float, default=1., help="deterministic fraction of trajectories")
    ap.add_argument("--stretch", type=float, default=.0013, help="additional axial half-length / speed")
    ap.add_argument("--fan-opacity", type=float, default=.68)
    ap.add_argument("--mist-opacity", type=float, default=.105)
    opt = ap.parse_args()
    if (not 0 < opt.fraction <= 1 or not 0 < opt.scale < 20 or not 0 <= opt.stretch < .05
            or not 0 <= opt.fan_opacity <= 1 or not 0 <= opt.mist_opacity <= 1):
        ap.error("Invalid display controls")
    with np.load(opt.cache, allow_pickle=False) as a:
        keys = "fps frame t offsets points velocities ids kind widths".split()
        cache = {k:a[k] for k in keys}
    opt.out.parent.mkdir(exist_ok=True, parents=True)
    stage = Usd.Stage.CreateNew(str(opt.out))
    info = as_layer(stage, cache, opt)
    stage.GetRootLayer().Save()
    del stage
    verify(Usd.Stage.Open(str(opt.out)), info)
    info.update(layer=opt.out.name, bytes=opt.out.stat().st_size)
    opt.out.with_name("mesh.json").write_text(json.dumps(info, indent=2) + "\n")
    print(info, flush=True)


if __name__ == "__main__":
    main()
