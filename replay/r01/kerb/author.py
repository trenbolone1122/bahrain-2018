"""Opt-in stationary exit shoulder. Author and verify a sparse USD wrapper.

This entry point needs only NumPy, usd-core and shape.py. It never runs
the solver, touches a source file, switches a source variant, loads cameras,
or duplicates the track reference. See README.md for the local QA fixture.
"""
import argparse
from collections import Counter, defaultdict
import json
import os
from pathlib import Path

import numpy as np
from pxr import Sdf, Usd, UsdGeom, UsdShade, Vt

if __package__:
    from . import shape as sh
else:
    import shape as sh


require = sh.require
ROOT = "/World/Track"
ROAD, PAINT = ROOT+"/Circuit", ROOT+"/Pavement"
MASK = Usd.StagePopulationMask([ROAD, PAINT])
ENTRY, DELTA = "SakhirKerb.usda", "KerbEdits.usdc"
PREFIX = "ASPHALT_T1Shoulder_"
T = UsdGeom.Tokens
ROWS = np.arange(sh.START, sh.STOP+.25, .5)


def film(xy):
    # Exact track/water.py:wet_uv. Verify against the original mesh below.
    return ((xy-(-448., -352.))/(1280., 384.)).astype(np.float32)


def inside(xyz):
    x, y = xyz[:, 0], xyz[:, 1]
    return (x > 672.) & (x < 718.) & (y > -88.) & (y < -34.)


def batches(stage, parent, names):
    scope = stage.GetPrimAtPath(parent+"/Geometry")
    require(scope, "Missing "+parent+"/Geometry")
    for prim in scope.GetChildren():
        name = prim.GetName()
        require(not name.startswith(PREFIX), "Do not double-apply this layer")
        finish = name.split("_")[0]
        if finish not in names:
            continue
        m = UsdGeom.Mesh(prim)
        lo, hi = np.asarray(m.GetExtentAttr().Get())
        if lo[0] >= 718 or hi[0] <= 672 or lo[1] >= -34 or hi[1] <= -88:
            continue
        yield m, finish


def material(mesh):
    return UsdShade.MaterialBindingAPI(mesh.GetPrim()).ComputeBoundMaterial()[0]


def faces(mesh):
    require(np.all(np.asarray(mesh.GetFaceVertexCountsAttr().Get()) == 3), "Not triangles")
    return np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)


def uvs(mesh, key):
    v = UsdGeom.PrimvarsAPI(mesh).GetPrimvar(key)
    require(v and not v.IsIndexed() and v.GetInterpolation() == T.vertex,
            f"Missing vertex primvar {mesh.GetPath()}:{key}")
    return v


def v3(x):
    return Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(x, np.float32))


def v2(x):
    return Vt.Vec2fArray.FromNumpy(np.ascontiguousarray(x, np.float32))


def bounds(x):
    return np.stack([x.min(axis=0), x.max(axis=0)])


def identified(p, finish):
    """Match real grade-relative sections, not a loose 3D bounding box."""
    j = np.flatnonzero(inside(p))
    if not j.size:
        return None
    s, d, v = sh.station(p[j, :2])
    good = (s > sh.LIP) & (s < sh.STOP) & (d >= -.1301) & (d < 4.151)
    if not good.any():
        return None
    j, s, d, v = j[good], s[good], d[good], v[good]
    h = p[j, 2]-sh.ground(p[j, :2])[0]
    if finish == "RUNOFF":
        kind = "mat"
        old = sh.old_mat(s)
        f = (d-.45)/(old-.45)
        f6 = np.rint(6*f)/6
        require(np.max(abs(f-f6)) < .00012 and np.max(abs(h-.003)) < 2e-6 and
                np.all((f6 >= 0.) & (f6 <= 1.)), "Unrecognized green strip")
        d = .45+f6*(old-.45)
    elif np.max(abs(h-.003)) < 2e-6:
        kind = "edge"
        require(np.max(abs(s*2.-np.rint(s*2.))) < .0002 and
                np.max(np.minimum(abs(d), abs(d+.13))) < .00012, "Unrecognized edge line")
        s = np.rint(s*2.)*.5
    else:
        kind = "block"
        level = np.argmin(abs(h[:, None]-sh.RELIEF), axis=1)
        expected = sh.old_block(s)*sh.SECTION[level]
        require(np.max(abs(h-sh.RELIEF[level])) < 2e-6 and np.max(abs(expected-d)) < .00012,
                "Unrecognized kerb cross section")
        d = expected
    # Below float32 spacing at these world coordinates, preserve the entire
    # vertex (including its normals and UVs), not just its rounded position.
    move = np.abs(sh.offset(s, d, kind)) > 4e-5
    if not move.any():
        return None
    return kind, j[move], s[move], d[move], v[move]


def patch_paint(src, dst, verify, stats):
    for before, finish in batches(src, PAINT, {"ROADPAINT", "RUNOFF"}):
        p = np.array(before.GetPointsAttr().Get(), copy=True)
        section = identified(p, finish)
        if section is None:
            continue
        kind, idx, s, d, left = section
        path, tri = before.GetPath(), faces(before)
        n = np.array(before.GetNormalsAttr().Get(), copy=True)
        require(before.GetNormalsInterpolation() == T.vertex and
                not before.GetOrderedXformOps() and not before.GetPointsAttr().GetNumTimeSamples(),
                "Expected stationary source mesh")
        original = material(before)
        require(original and original.GetPrim().GetCustomDataByKey("bridge:finish") == finish,
                "Unexpected material")
        dest = UsdGeom.Mesh.Get(dst, path)
        require(dest and material(dest).GetPath() == original.GetPath() and
                np.array_equal(faces(dest), tri), "Binding or topology changed")
        q, n2 = sh.warp(p[idx], n[idx], s, d, left, kind)
        mask = np.zeros(len(p), bool)
        mask[idx] = True
        changed = tri[mask[tri].any(1)]
        stats[kind+"_vertices"] += len(idx)
        stats[kind+"_faces"] += len(changed)
        scale = 1. if kind == "block" else 8.
        api = UsdGeom.PrimvarsAPI(before)
        mapping = {"st": lambda xy: xy/scale, "st1": film}
        if api.HasPrimvar("st2"):
            mapping["st2"] = lambda xy: xy/8.
        require("st2" in mapping, "Expected aggregate projection on paint")
        for key, fn in mapping.items():
            data = np.array(uvs(before, key).Get(), copy=True)
            require(np.max(abs(data[idx]-fn(p[idx, :2]))) < 1.e-6, f"Source {key} mismatch")
            data[idx] = fn(q[:, :2])
            value = uvs(dest, key)
            if verify:
                require(np.array_equal(np.asarray(value.Get()), data), "Bad warped "+key)
            else:
                value.Set(v2(data))
        prior = p[changed]
        p[idx], n[idx] = q, n2
        def area(x):
            return np.cross(x[:, 1]-x[:, 0], x[:, 2]-x[:, 0])
        require(np.all((area(prior)*area(p[changed])).sum(1) > 0.) and
                np.max(abs(np.linalg.norm(n2, axis=1)-1.)) < 1.e-5,
                "Folded surface or bad normals")
        for attr, value in ((dest.GetPointsAttr(), p), (dest.GetNormalsAttr(), n),
                            (dest.GetExtentAttr(), bounds(p))):
            if verify:
                require(np.array_equal(np.asarray(attr.Get()), value), "Changed buffer "+str(path))
            else:
                attr.Set(v3(value))


def seam(src):
    """Find one actual Circuit boundary triangle per half-metre row interval.

    Never regenerate the original lip from rounded spline values. Copy its
    precise XYZ, normal and material from the edge triangle itself.
    """
    points, groups = {}, defaultdict(list)
    for mesh, _ in batches(src, ROAD, {"ASPHALT"}):
        p = np.asarray(mesh.GetPointsAttr().Get())
        j = np.flatnonzero(inside(p))
        if not j.size:
            continue
        z = sh.ground(p[j, :2])[0]
        j = j[np.abs(p[j, 2]-z) < 2.e-6]
        if not j.size:
            continue
        s, d, _ = sh.station(p[j, :2])
        a = (s >= sh.START-.0001) & (s <= sh.STOP+.0001) & (abs(d-.12) < .00012)
        if not a.any():
            continue
        stations = np.rint((s[a]-sh.START)*2).astype(int)
        j = j[a]
        require(np.all(abs(ROWS[stations]-s[a]) < .0001), "Unexpected asphalt row")
        row = np.full(len(p), -1, int)
        row[j] = stations
        tri = faces(mesh)
        dual = row[tri]
        edges = np.sort(dual[(dual >= 0).sum(1) == 2], axis=1)[:, 1:]
        if not len(edges):
            continue
        require(np.all(edges[:, 1] == edges[:, 0]+1), "Ambiguous asphalt seam")
        n = np.asarray(mesh.GetNormalsAttr().Get())
        require(np.array_equal(np.asarray(uvs(mesh, "st").Get())[j], p[j, :2]/8.) and
                np.array_equal(np.asarray(uvs(mesh, "st1").Get())[j], film(p[j, :2])) and
                not UsdGeom.PrimvarsAPI(mesh).HasPrimvar("st2") and
                mesh.GetNormalsInterpolation() == T.vertex and not mesh.GetOrderedXformOps(),
                "Unexpected Circuit vertex layout")
        for vertex, k in zip(j, stations):
            value = np.r_[p[vertex], n[vertex]]
            require(np.array_equal(points.setdefault(k, value), value), "Split asphalt edge")
        groups[str(mesh.GetPath())].extend(edges[:, 0].tolist())
    require(sorted(points) == list(range(len(ROWS))) and
            sorted(k for rows in groups.values() for k in rows) == list(range(len(ROWS)-1)),
            "Missing or duplicate native lane edges")
    return np.stack([points[i] for i in range(len(ROWS))]), groups


def extensions(src):
    old, groups = seam(src)
    _, v, _ = sh.road(ROWS)
    xy = (old[:, :2]+v*sh.width(ROWS)[:, None]).astype(np.float32)
    z, grad = sh.ground(xy)
    outer = np.c_[xy, z, sh.unit(np.c_[-grad, np.ones(len(ROWS))])].astype(np.float32)
    outer[[0, -1]] = old[[0, -1]]
    points = np.stack((old, outer), axis=1).reshape(-1, 6)
    for name, rows in groups.items():
        faces_ = []
        for i in rows:
            j = i*2
            if i != len(ROWS)-2:
                faces_.append([j, j+2, j+3])
            if i:
                faces_.append([j, j+3, j+1])
        idx, reverse = np.unique(np.asarray(faces_, np.int32).ravel(), return_inverse=True)
        tri = reverse.astype(np.int32).reshape(-1, 3)
        p, n = points[idx, :3], points[idx, 3:]
        a, b, c = p[tri].transpose(1, 0, 2)
        require(np.all(sh.cross(b-a, c-a) > 1.e-7), "Degenerate extension triangle")
        yield UsdGeom.Mesh.Get(src, name), p, n, tri


def support(src, dst, verify, stats):
    for old, p, n, tri in extensions(src):
        path = ROAD+"/Geometry/"+PREFIX+old.GetPrim().GetName()
        finish = material(old)
        require(finish and finish.GetPrim().GetCustomDataByKey("bridge:finish") == "ASPHALT",
                "New seam must reuse the existing asphalt finish")
        st, st1 = p[:, :2]/8., film(p[:, :2])
        stats["support_meshes"] += 1
        stats["support_faces"] += len(tri)
        if verify:
            mesh = UsdGeom.Mesh.Get(dst, path)
            require(mesh and material(mesh).GetPath() == finish.GetPath() and
                    np.array_equal(faces(mesh), tri) and
                    np.array_equal(np.asarray(mesh.GetPointsAttr().Get()), p) and
                    np.array_equal(np.asarray(mesh.GetNormalsAttr().Get()), n) and
                    np.array_equal(np.asarray(mesh.GetExtentAttr().Get()), bounds(p)) and
                    np.array_equal(np.asarray(uvs(mesh, "st").Get()), st) and
                    np.array_equal(np.asarray(uvs(mesh, "st1").Get()), st1),
                    "Bad support band "+path)
        else:
            mesh = UsdGeom.Mesh.Define(dst, path)
            mesh.CreateDoubleSidedAttr(old.GetDoubleSidedAttr().Get())
            mesh.CreateOrientationAttr(old.GetOrientationAttr().Get())
            mesh.CreateSubdivisionSchemeAttr(T.none)
            mesh.CreatePointsAttr(v3(p))
            mesh.CreateNormalsAttr(v3(n))
            mesh.SetNormalsInterpolation(T.vertex)
            mesh.CreateExtentAttr(v3(bounds(p)))
            mesh.CreateDisplayColorAttr(old.GetDisplayColorAttr().Get())
            mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(tri), 3, np.int32)))
            mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(tri.ravel()))
            for key, value in (("st", st), ("st1", st1)):
                UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
                    key, Sdf.ValueTypeNames.TexCoord2fArray, T.vertex).Set(v2(value))
            UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(
                UsdShade.Material.Get(dst, finish.GetPath()))


def process(src, dst, verify):
    stats = Counter()
    patch_paint(src, dst, verify, stats)
    support(src, dst, verify, stats)
    require(stats["edge_faces"] == 192 and stats["support_faces"] == 190 and
            stats["block_faces"] == 1670 and stats["mat_faces"] == 832,
            "Unexpected shoulder coverage: "+str(stats))
    return dict(stats)


def relative(path, out):
    p = Path(os.path.relpath(path, out)).as_posix()
    return p if p.startswith("../") else "./"+p


def open_stage(path):
    stage = Usd.Stage.OpenMasked(str(path), MASK)
    require(stage and not stage.GetCompositionErrors() and stage.GetDefaultPrim() and
            str(stage.GetDefaultPrim().GetPath()) == "/World" and
            stage.GetFramesPerSecond() == stage.GetTimeCodesPerSecond() == 50 and
            UsdGeom.GetStageUpAxis(stage) == "Z" and UsdGeom.GetStageMetersPerUnit(stage) == 1,
            "Check source, composition, axes or timebase")
    return stage


def build(source, out):
    src = open_stage(source)
    out.mkdir(parents=True, exist_ok=True)
    require(all(not os.path.lexists(out/f) for f in (ENTRY, DELTA)), "Outputs already exist")
    edits = Sdf.Layer.CreateNew(str(out/DELTA))
    root = Sdf.Layer.CreateNew(str(out/ENTRY))
    base = src.GetRootLayer().pseudoRoot
    for key in base.ListInfoKeys():
        if key not in ("subLayers", "subLayerOffsets"):
            root.pseudoRoot.SetInfo(key, base.GetInfo(key))
    root.subLayerPaths = ["./"+DELTA, relative(source, out)]
    Sdf.CreatePrimInLayer(root, ROOT)
    dst = open_stage(out/ENTRY)
    with Usd.EditContext(dst, edits):
        stats = process(src, dst, False)
    require(edits.Save() and root.Save(), "Could not save wrapper")
    return stats


def check(source, out):
    src, dst = open_stage(source), open_stage(out/ENTRY)
    require(list(dst.GetRootLayer().subLayerPaths) == ["./"+DELTA, relative(source, out)],
            "Expected one stronger edit layer above the original track")
    with Usd.EditContext(dst, dst.GetSessionLayer()):
        variants = dst.GetPrimAtPath(ROOT).GetVariantSet("weather")
        for mode in ("dry", "wet", "dry"):
            require(mode in variants.GetVariantNames() and variants.SetVariantSelection(mode)
                    and variants.GetVariantSelection() == mode and not dst.GetCompositionErrors(),
                    "Missing source weather "+mode)
            stats = process(src, dst, True)
    return stats


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True, help="Original stationary track wrapper")
    parser.add_argument("--out", type=Path, required=True, help="New folder for optional layers")
    parser.add_argument("--verify", action="store_true", help="Reopen and check only")
    args = parser.parse_args()
    source, out = args.source.resolve(), args.out.resolve()
    expected = None if args.verify else build(source, out)
    stats = check(source, out)
    require(expected is None or expected == stats, "Counts changed on reopen")
    print(json.dumps(dict(entry=ENTRY, weather=["dry", "wet", "dry"], **stats), sort_keys=True))


if __name__ == "__main__":
    main()
