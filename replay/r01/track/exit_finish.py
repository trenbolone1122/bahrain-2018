"""Reversible T3-T4 climb finish. The original track is the weak sublayer.

The asphalt uses the source 8 m pavement shader palette, NOT a new baked
road. Finish height is below moving wet marks except over the two *old*
white-line footprints. Geometry, coverage and shading are fixed in metres.
"""
import argparse
import json
import os
from pathlib import Path

import numpy as np
from PIL import Image, ImageStat
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt

if __package__:
    from . import climb, road_finish as road, water
    from .boards import TRACK, relative, require, wrapper
else:
    import climb
    import road_finish as road
    import water
    from boards import TRACK, relative, require, wrapper


ENTRY, DELTA = "SakhirClimb.usda", "ClimbGeometry.usdc"
ROOT = TRACK + "/Climb"
LOOKS = ROOT + "/Looks"
WHITE = Sdf.Path(LOOKS + "/Line")
LINE_TONES = [(i*.01, Sdf.Path(LOOKS+f"/Line_{i:03d}")) for i in range(34, 100, 3)]
LINE_TONES.append((1., WHITE))
SAND = "ClimbSand.png"
MASK = Usd.StagePopulationMask(road.LOOKS[:2] + [ROOT])
T, TOK = Sdf.ValueTypeNames, UsdGeom.Tokens
ROAD_TINT = np.array([.92, .905, .88]) * [1.24, 1.22, 1.18]
LINE_TINT = np.array([.550, .546, .562])
SAND_TINT = np.array([.66, .553, .338])
LIMITS = (1010., 1360.)


def sources(stage):
    """Find actual dry bindings across Circuit and Pavement, never by hash."""
    binder = []
    whites = []
    for scope in road.LOOKS[:2]:
        for mat in stage.GetPrimAtPath(scope).GetChildren():
            path = mat.GetPath()
            kind = mat.GetCustomDataByKey("bridge:finish")
            tile = road.node(stage, path, "Albedo")
            if kind == "ASPHALT" and tile and road.node(stage, path, "Aggregate"):
                file = road.asset(tile)
                if file.name in ("road.png", road.ALBEDO):
                    rgb = np.array(tile.GetInput("scale").Get())[:3]
                    v = float(np.dot(rgb, ROAD_TINT) / np.dot(ROAD_TINT, ROAD_TINT))
                    binder.append((v, path, file))
            elif kind == "ROADPAINT" and not tile and road.node(stage, path, "PaverUV"):
                color = road.node(stage, path, "Surface").GetInput("diffuseColor").Get()
                whites.append((np.linalg.norm(np.array(color) - LINE_TINT), path))
    require(binder and whites, "Need textured C++ asphalt and untextured edge paint")
    # Exclude the cream runoff and service road, also marked ASPHALT, if
    # the source has the C++ road/rubber palette. Rubber desaturates the
    # original tint by up to 39.6%, allowing a channel ratio spread of .018.
    lane = []
    for v, path, file in binder:
        scale = road.node(stage, path, "Albedo").GetInput("scale").Get()
        rel = np.array(scale)[:3]/ROAD_TINT
        if .33 <= v <= 1.161 and max(rel) <= 1.021*min(rel):
            lane.append((v, path, file))
    if lane:
        binder = lane
    # Use two-percent binding steps across the C++ shade palette.
    tones = np.arange(34, 117, 2)*.01
    matches = [min(binder, key=lambda v: abs(v[0]-t)) for t in tones]
    palette = [item[1] for item in matches]
    return palette, min(whites, key=lambda v: v[0])[1], binder[0][2], dict(
        count=len(set(palette)), min=min(v[0] for v in matches), max=max(v[0] for v in matches),
        max_selection_error=float(max(abs(item[0]-t) for item, t in zip(matches, tones))))


def sand_tile(source, out, tint):
    """Re-use the high-resolution mineral grain, not grey asphalt radiance."""
    with Image.open(source) as raw:
        grey = raw.convert("L")
    stat = ImageStat.Stat(grey)
    x = np.arange(256, dtype=float)
    grain = np.clip((x-stat.mean[0])/max(stat.stddev[0], 1.), -2.6, 2.6)
    # A small amount of warm/cool mineral variation. Store actual sRGB
    # reflectance so an importer cannot clip a >1 asphalt multiplier to grey.
    light = tint[:, None] * (1.+np.array([[.070], [.073], [.090]])*grain)
    # 242 is the highest sRGB byte whose linear reflectance times the
    # strongest (1.12) sand binding remains <= 1, even at sand_gain=1.18.
    enc = np.rint(255.*(1.055*np.maximum(light, 0.)**(1./2.4)-.055)).clip(0, 242)
    rgb = Image.merge("RGB", [grey.point(row.tolist()) for row in enc.astype(int)])
    rgb.save(out/SAND, compress_level=2)
    return list(grey.size)


def materials(stage, source, tint, white_gain, wear=0.):
    """Inherit actual aggregate and weather switches. Sand has no liquid coat."""
    UsdGeom.Scope.Define(stage, LOOKS)
    def copy(path):
        prim = UsdShade.Material.Define(stage, path).GetPrim()
        require(prim.GetReferences().AddInternalReference(source), "Cannot reference edge shader")
        return prim, road.node(stage, path, "Surface")
    paints = LINE_TONES if wear else LINE_TONES[-1:]
    for tone, path in paints:
        _, surf = copy(path)
        # Only dry paint is matte at the worn lips. In wet the connected
        # film of the original paint, on its own water atlas, still wins.
        surf.GetInput("roughness").Set(.62+.28*(1.-tone))
    for mode, mult in (("dry", 1.), ("wet", .90)):
        weather = road.select(stage, mode)
        with weather.GetVariantEditContext():
            color = np.array([.933, .932, .952])*white_gain*mult
            for tone, path in paints:
                road.node(stage, path, "Surface").GetInput("diffuseColor").Set(Gf.Vec3f(*(tone*color)))
    road.select(stage, "dry")
    palette = []
    for i in range(28, 113, 3):
        path = Sdf.Path(LOOKS + f"/Sand_{i:03d}")
        mat, surf = copy(path)
        mat.SetCustomDataByKey("bridge:finish", "CONCRETE")
        mat.SetCustomDataByKey("sakhir:surface", "calcareous_sand")
        for key, value in zip(road.CHANNELS, (.952, 0., .95)):
            param = surf.GetInput(key)
            param.DisconnectSource()
            param.Set(value)
        surf.CreateInput("ior", T.Float).Set(1.19)
        uv = road.node(stage, path, "PaverUV").GetOutput("result")
        gain = .01*i
        albedo = UsdShade.Shader.Define(stage, path.AppendChild("Albedo"))
        albedo.CreateIdAttr("UsdUVTexture")
        albedo.CreateInput("file", T.Asset).Set(Sdf.AssetPath("./"+SAND))
        albedo.CreateInput("st", T.Float2).ConnectToSource(uv)
        albedo.CreateInput("sourceColorSpace", T.Token).Set("sRGB")
        albedo.CreateInput("scale", T.Float4).Set(Gf.Vec4f(gain, gain, gain, 1.))
        albedo.CreateInput("fallback", T.Float4).Set(Gf.Vec4f(*tint, 1.))
        for axis in ("S", "T"):
            albedo.CreateInput("wrap"+axis, T.Token).Set("repeat")
        color = surf.GetInput("diffuseColor")
        color.Set(Gf.Vec3f(*(gain*tint)))
        color.ConnectToSource(albedo.CreateOutput("rgb", T.Float3))
        relief = road.node(stage, path, "Aggregate")
        relief.GetInput("scale").Set(Gf.Vec4f(2.60, 2.60, 2., 1.))
        relief.GetInput("bias").Set(Gf.Vec4f(-1.30, -1.30, -1., 0.))
        palette.append(path)
    return palette


def sheet(stage, name, palette, s, d, lift, ids, kind):
    """Contiguous triangles grouped by binding, as in setup/bridge/bridge.py."""
    p, v = climb.road(s)[:2]
    xy = p[:, None, :] + v[:, None, :]*d[:, :, None]
    z, slope = climb.ground(xy)
    points = np.dstack((xy, z+lift)).reshape(-1, 3).astype(np.float32)
    normals = np.dstack((np.zeros_like(z), slope, np.ones_like(z))).reshape(-1, 3)
    normals /= np.linalg.norm(normals, axis=1, keepdims=True)
    normals = normals.astype(np.float32)
    require(d.shape == (len(s), ids.shape[1]+1) and ids.shape[0]+1 == len(s)
            and np.min(np.diff(d, axis=1)) > .002, "Bad profile: "+name)
    stride = d.shape[1]
    base = np.arange(d.size, dtype=np.int32).reshape(d.shape)[:-1, :-1].ravel()
    tris = base[:, None] + np.array([1, 0, stride, 1, stride, stride+1], np.int32)
    ids = ids.ravel()
    # Consolidate near-identical tone requests bound to the same source path.
    paths = list(dict.fromkeys(palette))
    batches = np.asarray([paths.index(x) for x in palette], dtype=np.int32)[ids]
    count = 0
    for i in np.unique(batches):
        selected = tris[batches == i].ravel()
        vertices, indices = np.unique(selected, return_inverse=True)
        q = points[vertices]
        used = len(indices)//3
        mesh = UsdGeom.Mesh.Define(stage, ROOT+f"/{name}/Batch_{i:03d}")
        mesh.CreateSubdivisionSchemeAttr(TOK.none)
        mesh.CreateOrientationAttr(TOK.rightHanded)
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(q))
        mesh.CreateExtentAttr(Vt.Vec3fArray.FromNumpy(np.stack([q.min(0), q.max(0)])))
        mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(normals[vertices]))
        mesh.SetNormalsInterpolation(TOK.vertex)
        mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(indices.astype(np.int32)))
        mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(used, 3, np.int32)))
        api = UsdGeom.PrimvarsAPI(mesh)
        charts = {"st": q[:, :2]/8., "st1": water.wet_uv(q[:, :2])}
        if kind != "asphalt":
            charts["st2"] = q[:, :2]/(5.24 if kind == "sand" else 8.)
        for key, value in charts.items():
            uv = api.CreatePrimvar(key, T.TexCoord2fArray, TOK.vertex)
            uv.Set(Vt.Vec2fArray.FromNumpy(np.ascontiguousarray(value, np.float32)))
        mat = UsdShade.Material.Get(stage, paths[i])
        require(mat and UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat),
                "Cannot bind "+str(paths[i]))
        count += used
    require(count == 2*len(base), "Lost triangles on "+name)
    return dict(kind=kind, triangles=count, batches=len(np.unique(batches)))


def geometry(stage, pavement, sand, limits, wear=0.):
    s = np.arange(limits[0], limits[1]+.25, .5)
    _, _, wl, wr = climb.road(s)
    sm = (.5*(s[1:]+s[:-1]))[:, None]
    left, right = (.5*(q[1:]+q[:-1])[:, None] for q in (wl, wr))
    def middle(q):
        return .25*(q[:-1, :-1]+q[1:, :-1]+q[:-1, 1:]+q[1:, 1:])
    def index(v):
        return np.rint((v-.34)*50.).clip(0, len(pavement)-1).astype(np.int32)
    results = {}
    # 1.44 mm over source 1.1 mm field; the 2.2 mm moving wet strips have
    # clearance. Only the narrow old-paint footprints need the extra lift.
    lo = -wr - climb.stripe(s, -1)[0] - .023
    hi = wl + climb.stripe(s, 1)[0] + .023
    core = np.linspace(-wr+.31, wl-.22, 129, axis=1)
    d = np.column_stack((lo, -wr+.245, core, wl-.155, hi))
    height = np.full_like(d, .00144)
    height[:, [0, 1, -2, -1]] = .00345
    v = climb.asphalt(sm, middle(d), left, right, wear)
    results["Paving"] = sheet(stage, "Paving", pavement, s, d, height, index(v), "asphalt")
    # Narrow sealed joins across three screed widths. Keep the longitudinal
    # variation of the binder underneath rather than a continuous black rail.
    for n in (1, 2):
        c = -wr + (wl+wr)*(n/3.) + .020*climb.lattice(s/7., np.full_like(s, 61+n))
        d = c[:, None] + np.array([-.054, -.013, .013, .054])
        v = climb.asphalt(sm, middle(d), left, right, wear)*np.array([.92, .62, .90])
        name = "Joint"+str(n)
        results[name] = sheet(stage, name, pavement, s, d, .00158, index(v), "asphalt")
    for side, label in ((1, "PlusD"), (-1, "MinusD")):
        inner, outer = climb.stripe(s, side)
        base = wl if side == 1 else wr
        name = "Line"+label
        if wear:
            a, b = climb.worn_edge(s, side, wear)
            require(np.max(a-inner) < .023 and np.max(outer-b) < .035,
                    "Worn paint no longer overlaps the paving or sand")
            # The two eroded lips, either side of an unbroken white centre.
            shape = np.column_stack((a, a+.019, (a+b)*.5, b-.024, b))
            d = side*(base[:, None] + shape[:, ::side])
            frac = climb.pigment(sm, middle(d), np.array([1., 0., 0., 1.]), wear)
            ids = np.rint((frac-.34)/.03).astype(np.int32)
            palette = [path for _, path in LINE_TONES]
        else:
            d = side*(base[:, None] + np.column_stack((inner, outer))[:, ::side])
            ids = np.zeros_like(sm, np.int32)
            palette = [WHITE]
        results[name] = sheet(stage, name, palette, s, d, .00393, ids, "paint")
        # Sand starts below the outer lip; the original .12 m dark asphalt
        # apron must not show as an extra black line alongside the pigment.
        offset = np.linspace(outer-.035, np.full_like(s, 12.), 61, axis=1)[:, ::side]
        d = side*(base[:, None]+offset)
        v = climb.sand(sm, middle(d), middle(offset), wear)
        ids = np.rint((v-.28)/.03).clip(0, len(sand)-1).astype(np.int32)
        name = "Sand"+label
        results[name] = sheet(stage, name, sand, s, d, .00044, ids, "sand")
    return results


def verify(entry, report):
    """Reopen through the same single Track reference used in the replay."""
    host = Usd.Stage.CreateInMemory()
    host.SetPopulationMask(MASK)
    root = UsdGeom.Xform.Define(host, TRACK).GetPrim()
    require(root.GetReferences().AddReference(str(entry), TRACK), "Reference failed")
    require(root.GetVariantSet("weather").GetVariantSelection() == "dry", "Expected dry default")
    seen = {}
    for run, mode in enumerate(("dry", "wet", "dry")):
        road.select(host, mode)
        if mode == "wet":
            depth = root.GetAttribute("sakhir:waterDepthUm").Get()
            require(depth and depth.resolvedPath, "Lost water contact map")
        for label, item in report["meshes"].items():
            meshes = host.GetPrimAtPath(ROOT+"/"+label).GetChildren()
            require(len(meshes) == item["batches"], "Missing "+label)
            kind = item["kind"]
            count = 0
            for p in meshes:
                mesh = UsdGeom.Mesh(p)
                mat = UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()[0]
                require(mat and mesh and not mesh.GetPointsAttr().GetNumTimeSamples(),
                        "Missing binding or non-static: "+str(p.GetPath()))
                path = mat.GetPath()
                surface = road.node(host, path, "Surface")
                uv = road.node(host, path, "Aggregate").GetInput("st").GetConnectedSource()[0]
                chart = uv.GetInput("varname").Get()
                require(surface.GetInput("normal").HasConnectedSource() and
                        chart == ("st" if kind == "asphalt" else "st2"),
                        "Wrong grain chart "+str(path))
                tex = road.node(host, path, "Albedo")
                if kind == "sand":
                    require(road.asset(tex) == entry.parent/SAND and
                            all(not surface.GetInput(key).HasConnectedSource() for key in road.CHANNELS)
                            and surface.GetInput("roughness").Get() > .94, "Incorrect sand response")
                else:
                    if kind == "paint":
                        value = surface.GetInput("diffuseColor").Get()
                        tone = next(v for v, k in LINE_TONES if k == path)
                        target = tone * report["white_gain"] * (.9 if mode == "wet" else 1.) * .933
                        require(abs(value[0]-target) < 1e-5 and 0 < min(value) <= max(value) <= 1.,
                                "Incorrect white pigment")
                    else:
                        require(road.asset(tex).name in ("road.png", road.ALBEDO) and
                                str(path).startswith(tuple(road.LOOKS[:2])), "Detached source road")
                    src = surface.GetInput("roughness").GetConnectedSource()
                    if mode == "wet":
                        require(src and src[0].GetPath() == path.AppendChild("Film")
                                and src[1] == "r", "Lost wet film: "+str(path))
                    elif kind == "asphalt" and root.HasAttribute("sakhir:roadFinish"):
                        require(src and src[0].GetPath() == path.AppendChild("DryBinder"),
                                "Lost dry binder: "+str(path))
                if run:
                    continue
                pts = np.asarray(mesh.GetPointsAttr().Get())
                tri = np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
                a, b, c = pts[tri[:, 0]], pts[tri[:, 1]], pts[tri[:, 2]]
                require(np.all(np.isfinite(pts)) and (np.cross(b-a, c-a)[:, 2] > 0).all(),
                        "Inverted or degenerate triangles: "+str(p.GetPath()))
                api = UsdGeom.PrimvarsAPI(mesh)
                require(np.array_equal(api.GetPrimvar("st1").Get(), water.wet_uv(pts[:, :2])),
                        "Wet atlas moved")
                if kind == "asphalt":
                    require(np.array_equal(api.GetPrimvar("st").Get(), pts[:, :2]/8.),
                            "Aggregate changed scale")
                count += len(tri)
            if not run:
                require(count == item["triangles"], f"Topology changed on {label}")
                seen[label] = count
        require(not host.GetCompositionErrors(), "Composition error")
    return sum(seen.values())


def build(track, out, sand_gain=1., white_gain=1., *, wear=0., _limits=LIMITS):
    """Append after road_finish or a kerb wrapper, before weather selection."""
    track, out = Path(track).resolve(), Path(out).resolve()
    require(track.is_file() and not os.path.lexists(out), "Need a track and NEW output path")
    require(.65 <= sand_gain <= 1.18 and .70 <= white_gain <= 1.045, "Invalid reflectance gain")
    require(0. <= wear <= 1., "Wear must be in [0, 1]")
    require(LIMITS[0] <= _limits[0] < _limits[1] <= LIMITS[1], "Bad station limits")
    out.mkdir(parents=True)
    entry, geom = out/ENTRY, out/DELTA
    delta = Sdf.Layer.CreateNew(str(geom))
    require(delta.Save(), "Cannot create "+str(geom))
    layer = wrapper(track, entry, geom)
    stage = Usd.Stage.OpenMasked(layer, MASK)
    root = stage.GetPrimAtPath(TRACK)
    require(root and root.GetAttribute("sakhir:pilotLook").Get() and not stage.GetPrimAtPath(ROOT),
            "Use a look01 descendant without an existing climb")
    root.CreateAttribute("sakhir:climbFinish", T.Bool).Set(True)
    road.select(stage, "dry")
    asphalt, edge, source, stats = sources(stage)
    tint = SAND_TINT * sand_gain
    report = dict(entry=ENTRY, source=relative(track, out), station=list(_limits),
                  sand_gain=sand_gain, sand_rgb=tint.tolist(), white_gain=white_gain, wear=wear,
                  paint_source=str(edge), material_range=stats,
                  sand_size=sand_tile(source, out, tint))
    UsdGeom.Scope.Define(stage, ROOT)
    sand = materials(stage, edge, tint, white_gain, wear)
    with Usd.EditContext(stage, delta):
        report["meshes"] = geometry(stage, asphalt, sand, _limits, wear)
    require(delta.Save() and layer.Save(), "Failed to write climb layers")
    del root, stage, layer, delta
    report.update(triangles=verify(entry, report), geometry_bytes=geom.stat().st_size,
                  ok=True, checked=["dry", "wet", "dry"], usd=Usd.GetVersion())
    (out/"climb.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--track", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--sand-gain", type=float, default=1.)
    parser.add_argument("--white-gain", type=float, default=1.)
    parser.add_argument("--wear", type=float, default=0.)
    print(json.dumps(build(**vars(parser.parse_args())), allow_nan=False), flush=True)
