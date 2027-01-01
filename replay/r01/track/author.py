"""Build or independently reopen the editable static Sakhir asset."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path
import shutil
import sys
import time

import numpy as np
from PIL import Image
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "setup" / "bridge"))
from bridge import import_scene
import placements
import surfaces
import water


TRACK = "/World/Track"
ENTRY = "Sakhir.usda"
SECTIONS = ("Circuit", "Pavement", "Pits", "Barriers", "StandLamps", "Grandstands",
            "Signage", "Environment", "Floodlights", "Foliage", "Display", "Spectators")


def read_table(file):
    with file.open(newline="") as f:
        return list(csv.DictReader(f, delimiter="\t"))


def require(condition, message):
    if not condition:
        raise ValueError(message)


def new_stage(path, root):
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetFramesPerSecond(50)
    stage.SetTimeCodesPerSecond(50)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, root).GetPrim())
    return stage


def catalog(archive):
    sections = {name: [] for name in SECTIONS}
    for row in read_table(archive/"index.tsv"):
        key = row["section"]
        seq = len(sections[key])
        require(seq == int(row["model"]) and row["file"] == f"{key}_{seq}.bhs",
                f"Unordered archive {key}: {seq}")
        sections[key].append(row)
    for key, rows in sections.items():
        require(len(rows) >= 1 and (key in placements.GROUPS or len(rows) == 1),
                f"Missing or ambiguous section {key}")
    return sections


def build_layer(key, rows, archive, out):
    """Stream one dictionary at a time. No flattening or decimation."""
    start = time.monotonic()
    root = "/" + key
    file = out/"layers"/(key+".usdc")
    stage = new_stage(file, root)
    batch = None
    if key in placements.GROUPS:
        batch = placements.Placements(stage, root, archive/(key+".xforms"), len(rows))
    totals = Counter()
    measured = {}
    hook = surfaces.pavement_hook(stage, measured) if key in surfaces.PAVED else None
    for i, row in enumerate(rows):
        path = batch.model_path(i) if batch else root
        stat = import_scene(stage, path, archive/row["file"], out/"textures", mesh_hook=hook)
        require(stat["triangles"] == int(row["triangles"]) and
                stat["lights"] == int(row["lights"]) and not stat["quantized_materials"],
                f"{key} model {i}: archive and authored palette disagree")
        copies = int(batch.counts[i]) if batch else 1
        stat["placed_triangles"] = int(copies*(stat["triangles"]-stat["emitter_proxy_triangles"]))
        totals.update(stat)
        if len(rows) > 20 and (i+1) % 20 == 0:
            print(f"  {key} {i+1}/{len(rows)} models", flush=True)
    if key == "Floodlights":
        headings = read_table(archive/"headings.tsv")
        require(len(headings) == totals["lights"], "lamp survey length mismatch")
        surfaces.aim_lights(stage, root, headings)
    info = dict(totals, models=len(rows), layer="./layers/"+file.name)
    if batch:
        info.update(batch.write())
    if measured:
        info["water_materials"] = len(measured)
    stage.GetRootLayer().Save()
    info.update(bytes=file.stat().st_size, seconds=round(time.monotonic()-start, 3))
    print(f"USD {key}: {json.dumps(info)}", flush=True)
    return info, measured


def assembly(out, sections, materials):
    stage = new_stage(out/ENTRY, "/World")
    track = UsdGeom.Xform.Define(stage, TRACK).GetPrim()
    track.SetDocumentation("Sakhir static set. Timing line (0,0,0); +X down straight, +Y left.")
    track.CreateAttribute("sakhir:referenceTimeSeconds", Sdf.ValueTypeNames.Double).Set(8.9)
    def reference(key):
        stage.DefinePrim(TRACK+"/"+key, "Xform").GetReferences().AddReference(sections[key]["layer"])

    for key in surfaces.PAVED:
        reference(key)
    surfaces.dome(stage, TRACK+"/Night")
    variants = track.GetVariantSets().AddVariantSet("weather")
    variants.AddVariant("dry")
    variants.AddVariant("wet")
    variants.SetVariantSelection("wet")
    with variants.GetVariantEditContext():
        track.CreateAttribute("sakhir:waterDepthUm", Sdf.ValueTypeNames.Asset).Set(
            Sdf.AssetPath("./textures/Sakhir_depth_um.png"))
        track.CreateAttribute("sakhir:maskBoundsXY", Sdf.ValueTypeNames.Double4).Set(
            Gf.Vec4d(*water.BOUNDS))
        for path, name in sorted(materials.items()):
            surfaces.wet_overrides(stage, TRACK+path, name)
    variants.SetVariantSelection("dry")
    for key in sections:
        if key not in surfaces.PAVED:
            reference(key)
    stage.GetRootLayer().Save()


def build(archive, out, resolution=water.RESOLUTION):
    start = time.monotonic()
    rows = catalog(archive)
    for folder in ("layers", "textures", "survey"):
        (out/folder).mkdir(exist_ok=True, parents=True)
    for name in ("headings.tsv", "photometry.tsv", "index.tsv"):
        shutil.copyfile(archive/name, out/"survey"/name)
    textures = out/"textures"
    surfaces.night_sky(textures/"Sakhir_night.exr")
    sections = {}
    measured = {}
    for key in SECTIONS:
        info, looks = build_layer(key, rows[key], archive, out)
        sections[key] = info
        measured.update(looks)
    require(measured, "No pavement looks")
    normal = surfaces.aggregate(textures)
    mask = water.bake(textures, resolution)
    assembly(out, sections, measured)
    totals = {k: sum(m.get(k, 0) for m in sections.values())
              for k in ("models", "meshes", "triangles", "placed_triangles", "vertices",
                        "instances", "point_instances", "native_instances", "lights",
                        "emitter_proxy_triangles", "quantized_materials", "water_materials")}
    manifest = dict(
        entry=ENTRY, prim=TRACK, unit="metres", up_axis="Z", origin="timing line",
        source_snapshot_s=8.9, variants={"weather": ["dry", "wet"]}, default="dry",
        sky={"horizon": surfaces.HORIZON, "zenith": surfaces.ZENITH,
             "texture": "./textures/Sakhir_night.exr"},
        water=mask, aggregate=normal, sections=sections, totals=totals, usd=Usd.GetVersion(),
        note="Source radiance and authored beam headings, not a measured lux survey. "
             "Dictionary triangles include hidden emitter proxies; placed triangles do not.",
        seconds=round(time.monotonic()-start, 3))
    (out/"manifest.json").write_text(json.dumps(manifest, indent=2, allow_nan=False)+"\n")
    print("Sakhir authored", json.dumps(totals), flush=True)
    return manifest


def asset_path(asset):
    require(asset and not Path(asset.path).is_absolute() and asset.resolvedPath
            and Path(asset.resolvedPath).is_file(), f"Unresolved/non-relative asset: {asset}")
    return asset.path


def verify_floodlights(stage, out):
    rows = read_table(out/"survey"/"headings.tsv")
    seen = set()
    direction_error = 0.
    position_error = 0.
    for i, row in enumerate(rows):
        path = f"{TRACK}/Floodlights/Lights/Rect_{i:04d}"
        light = UsdLux.RectLight.Get(stage, path)
        require(light and int(row["index"]) == i, "Missing lamp "+path)
        mat = np.array(light.GetLocalTransformation())
        pos = mat[3, :3]
        axis = -mat[2, :3]
        source = np.array([float(row[c]) for c in "xyz"])
        target = np.array([float(row["ground_"+c]) for c in "xyz"])
        beam = np.array([float(row["d"+c]) for c in "xyz"])
        exp = np.array([float(row[c]) for c in "rgb"])
        ground = (target-pos)/np.linalg.norm(target-pos)
        rgb = np.array(light.GetColorAttr().Get()) * light.GetIntensityAttr().Get()
        shape = UsdLux.ShapingAPI(light.GetPrim())
        require(np.linalg.det(mat[:3, :3]) > .99999 and axis[2] < 0
                and np.linalg.norm(ground-axis) < 2.e-5
                and np.allclose(exp, rgb, rtol=2.e-6, atol=1.e-6)
                and np.allclose([light.GetWidthAttr().Get(), light.GetHeightAttr().Get()],
                                [float(row["width"]), float(row["height"])], atol=1.e-6)
                and not light.GetNormalizeAttr().Get()
                and shape.GetShapingFocusAttr().Get() == 8.
                and light.GetPrim().GetAttribute("sakhir:mast").Get() == row["mast"],
                "Lamp heading/size/radiance mismatch "+path)
        seen.add(row["mast"])
        pe = float(np.linalg.norm(pos-source))
        de = float(np.linalg.norm(axis-beam))
        require(pe < 2.e-5 and de < 1.e-6, "Changed lamp pose "+path)
        direction_error = max(direction_error, de)
        position_error = max(position_error, pe)
    stations = read_table(out/"survey"/"photometry.tsv")
    levels = np.array([float(row["relative_irradiance"]) for row in stations])
    require(len(levels) > 0 and np.isfinite(levels).all() and levels.min() > 0,
            "Invalid unoccluded irradiation survey")
    roof = sum(k.startswith("PitRoof") for k in seen)
    return dict(heads=len(rows), masts=len(seen)-roof, roof_arms=roof,
                max_position_error_m=position_error, max_axis_vector_error=direction_error,
                road_stations=len(levels), source_unoccluded_relative_irradiance={
                    "min": float(levels.min()), "median": float(np.median(levels)),
                    "max": float(levels.max())})


def verify_atlas(texture_dir, mask):
    w, h = mask["resolution"]
    ix = np.linspace(0, w-1, num=47, dtype=int)
    iy = np.linspace(0, h-1, num=23, dtype=int)
    x0, y0, x1, y1 = water.BOUNDS
    x = x0 + (ix.astype(np.float32)+.5) * ((x1-x0)/w)
    y = y1 - (iy.astype(np.float32)+.5) * ((y1-y0)/h)
    d = water.depth_mm(x[None, :], y[:, None])
    with Image.open(texture_dir/"Sakhir_depth_um.png") as atlas:
        require(atlas.size == (w, h), "Wrong depth dimensions")
        err = np.max(np.abs(np.asarray(atlas)[np.ix_(iy, ix)]*.001 - d))
        require(err < .00052, f"Atlas/emitters disagree by {err} mm")
    with Image.open(texture_dir/"Sakhir_film.png") as atlas:
        require(atlas.size == (w, h), "Wrong controls dimensions")
        control = np.asarray(atlas)[np.ix_(iy, ix)]/255.
        require(np.max(np.abs(water.controls(d)-control)) < .0021, "Film channel mismatch")
    return dict(samples=int(d.size), max_error_mm=float(err))


def verify_geometry(stage, sections):
    counts = Counter()
    paths = {}
    textures = set()
    for key, meta in sections.items():
        root = stage.GetPrimAtPath(TRACK+"/"+key)
        require(root and root.IsLoaded(), f"Missing section {key}")
        found = Counter()
        for prim in Usd.PrimRange(root):
            if prim.IsInstance():
                require(prim.GetPrototype() and
                        prim.GetAttribute("xformOp:transform").HasAuthoredValue(),
                        "Unpopulated affine reference "+str(prim.GetPath()))
                found["native_instances"] += 1
            elif prim.IsA(UsdGeom.PointInstancer):
                pi = UsdGeom.PointInstancer(prim)
                ids = np.asarray(pi.GetProtoIndicesAttr().Get())
                require(len(ids) == len(pi.GetPositionsAttr().Get()) ==
                        len(pi.GetOrientationsAttr().Get()) == len(pi.GetScalesAttr().Get()),
                        f"Point transform count mismatch: {key}")
                prototypes = pi.GetPrototypesRel().GetTargets()
                require(ids.min() >= 0 and ids.max() < len(prototypes)
                        and all(stage.GetPrimAtPath(p) for p in prototypes),
                        f"Broken prototype dictionary: {key}")
                found["point_instances"] += len(ids)
            elif prim.IsA(UsdGeom.Mesh):
                mesh = UsdGeom.Mesh(prim)
                n = len(mesh.GetFaceVertexCountsAttr().Get())
                found["meshes"] += 1
                found["triangles"] += n
                if prim.GetCustomDataByKey("bridge:emitterProxy"):
                    require(mesh.GetVisibilityAttr().Get() == UsdGeom.Tokens.invisible,
                            f"Visible duplicate emitter: {prim.GetPath()}")
                    found["emitter_proxy_triangles"] += n
                if key in surfaces.PAVED and prim.GetName().split("_")[0] in surfaces.ROAD:
                    pv = UsdGeom.PrimvarsAPI(mesh).GetPrimvar("st1")
                    require(pv and pv.GetInterpolation() == UsdGeom.Tokens.vertex,
                            "Missing film primvar "+str(prim.GetPath()))
                    points = np.asarray(mesh.GetPointsAttr().Get())
                    st1 = np.asarray(pv.Get())
                    require(len(st1) == len(points) and
                            np.allclose(st1, water.wet_uv(points[:, :2]), atol=1.e-6),
                            "World projection drift "+str(prim.GetPath()))
                    looks = UsdShade.MaterialBindingAPI(prim).GetDirectBindingRel().GetTargets()
                    require(len(looks) == 1 and stage.GetPrimAtPath(looks[0]),
                            "Missing pavement binding "+str(prim.GetPath()))
                    paths[str(looks[0])] = str(prim.GetPath())
            elif prim.IsA(UsdLux.RectLight):
                found["lights"] += 1
            elif prim.IsA(UsdShade.Shader):
                f = prim.GetAttribute("inputs:file")
                if f:
                    value = f.Get()
                    if value.path not in textures:
                        textures.add(asset_path(value))
        for k in ("lights", "meshes", "triangles", "native_instances",
                  "point_instances", "emitter_proxy_triangles"):
            require(found[k] == meta.get(k, 0), f"{key} {k}: {found[k]} != {meta.get(k)}")
        counts.update(found)
    return dict(counts), paths, sorted(textures)


def verify_weather(stage, paths):
    track = stage.GetPrimAtPath(TRACK)
    variants = track.GetVariantSet("weather")
    require(set(variants.GetVariantNames()) == {"dry", "wet"} and
            variants.GetVariantSelection() == "dry", "Wrong default weather")
    require(paths, "No wet surface bindings")
    # No edits ever saved back into the assembled asset during verification.
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for weather in ("dry", "wet", "dry"):
            variants.SetVariantSelection(weather)
            wet = weather == "wet"
            if wet:
                asset_path(track.GetAttribute("sakhir:waterDepthUm").Get())
            for path, mesh in paths.items():
                shader = UsdShade.Shader.Get(stage, path+"/Surface")
                film = UsdShade.Shader.Get(stage, path+"/Film")
                require(stage.GetPrimAtPath(mesh) and bool(film) == wet and
                        shader.GetInput("normal").HasConnectedSource(),
                        f"{weather}: bad pavement look {path}")
                if wet:
                    asset_path(film.GetInput("file").Get())
                    require(film.GetInput("sourceColorSpace").Get() == "raw",
                            f"Nonlinear mask data at {path}")
                    uv = UsdShade.Shader.Get(stage, path+"/FilmUV")
                    require(uv.GetInput("varname").Get() == "st1", f"Mask UV mismatch {path}")
                for param, channel in zip(surfaces.CHANNELS, "rgb"):
                    connected = shader.GetInput(param).GetConnectedSource()
                    require(bool(connected) == wet, f"{weather} {path} {param}")
                    if wet:
                        require(str(connected[0].GetPath()) == path+"/Film" and
                                connected[1] == channel, f"Wrong channel for {param}: {path}")
    return len(paths)


def verify(out):
    info = json.loads((out/"manifest.json").read_text())
    stage = Usd.Stage.Open(str(out/ENTRY))
    require(stage and stage.GetDefaultPrim().GetPath() == "/World"
            and UsdGeom.GetStageUpAxis(stage) == UsdGeom.Tokens.z
            and UsdGeom.GetStageMetersPerUnit(stage) == 1, "Invalid assembly units/root")
    root = stage.GetPrimAtPath(TRACK)
    require(root and not UsdGeom.Xform(root).GetOrderedXformOps(), "Track must stay unshifted")
    sky = UsdLux.DomeLight.Get(stage, TRACK+"/Night")
    asset_path(sky.GetTextureFileAttr().Get())
    counts, paths, textures = verify_geometry(stage, info["sections"])
    require(len(paths) == info["totals"]["water_materials"], "Missing water binding")
    result = dict(reopened=ENTRY, usd=Usd.GetVersion(), geometry=counts,
                  dry_textures=textures, floods=verify_floodlights(stage, out),
                  atlas=verify_atlas(out/"textures", info["water"]),
                  switched_dry_wet_dry=verify_weather(stage, paths))
    require(result["floods"]["heads"] == info["sections"]["Floodlights"]["lights"],
            "Incomplete floodlight bank")
    require(not stage.GetCompositionErrors(), "Stage composition errors")
    result["ok"] = True
    (out/"verify.json").write_text(json.dumps(result, indent=2, allow_nan=False)+"\n")
    print("Sakhir reopened", json.dumps(result, allow_nan=False), flush=True)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="mode", required=True)
    builder = sub.add_parser("build")
    builder.add_argument("--archive", type=Path, required=True)
    for cmd in (builder, sub.add_parser("verify")):
        cmd.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if args.mode == "build":
        build(args.archive.resolve(), args.output.resolve())
    else:
        verify(args.output.resolve())


if __name__ == "__main__":
    main()
