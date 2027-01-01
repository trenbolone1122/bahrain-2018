"""Author an optional Sakhir look layer and, optionally, two sparse A/B shot roots.

Run in the standalone USD environment, not in the OVRTX process. Never flatten,
save, or edit the source layers. See LOOK.md for assembly and rollback.
"""
import argparse
from collections import Counter
import csv
import json
import os
from pathlib import Path

import numpy as np
from PIL import Image
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade


TRACK = "/World/Track"
ENTRY = "SakhirPilot.usda"
PAVED = ("Circuit", "Pavement", "Pits")
BOARDS = ("Display", "Signage")
WATER = ("roughness", "clearcoat", "clearcoatRoughness")
PILOTS = ("dry", "wet")
T = Sdf.ValueTypeNames
# Inspect actual dictionaries, not the 58,751 affine foliage occurrences.
MASK = Usd.StagePopulationMask(
    [TRACK + "/" + name + "/Looks" for name in PAVED + BOARDS] +
    [TRACK + "/" + name for name in ("Foliage/Library", "Foliage/Copies",
                                      "Foliage/Affine/G0000", "Floodlights/Lights", "Night")])


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def relative(path, directory):
    rel = Path(os.path.relpath(path, directory)).as_posix()
    return rel if rel.startswith("../") else "./" + rel


def overlay(original, output, replacement=None, root=TRACK):
    """The original is the only sublayer. Preserve physical units and time codes."""
    base = Sdf.Layer.FindOrOpen(str(original))
    require(base and base.GetPrimAtPath(root), f"No {root} in {original}")
    require(not os.path.lexists(output), "Refusing to replace " + str(output))
    layer = Sdf.Layer.CreateNew(str(output))
    for key in base.pseudoRoot.ListInfoKeys():
        if key not in ("subLayers", "subLayerOffsets"):
            layer.pseudoRoot.SetInfo(key, base.pseudoRoot.GetInfo(key))
    layer.subLayerPaths = [relative(original, output.parent)]
    if replacement:
        # full_probe.py makes one direct reference on Track. Replace, don't
        # append to it: the old geometry, lamps and materials compose once.
        refs = base.GetPrimAtPath(TRACK).referenceList.GetAppliedItems()
        require(len(refs) == 1 and refs[0].primPath == TRACK,
                "Expected a sparse full_probe shot with one direct track reference")
        spec = Sdf.CreatePrimInLayer(layer, TRACK)
        spec.referenceList.explicitItems = [
            Sdf.Reference(relative(replacement, output.parent), TRACK)]
    return layer


def read_rows(path):
    with path.open(newline="") as src:
        return list(csv.DictReader(src, delimiter="\t"))


def light_balance(stage, survey, target):
    """Broaden the existing beams, then fit one bounded gain per mast/roof arm."""
    heads = read_rows(survey / "headings.tsv")
    stations = read_rows(survey / "photometry.tsv")
    def array(rows, names):
        return np.array([[float(r[k]) for k in names] for r in rows])
    p = array(stations, "xyz")
    # Plan-view centre, plus two parallel paths where the road has width.
    if len(p) > 1:
        dp = np.gradient(p, axis=0)
        across = np.column_stack((-dp[:, 1], dp[:, 0], np.zeros(len(p))))
        across *= 4.5 / np.linalg.norm(across, axis=1)[:, None]
        p = np.concatenate((p, p+across, p-across))
    masts = [h["mast"] for h in heads]
    groups, group = np.unique(masts, return_inverse=True)
    pos = array(heads, "xyz")
    direction = array(heads, ("dx", "dy", "dz"))
    flux = array(heads, "rgb") @ [.2126, .7152, .0722]
    flux *= np.prod(array(heads, ("width", "height")), axis=1)
    ray = p[:, None, :] - pos
    r2 = np.sum(ray*ray, axis=2)
    ray /= np.sqrt(r2)[..., None]
    c = np.maximum(0., np.einsum("ijk,jk->ij", ray, direction))
    geometric = flux * c * np.maximum(-ray[..., 2], 0.) / r2
    tint = .065 / 1.465
    focus = 3.
    before = (geometric * (tint + (1-tint)*c**8)).sum(axis=1)
    bank = (geometric * (tint + (1-tint)*c**focus)) @ np.eye(len(groups))[group]
    # Regularized least squares, bounded to avoid driving a distant head
    # hard to compensate for the finite ends of the station survey.
    aim = target * np.median(before[:len(stations)])
    require(np.isfinite(aim) and aim > 0, "No incident light on road")
    a = bank / aim
    h = a.T @ a + .45 * np.eye(len(groups))
    b = a.sum(axis=0) + .45
    gain = np.clip(np.linalg.solve(h, b), .80, 2.20)
    step = 1. / np.max(np.sum(np.abs(h), axis=1))
    for _ in range(32):
        gain = np.clip(gain - step * (h @ gain - b), .80, 2.20)
    for i, row in enumerate(heads):
        light = UsdLux.RectLight.Get(stage, f"{TRACK}/Floodlights/Lights/Rect_{i:04d}")
        require(light and int(row["index"]) == i and
                light.GetPrim().GetAttribute("sakhir:mast").Get() == masts[i],
                f"Survey mismatch at floodlight {i}")
        shaped = UsdLux.ShapingAPI(light.GetPrim())
        require(shaped.GetShapingFocusAttr().Get() == 8., "Expected uncorrected source")
        shaped.GetShapingFocusAttr().Set(focus)
        intensity = light.GetIntensityAttr()
        intensity.Set(intensity.Get()*float(gain[group[i]]))
    def stats(x):
        return dict(p05_median_p95=np.percentile(x, [5, 50, 95]).tolist(),
                    relative_std=float(x.std()/x.mean()))
    after = bank @ gain
    return dict(heads=len(heads), samples=len(p), focus=focus, median_target=target,
                min_gain=float(gain.min()), max_gain=float(gain.max()),
                before=stats(before), after=stats(after),
                model="Unoccluded horizontal-plane incident light, relative units; not lux or rendered pixels.")


def maps(textures, out, bounds):
    """No alteration of depth or st1. Only the optical response changes."""
    with Image.open(textures / "Sakhir_depth_um.png") as src:
        d = np.asarray(src, dtype=np.float32) * .001
    require(d.ndim == 2 and d.max() <= 1.251, "Unexpected depth atlas")
    h, w = d.shape
    x0, y0, x1, y1 = bounds
    rng = np.random.default_rng(2018)
    def grain(dx, dy):
        # Seeded, metre-sized binder patches in the original XY chart.
        shape = (min(h, round((y1-y0)/dy)), min(w, round((x1-x0)/dx)))
        g = rng.standard_normal(shape, dtype=np.float32)
        return np.asarray(Image.fromarray(g).resize((w, h), Image.Resampling.BICUBIC))
    lay = np.clip(.024*grain(2.6, .48) + .022*grain(.46, .32), -.083, .083)
    lay *= np.exp(-.83*d)
    rgb = np.empty((h, w, 3), np.uint8)
    def put(k, x):
        rgb[..., k] = np.rint(255*np.clip(x, 0., 1.))
    put(0, .252 + .265*np.exp(-1.86*d) + .315*np.exp(-10*d) + lay)
    put(1, .72*(1-np.exp(-2.8*d)) * (1-1.35*lay))
    put(2, .158 + .234*np.exp(-1.55*d) + .095*np.exp(-10*d) + .84*lay)
    Image.fromarray(rgb).save(out / "WetFilm.png", compress_level=3)
    info = dict(resolution=[w, h], rgb=list(WATER),
                min=rgb.min(axis=(0, 1)).tolist(), max=rgb.max(axis=(0, 1)).tolist())
    del d, rgb, lay
    # Give the short-pile mat its own relief rather than an asphalt normal.
    # Periodic differences keep the texture seamless at the verge UV repeat.
    with Image.open(textures / "verge_grass.png") as src:
        src.thumbnail((1024, 1024), Image.Resampling.LANCZOS)
        pile = np.asarray(src.convert("L"), dtype=np.float32) / 255.
    def slope(axis):
        return sum(k*(np.roll(pile, n, axis) - np.roll(pile, -n, axis))
                   for n, k in ((1, 1.10), (3, .65), (12, .22)))
    n = np.stack((slope(1), -slope(0), np.ones_like(pile)), axis=-1)
    n /= np.linalg.norm(n, axis=-1)[..., None]
    Image.fromarray(np.rint((1+n)*127.5).astype(np.uint8)).save(out / "Pile.png")
    return info


def tint(mat, multipliers, lift=(0., 0., 0.)):
    surf = UsdShade.Shader(mat.GetChild("Surface"))
    color = surf.GetInput("diffuseColor")
    color.Set(Gf.Vec3f(*(v*m+b for v, m, b in zip(color.Get(), multipliers, lift))))
    image = UsdShade.Shader(mat.GetChild("Albedo"))
    if image:
        scale = image.GetInput("scale")
        scale.Set(Gf.Vec4f(*(v*m for v, m in zip(scale.Get(), multipliers)), 1.))
        image.CreateInput("bias", T.Float4).Set(Gf.Vec4f(*lift, 0.))


def foliage(stage, track, out):
    # Native instances reference the library inside Foliage.usdc's own layer
    # stack. A simple over at /World/Track/.../Library would miss those copies.
    layer = overlay(track.parent / "layers/Foliage.usdc", out / "FoliageLook.usda",
                    root="/Foliage")
    roots = ["/Foliage/Library", "/Foliage/Copies"]
    library_stage = Usd.Stage.OpenMasked(layer, Usd.StagePopulationMask(roots))
    count = 0
    for model in roots:
        library = library_stage.GetPrimAtPath(model)
        if library:
            for mat in Usd.PrimRange(library):
                if mat.IsA(UsdShade.Material) and mat.GetCustomDataByKey("bridge:finish") == "BLADE":
                    tint(mat, (1.21, 1.38, 2.55), (.002, .003, .011))
                    count += 1
    layer.Save()
    scope = stage.GetPrimAtPath(TRACK + "/Foliage")
    scope.GetReferences().SetReferences([Sdf.Reference("./FoliageLook.usda", "/Foliage")])
    return count


def common(stage, track, out, led):
    counts = Counter()
    counts["BLADE"] = foliage(stage, track, out)
    for name in BOARDS:
        for mat in stage.GetPrimAtPath(TRACK + "/" + name + "/Looks").GetChildren():
            emit = UsdShade.Shader(mat.GetChild("Surface")).GetInput("emissiveColor")
            if emit and max(emit.Get()) > 0:
                emit.Set(emit.Get()*led)
                counts[name] += 1
    paths = {}
    for name in PAVED:
        for mat in stage.GetPrimAtPath(TRACK + "/" + name + "/Looks").GetChildren():
            finish = mat.GetCustomDataByKey("bridge:finish")
            if finish == "TURF":
                tint(mat, (1.19, 1.35, 2.45), (.004, .006, .016))
            elif finish in ("ASPHALT", "ROADPAINT", "RUNOFF"):
                paths[mat.GetPath()] = finish
            else:
                continue
            counts[finish] += 1
    return dict(counts), paths


def pavement(stage, paths, wet):
    for path, kind in paths.items():
        mat = stage.GetPrimAtPath(path)
        surf = UsdShade.Shader(mat.GetChild("Surface"))
        normal = UsdShade.Shader(mat.GetChild("Aggregate"))
        if kind == "RUNOFF":
            # Stronger explicit connection blocks are required; a new default
            # alone cannot override a source connection to the asphalt film.
            r = .79 if wet else .86
            for key, value in zip(WATER, (r, 0., r)):
                param = surf.GetInput(key)
                param.DisconnectSource()
                param.Set(value)
            surf.CreateInput("ior", T.Float).Set(1.15)
            tint(mat, (1.24, 1.38, 2.80), (.004, .006, .012))
            normal.GetInput("file").Set(Sdf.AssetPath("./Pile.png"))
            st = UsdShade.Shader(mat.GetChild("ST"))
            if st:
                normal.GetInput("st").ConnectToSource(st.GetOutput("result"))
            gain = .88 if wet else 1.
        else:
            if kind == "ASPHALT":
                # Keep the original 4K aggregate, albedo, rubber tone steps
                # and 8 m UVs. Increase local contrast, not screen-space grain.
                tint(mat, (1.24, 1.22, 1.18), (-.004, -.004, -.004))
                gain = .96 if wet else 1.18
            else:
                gain = .51 if wet else .62
            if wet:
                film = UsdShade.Shader(mat.GetChild("Film"))
                film.GetInput("file").Set(Sdf.AssetPath("./WetFilm.png"))
                film.GetInput("fallback").Set(Gf.Vec4f(.42, .42, .31, 1.))
                surf.CreateInput("ior", T.Float).Set(1.333)
                for key, value in zip(WATER, (.42, .42, .31)):
                    surf.GetInput(key).Set(value)
        normal.GetInput("scale").Set(Gf.Vec4f(2*gain, 2*gain, 2., 1.))
        normal.GetInput("bias").Set(Gf.Vec4f(-gain, -gain, -1., 0.))


def verify(stage, paths, weather):
    track = stage.GetPrimAtPath(TRACK)
    require(not stage.GetCompositionErrors() and stage.GetDefaultPrim().GetPath() == "/World"
            and stage.GetTimeCodesPerSecond() == 50 and UsdGeom.GetStageUpAxis(stage) == "Z"
            and UsdGeom.GetStageMetersPerUnit(stage) == 1, "Composition or clock changed")
    require(track.GetAttribute("sakhir:pilotLook").Get() and
            track.GetVariantSet("weather").GetVariantSelection() == weather,
            "Lost look or weather in assembly")
    group = stage.GetPrimAtPath(TRACK + "/Foliage/Affine/G0000")
    if group and group.GetChildren():
        first = group.GetChildren()[0]
        require(first.IsInstance(), "Lost native foliage instancing")
        for mat in first.GetChild("Looks").GetChildren():
            if mat.GetCustomDataByKey("bridge:finish") == "BLADE":
                color = mat.GetChild("Surface").GetAttribute("inputs:diffuseColor")
                require(Path(color.GetPropertyStack()[0].layer.realPath).name == "FoliageLook.usda",
                        "Blade tint did not reach an instance")
    wet = weather == "wet"
    if wet:
        depth = track.GetAttribute("sakhir:waterDepthUm").Get()
        require(depth.resolvedPath and Path(depth.resolvedPath).name == "Sakhir_depth_um.png",
                "Contact mask unavailable")
    for path, kind in paths.items():
        mat = stage.GetPrimAtPath(path)
        surf = UsdShade.Shader(mat.GetChild("Surface"))
        normal = UsdShade.Shader(mat.GetChild("Aggregate"))
        require(surf.GetInput("normal").HasConnectedSource() and
                normal.GetInput("file").Get().resolvedPath, f"Missing normal at {path}")
        film = wet and kind != "RUNOFF"
        for key, channel in zip(WATER, "rgb"):
            src = surf.GetInput(key).GetConnectedSource()
            require(bool(src) == film, f"{weather} {key} film binding at {path}")
            if film:
                require(src[0].GetPath() == path.AppendChild("Film") and src[1] == channel
                        and Path(src[0].GetInput("file").Get().resolvedPath).name == "WetFilm.png",
                        f"Wrong film map at {path}")
        if kind == "RUNOFF":
            require(abs(surf.GetInput("roughness").Get() - (.79 if wet else .86)) < .0001
                    and surf.GetInput("clearcoat").Get() == 0
                    and Path(normal.GetInput("file").Get().resolvedPath).name == "Pile.png",
                    "Mat still has asphalt response")


def build(track, out, pilots=None, shot_dir=None, led=1/1024, target=1.60):
    require(track.is_file() and not os.path.lexists(out), "Use an existing track and a new --out")
    require(bool(pilots) == bool(shot_dir), "Use --pilots and --shot-dir together")
    require(0 < led <= 1 and .5 <= target <= 3, "Invalid LED or beam gain")
    if pilots:
        for weather in PILOTS:
            name = weather + ".usdc"
            require((pilots / name).is_file() and not os.path.lexists(shot_dir / name),
                    f"Missing pilot or refusing to replace {name}")
    out.mkdir(parents=True)
    entry = out / ENTRY
    layer = overlay(track, entry)
    stage = Usd.Stage.OpenMasked(layer, MASK)
    root = stage.GetPrimAtPath(TRACK)
    require(not root.HasAttribute("sakhir:pilotLook"), "Do not stack pilot layers")
    root.CreateAttribute("sakhir:pilotLook", T.Bool).Set(True)
    variants = root.GetVariantSet("weather")
    require(variants.GetVariantSelection() == "dry", "Expected the verified dry default")
    info = dict(entry=ENTRY, source=relative(track, out), led_scale=led, usd=Usd.GetVersion())
    info["floodlights"] = light_balance(stage, track.parent / "survey", target)
    info["materials"], paths = common(stage, track, out, led)
    require(paths, "No matching pavement materials")
    if (track.parent / "manifest.json").exists():
        manifest = json.loads((track.parent / "manifest.json").read_text())
        require(len(paths) == manifest["totals"]["water_materials"], "Incomplete wet material set")
    for weather in PILOTS:
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            variants.SetVariantSelection(weather)
        if weather == "wet":
            info["film"] = maps(track.parent / "textures", out,
                                root.GetAttribute("sakhir:maskBoundsXY").Get())
        with variants.GetVariantEditContext():
            pavement(stage, paths, weather == "wet")
    layer.Save()
    del layer, stage, root, variants
    reopened = Usd.Stage.OpenMasked(str(entry), MASK)
    for weather in ("dry", "wet", "dry"):
        verify(reopened, paths, weather)
        with Usd.EditContext(reopened, reopened.GetSessionLayer()):
            reopened.GetPrimAtPath(TRACK).GetVariantSet("weather").SetVariantSelection(
                "wet" if weather == "dry" else "dry")
    info["checked_materials_per_weather"] = len(paths)
    info["shots"] = []
    if pilots:
        shot_dir.mkdir(exist_ok=True, parents=True)
        for weather in PILOTS:
            name = weather + ".usdc"
            shot = shot_dir / name
            overlay(pilots / name, shot, entry).Save()
            verify(Usd.Stage.OpenMasked(str(shot), MASK), paths, weather)
            info["shots"].append(name)
    info["ok"] = True
    (out / "look.json").write_text(json.dumps(info, indent=2, allow_nan=False) + "\n")
    return info


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--track", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--pilots", type=Path)
    p.add_argument("--shot-dir", type=Path)
    p.add_argument("--led-scale", type=float, default=1/1024)
    p.add_argument("--beam-target", type=float, default=1.60)
    args = p.parse_args()
    print(json.dumps(build(args.track.resolve(), args.out.resolve(),
                           args.pilots.resolve() if args.pilots else None,
                           args.shot_dir.resolve() if args.shot_dir else None,
                           args.led_scale, args.beam_target), allow_nan=False), flush=True)
