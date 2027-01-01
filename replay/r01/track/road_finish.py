"""Optional Sakhir pavement finish above the animated, corrected track.

One track reference in, one out. No geometry edits, time samples, light
changes, camera response, water-depth changes, or image-space operations.
"""
import argparse
from collections import Counter
import json
import os
from pathlib import Path

import numpy as np
from PIL import Image
from pxr import Gf, Sdf, Usd, UsdShade

if __package__:
    from .boards import TRACK, relative, require, wrapper
else:
    from boards import TRACK, relative, require, wrapper


ENTRY = "SakhirRoad.usda"
ALBEDO, DRY, WET = "RoadAlbedo.png", "RoadDry.png", "RoadWet.png"
LOOKS = [TRACK + "/" + name + "/Looks" for name in ("Circuit", "Pavement", "Pits")]
MASK = Usd.StagePopulationMask(LOOKS)
CHANNELS = ("roughness", "clearcoat", "clearcoatRoughness")
T = Sdf.ValueTypeNames


def tent(a, radius):
    """Periodic tent filter at source resolution, not a reduced mip level."""
    n = 2*radius + 1
    for _ in range(2):
        for _ in range(2):
            p = np.pad(a, ((0, 0), (radius + 1, radius)), mode="wrap")
            np.cumsum(p, axis=1, out=p)
            a = (p[:, n:] - p[:, :-n]) / n
        a = a.T
    return a


def binder(source):
    """Recover correlated stone/binder structure already present in the 8 m tile."""
    a = np.asarray(source.convert("L"), dtype=np.float32)
    a -= a.mean()
    result = np.zeros_like(a)
    previous = a
    # Half-widths 6, 22 and 72 texels at 4K. Keep inter-stone detail visible
    # when a grazing footprint integrates many of the original 1.95 mm texels.
    for radius, weight in ((6, .12), (22, .47), (72, .65), (None, .24)):
        low = tent(a, max(1, round(radius*source.width/4096))) if radius else 0.
        band = previous - low
        result += band * (weight / max(float(band.std()), .08))
        previous = low
    return np.clip(result, -2.35, 2.35)


def aggregate_maps(path, out, contrast, dry_rough):
    with Image.open(path) as source:
        rgb = np.asarray(source.convert("RGB"))
        grain = binder(source)
    # Preserve the actual source texels and chroma; only recover restrained
    # intermediate-band contrast. At contrast zero the original stays bound.
    if contrast:
        gain = 1. + .061*contrast*grain
        result = np.empty_like(rgb)
        for i in range(3):
            result[..., i] = np.rint(np.clip(rgb[..., i]*gain, 0, 255))
        Image.fromarray(result).save(out/ALBEDO, compress_level=2)
    r = np.clip(dry_rough + .037*grain, .77, .99)
    Image.fromarray(np.rint(255*r).astype(np.uint8)).save(out/DRY, compress_level=2)
    return dict(size=list(grain.shape[::-1]), rough_min=float(r.min()), rough_max=float(r.max()),
                rough_std=float(r.std()), gain_std=float(.061*contrast*grain.std()))


def film_values(r, g, b, wet_rough, coat):
    # Re-map the three *connected* channels. A scalar shader default on
    # its own cannot override WetFilm.png. The deepest film stays smoothest.
    return (np.clip(wet_rough + .68*(r-.405), .45, .945),
            np.clip(coat*g, 0., 1.),
            np.clip(wet_rough - .10 + .76*(b-.29), .38, .86))


def film_map(path, out, wet_rough, coat,apron=False):
    with Image.open(path) as source:
        rgb = np.asarray(source.convert("RGB")).copy()
    for row in range(0, len(rgb), 128):
        strip = rgb[row:row + 128]
        values = film_values(*np.moveaxis(strip.astype(np.float32)/255., -1, 0), wet_rough, coat)
        if apron:
            # Unpolished macadam beyond the white edge. World coordinates,
            # not the position of the highlights in any particular camera.
            if __package__:from . import water
            else:import water
            x0,y0,x1,y1=water.BOUNDS
            x=x0+(np.arange(rgb.shape[1],dtype='f')+.5)*(x1-x0)/rgb.shape[1]
            y=y1-(row+np.arange(len(strip),dtype='f')[:,None]+.5)*(y1-y0)/len(rgb)
            if y.min() < -12. and y.max() > -194.:
                dist=water._offset(-y,x,water._EXIT)
                w=water._smooth((dist-6.2)/4.5)*water._smooth((-y-12.)/11.)*water._smooth((y+194.)/19.)
                values=(values[0]+(.958-values[0])*w,values[1]*(1.-.84*w),
                        values[2]+(.928-values[2])*w)
        for k, v in enumerate(values):
            strip[..., k] = np.rint(255*v)
    Image.fromarray(rgb).save(out/WET, compress_level=2)
    return dict(size=list(rgb.shape[1::-1]), channels=list(CHANNELS),
                min=rgb.min(axis=(0, 1)).tolist(), max=rgb.max(axis=(0, 1)).tolist())


def asset(shader):
    v = shader.GetInput("file").Get()
    require(v and v.resolvedPath, "Missing texture at " + str(shader.GetPath()))
    return Path(v.resolvedPath)


def node(stage, path, name):
    return UsdShade.Shader.Get(stage, path.AppendChild(name))


def select(stage, mode):
    root = stage.GetPrimAtPath(TRACK)
    weather = root.GetVariantSet("weather")
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        require(weather.SetVariantSelection(mode), "No " + mode + " selector")
    require(not stage.GetCompositionErrors() and weather.GetVariantSelection() == mode,
            "Bad " + mode + " composition")
    return weather


def author(stage, path, kind, wet, contrast, dry_rough, fallback,wet_base_ior,dry_normal):
    surf = node(stage, path, "Surface")
    if kind == "ASPHALT":
        normal = node(stage, path, "Aggregate")
        gain = 1.15 if wet else dry_normal
        normal.GetInput("scale").Set(Gf.Vec4f(2*gain, 2*gain, 2., 1.))
        normal.GetInput("bias").Set(Gf.Vec4f(-gain, -gain, -1., 0.))
        image = node(stage, path, "Albedo")
        if contrast and image and asset(image).name == "road.png":
            image.GetInput("file").Set(Sdf.AssetPath("./"+ALBEDO))
        if not wet:
            # Reuse exactly the normal's grain coordinates, st for the road,
            # st2 for untextured joints and pit patches. Never use st1 here.
            uv, name, _ = normal.GetInput("st").GetConnectedSource()
            tile = UsdShade.Shader.Define(stage, path.AppendChild("DryBinder"))
            tile.CreateIdAttr("UsdUVTexture")
            tile.CreateInput("file", T.Asset).Set(Sdf.AssetPath("./"+DRY))
            tile.CreateInput("sourceColorSpace", T.Token).Set("raw")
            for axis in ("S", "T"):
                tile.CreateInput("wrap"+axis, T.Token).Set("repeat")
            tile.CreateInput("st", T.Float2).ConnectToSource(uv.GetOutput(name))
            tile.CreateInput("fallback", T.Float4).Set(Gf.Vec4f(dry_rough, dry_rough, dry_rough, 1.))
            surf.CreateInput("ior", T.Float).Set(1.22)
            rough = surf.GetInput("roughness")
            rough.Set(dry_rough)
            rough.ConnectToSource(tile.CreateOutput("r", T.Float))
    if wet:
        # The wet clearcoat has its own lobe. An effective base interface
        # represents porous saturated binder below the film, not a second
        # water/air interface. Never change the actual depth or footprint.
        surf.CreateInput("ior",T.Float).Set(float(wet_base_ior))
        film = node(stage, path, "Film")
        require(asset(film).name == "WetFilm.png", "Unexpected input film on " + str(path))
        film.GetInput("file").Set(Sdf.AssetPath("./"+WET))
        film.GetInput("fallback").Set(Gf.Vec4f(*fallback, 1.))
        for key, value in zip(CHANNELS, fallback):
            surf.GetInput(key).Set(value)


def verify(entry, paths, contrast):
    stage = Usd.Stage.OpenMasked(str(entry), MASK)
    root = stage.GetPrimAtPath(TRACK)
    require(root.GetVariantSet("weather").GetVariantSelection() == "dry", "Wrong weather default")
    for mode in ("dry", "wet", "dry"):
        select(stage, mode)
        wet = mode == "wet"
        if wet:
            depth = root.GetAttribute("sakhir:waterDepthUm").Get()
            require(depth.resolvedPath and Path(depth.resolvedPath).name == "Sakhir_depth_um.png",
                    "Lost contact depth atlas")
        for path, kind in paths.items():
            surf, normal = node(stage, path, "Surface"), node(stage, path, "Aggregate")
            src = surf.GetInput("normal").GetConnectedSource()
            require(src and src[0].GetPath() == normal.GetPath(), "Detached aggregate: " + str(path))
            if kind == "RUNOFF":
                require(asset(normal).name == "Pile.png" and
                        abs(surf.GetInput("roughness").Get() - (.79 if wet else .86)) < 1e-5 and
                        all(not surf.GetInput(k).HasConnectedSource() for k in CHANNELS),
                        "Green mat affected: " + str(path))
                continue
            require(asset(normal).name == "Sakhir_aggregate.png", "Changed aggregate source")
            image = node(stage, path, "Albedo")
            if kind == "ASPHALT" and image:
                require(asset(image).name == (ALBEDO if contrast else "road.png"), "Wrong albedo")
            if wet:
                film = node(stage, path, "Film")
                uv = film.GetInput("st").GetConnectedSource()[0]
                require(asset(film) == entry.parent/WET and uv.GetInput("varname").Get() == "st1",
                        "Wrong film chart")
                for key, channel in zip(CHANNELS, "rgb"):
                    s = surf.GetInput(key).GetConnectedSource()
                    require(s and s[0].GetPath() == film.GetPath() and s[1] == channel,
                            "Disconnected wet " + key + " at " + str(path))
            elif kind == "ASPHALT":
                dry = node(stage, path, "DryBinder")
                s = surf.GetInput("roughness").GetConnectedSource()
                require(s and s[0].GetPath() == dry.GetPath() and s[1] == "r" and
                        asset(dry) == entry.parent/DRY and
                        dry.GetInput("st").GetAttr().GetConnections() ==
                        normal.GetInput("st").GetAttr().GetConnections(), "Wrong dry binder")


def build(track, out, contrast=1., dry_rough=.916, wet_rough=.66, coat=.15,wet_base_ior=1.333,dry_normal=1.32,apron=False):
    track, out = Path(track).resolve(), Path(out).resolve()
    require(track.is_file() and not os.path.lexists(out), "Use an existing track and NEW --out")
    require(0 <= contrast <= 1.5 and .83 <= dry_rough <= .96 and 1.0<=wet_base_ior<=1.4 and .85<=dry_normal<=1.4 and
            .55 <= wet_rough <= .78 and 0 <= coat <= 1., "Unsafe road finish parameters")
    out.mkdir(parents=True)
    entry = out/ENTRY
    layer = wrapper(track, entry)
    stage = Usd.Stage.OpenMasked(layer, MASK)
    root = stage.GetPrimAtPath(TRACK)
    require(root and root.GetAttribute("sakhir:pilotLook").Get() and
            not root.HasAttribute("sakhir:roadFinish"), "Expected a non-stacked look01 descendant")
    root.CreateAttribute("sakhir:roadFinish", T.Bool).Set(True)
    paths = {p.GetPath(): p.GetCustomDataByKey("bridge:finish")
             for scope in LOOKS for p in stage.GetPrimAtPath(scope).GetChildren()
             if p.GetCustomDataByKey("bridge:finish") in ("ASPHALT", "ROADPAINT", "RUNOFF")}
    select(stage, "dry")
    road = next(p for p, kind in paths.items() if kind == "ASPHALT" and
                node(stage, p, "Albedo") and asset(node(stage, p, "Albedo")).name == "road.png")
    info = dict(entry=ENTRY, source=relative(track, out), materials=dict(Counter(paths.values())),
                contrast=contrast, dry_rough=dry_rough, wet_rough=wet_rough, coat=coat,
                wet_base_ior=wet_base_ior,dry_normal=dry_normal)
    info["binder"] = aggregate_maps(asset(node(stage, road, "Albedo")), out, contrast, dry_rough)
    select(stage, "wet")
    info["apron"]=bool(apron)
    info["film"] = film_map(asset(node(stage, road, "Film")), out, wet_rough, coat,apron)
    fallback = [float(v) for v in film_values(.42, .42, .31, wet_rough, coat)]
    for mode in ("dry", "wet"):
        weather = select(stage, mode)
        with weather.GetVariantEditContext():
            for path, kind in paths.items():
                if kind == "ASPHALT" or (mode == "wet" and kind == "ROADPAINT"):
                    author(stage, path, kind, mode == "wet", contrast, dry_rough, fallback,wet_base_ior,dry_normal)
    require(layer.Save(), "Failed to save " + str(entry))
    del stage, layer, root, weather
    verify(entry, paths, contrast)
    info.update(ok=True, checked=["dry", "wet", "dry"], usd=Usd.GetVersion())
    (out/"road.json").write_text(json.dumps(info, indent=2, allow_nan=False)+"\n")
    return info


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--track", type=Path, required=True)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--contrast", type=float, default=1.)
    p.add_argument("--dry-rough", type=float, default=.916)
    p.add_argument("--wet-rough", type=float, default=.66)
    p.add_argument("--coat", type=float, default=.15)
    print(json.dumps(build(**vars(p.parse_args())), allow_nan=False), flush=True)
