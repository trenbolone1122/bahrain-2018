"""Sakhir pavement shading, the source sky, and narrow-beam rect lights."""
from pathlib import Path
import struct

import numpy as np
from PIL import Image
from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdShade, Vt

import water


T = Sdf.ValueTypeNames
PAVED = ("Circuit", "Pavement", "Pits")
ROAD = ("ASPHALT", "ROADPAINT", "RUNOFF")
CHANNELS = ("roughness", "clearcoat", "clearcoatRoughness")
HORIZON = (.0023, .0045, .0078)
ZENITH = (.0006, .0011, .0023)


def night_sky(path, w=128, h=64, *, radiance=None):
    """Latlong RGB half EXR. The zenith/horizon curve is from bh_director.cpp."""
    def field(name, kind, raw):
        return (name + "\0" + kind + "\0").encode() + struct.pack("<i", len(raw)) + raw

    channels = b"".join(
        c + b"\0" + struct.pack("<iB3xii", 1, 0, 1, 1) for c in (b"B", b"G", b"R")
    ) + b"\0"
    window = struct.pack("<4i", 0, 0, w-1, h-1)
    header = (
        struct.pack("<II", 20000630, 2)
        + field("channels", "chlist", channels)
        + field("compression", "compression", b"\0")
        + field("dataWindow", "box2i", window)
        + field("displayWindow", "box2i", window)
        + field("lineOrder", "lineOrder", b"\0")
        + field("pixelAspectRatio", "float", struct.pack("<f", 1))
        + field("screenWindowCenter", "v2f", struct.pack("<ff", 0, 0))
        + field("screenWindowWidth", "float", struct.pack("<f", 1)) + b"\0"
    )
    z = np.clip(np.cos((np.arange(h) + .5) * (np.pi/h)), 0, 1)
    rgb = np.array(ZENITH) + (np.array(HORIZON) - ZENITH) * (1-z[:, None])**3
    if radiance is not None:
        assert radiance.shape==(h,3) and np.isfinite(radiance).all() and (radiance>=0).all()
        rgb=radiance
    with Path(path).open("wb") as out:
        out.write(header)
        offsets = len(header) + 8*h + np.arange(h, dtype="<u8")*(8+6*w)
        out.write(offsets.tobytes())
        for y, row in enumerate(rgb):
            out.write(struct.pack("<ii", y, 6*w))
            out.write(np.repeat(row[::-1], w).astype("<f2").tobytes())


def dome(stage, path):
    sky = UsdLux.DomeLight.Define(stage, path)
    sky.CreateIntensityAttr(1.)
    sky.CreateColorAttr(Gf.Vec3f(1))
    sky.CreateTextureFileAttr(Sdf.AssetPath("./textures/Sakhir_night.exr"))
    sky.CreateTextureFormatAttr(UsdLux.Tokens.latlong)
    sky.OrientToStageUpAxis()
    return sky


def aim_lights(stage, path, headings):
    """One authored beam per source head, not additional light proxies."""
    for i, row in enumerate(headings):
        lamp = UsdLux.RectLight.Get(stage, f"{path}/Lights/Rect_{i:04d}")
        if not lamp or int(row["index"]) != i:
            raise ValueError(f"Unmatched survey head: {i}")
        # The source off-axis curve is .065 + 1.40 cos^8. Keep the bridge's
        # intensity scale for OVRTX; the tint is relative to its peak.
        shape = UsdLux.ShapingAPI.Apply(lamp.GetPrim())
        shape.CreateShapingFocusAttr(8.)
        shape.CreateShapingFocusTintAttr(Gf.Vec3f(.065/1.465))
        p = lamp.GetPrim()
        p.CreateAttribute("sakhir:mast", T.String).Set(row["mast"])
        p.CreateAttribute("sakhir:yawDegrees", T.Float).Set(float(row["yaw_deg"]))
        p.CreateAttribute("sakhir:downDegrees", T.Float).Set(float(row["down_deg"]))
        p.CreateAttribute("sakhir:groundAim", T.Point3f).Set(
            Gf.Vec3f(*(float(row["ground_"+a]) for a in "xyz")))


def aggregate(folder):
    """Tiled tangent-space relief from the real 8 m road albedo, never screen noise."""
    with Image.open(folder / "road.png") as src:
        image = np.asarray(src.convert("L"), np.float32) / 255.
    # Aggregate, binder and the longer pavement lay. Periodic differences
    # match the source wrap at every 8 m boundary. PNG rows go southward.
    def slope(axis):
        s = np.zeros_like(image)
        for radius, gain in ((1, .64), (3, .32), (13, .072), (31, .035)):
            s += (np.roll(image, radius, axis) - np.roll(image, -radius, axis)) * gain
        return np.clip(s, -.39, .39)
    x, y = slope(1), -slope(0)
    inv = 1. / np.sqrt(1 + x*x + y*y)
    rgb = np.empty((*image.shape, 3), np.uint8)
    for i, c in enumerate((x*inv, y*inv, inv)):
        rgb[..., i] = np.rint((1+c) * 127.5)
    water.png(folder / "Sakhir_aggregate.png", rgb)
    return {"size": list(reversed(image.shape)), "tile_m": 8,
            "slope_rms": float(np.sqrt(np.mean(x*x + y*y)))}


def _uv(stage, path, name):
    node = UsdShade.Shader.Define(stage, path)
    node.CreateIdAttr("UsdPrimvarReader_float2")
    node.CreateInput("varname", T.String).Set(name)
    return node.CreateOutput("result", T.Float2)


def _texture(stage, path, uv, file, wrap="repeat"):
    node = UsdShade.Shader.Define(stage, path)
    node.CreateIdAttr("UsdUVTexture")
    node.CreateInput("st", T.Float2).ConnectToSource(uv)
    node.CreateInput("file", T.Asset).Set(Sdf.AssetPath(file))
    node.CreateInput("sourceColorSpace", T.Token).Set("raw")
    for axis in ("S", "T"):
        node.CreateInput("wrap"+axis, T.Token).Set(wrap)
    return node


def _normal_strength(node, gain):
    node.CreateInput("scale", T.Float4).Set(Gf.Vec4f(2*gain, 2*gain, 2, 1))
    node.CreateInput("bias", T.Float4).Set(Gf.Vec4f(-gain, -gain, -1, 0))


def pavement_hook(stage, measured):
    """Augment the dry base without disturbing original st or material tints."""
    def hook(mesh, material, chunk):
        m = chunk.material
        if m.name not in ROAD:
            return
        xy = chunk.positions[:, :2]
        def uv(name, values):
            pv = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(
                name, T.TexCoord2fArray, UsdGeom.Tokens.vertex)
            pv.Set(Vt.Vec2fArray.FromNumpy(np.ascontiguousarray(values, np.float32)))
        uv("st1", water.wet_uv(xy))
        # Asphalt + rubber share roadUV. Other paint/kerb sheets may carry a
        # unit-square or metric UV, so give their grain a separate projection.
        original = bool(m.texture and Path(m.texture).stem == "road")
        if not original:
            uv("st2", xy / 8.)
        key = str(material.GetPath())
        if key in measured:
            return
        measured[key] = m.name
        if original:
            grain = UsdShade.Shader.Get(stage, key+"/ST").GetOutput("result")
        else:
            grain = _uv(stage, key+"/PaverUV", "st2")
        normal = _texture(stage, key+"/Aggregate", grain,
                          "../textures/Sakhir_aggregate.png")
        _normal_strength(normal, 1. if m.name == "ASPHALT" else .55)
        surf = UsdShade.Shader.Get(stage, key+"/Surface")
        surf.CreateInput("normal", T.Normal3f).ConnectToSource(
            normal.CreateOutput("rgb", T.Float3))
    return hook


def wet_overrides(stage, path, finish):
    """Author only in the stronger wet variant, with the same geometry and UVs."""
    uv = _uv(stage, path+"/FilmUV", "st1")
    tex = _texture(stage, path+"/Film", uv, "./textures/Sakhir_film.png", "clamp")
    surf = UsdShade.Shader.Get(stage, path+"/Surface")
    tex.CreateInput("fallback", T.Float4).Set(Gf.Vec4f(.19, .83, .11, 1))
    for name, channel, fallback in zip(CHANNELS, "rgb", (.19, .83, .11)):
        param = surf.GetInput(name)
        param.Set(fallback)
        param.ConnectToSource(tex.CreateOutput(channel, T.Float))
    gain = {"ASPHALT": .66, "ROADPAINT": .90, "RUNOFF": .77}[finish]
    color = surf.GetInput("diffuseColor")
    color.Set(color.Get() * gain)
    tex = UsdShade.Shader.Get(stage, path+"/Albedo")
    if tex:
        scale = tex.GetInput("scale")
        tint = list(scale.Get())
        scale.Set(Gf.Vec4f(*(v * gain for v in tint[:3]), tint[3]))
    # Keep grain under a thinner, smoother clear coat. Do not move the road.
    _normal_strength(UsdShade.Shader.Get(stage, path+"/Aggregate"),
                     .38 if finish == "ASPHALT" else .24)
