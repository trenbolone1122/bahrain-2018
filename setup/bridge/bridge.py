"""Indexed apex/scene.h -> OpenUSD. No renderer or nonstandard geometry SDK.

The binary reader needs only NumPy. Authoring also requires usd-core. Geometry
is always in the source right-handed, Z-up metre frame; the caller sets stage
metadata, asset hierarchy and time codes. See smoke.py for a complete example.
"""
from dataclasses import dataclass
import hashlib
import os
from pathlib import Path
import shutil
import struct
import tempfile
from typing import Optional
import zlib

import numpy as np


FINISHES = ("PLAIN", "CARBON", "RUBBER", "ASPHALT", "PAINT", "CONCRETE",
            "FABRIC", "STEEL", "GLASS", "SKIN", "LEAF", "ROADPAINT",
            "WATER", "TURF", "RUNOFF", "BLADE")
_HEADER = struct.Struct("<8s5IQ")
_U32 = struct.Struct("<I")
_MAT = struct.Struct("<9fiiI")
_LAMP = struct.Struct("<12f")
_BLOCK = struct.Struct("<3I")


@dataclass(frozen=True)
class Material:
    color: tuple
    rough: float
    metal: float
    emit: tuple
    coat: float
    finish: int
    texture: Optional[str]
    metric_uv: bool
    emitter_proxy: bool
    quantized: bool

    @property
    def name(self):
        return FINISHES[self.finish] if 0 <= self.finish < len(FINISHES) else "OTHER"

    @property
    def twill(self):
        return self.name == "CARBON" and self.texture is None


@dataclass(frozen=True)
class Light:
    p: tuple
    u: tuple
    v: tuple
    emission: tuple


@dataclass(frozen=True)
class Header:
    materials: tuple
    lights: tuple
    meshes: int
    triangles: int


@dataclass(frozen=True)
class Chunk:
    material: Material
    positions: np.ndarray
    normals: np.ndarray
    uv: np.ndarray
    triangles: np.ndarray


def _record(f, layout):
    b = f.read(layout.size)
    if len(b) != layout.size:
        raise ValueError(f"{f.name}: truncated bridge metadata")
    return layout.unpack(b)


def _header(f):
    magic, version, nt, nm, nl, nb, nf = _record(f, _HEADER)
    if magic != b"BHSCN17!" or version != 1:
        raise ValueError(f"{f.name}: not a BHSCN17 version 1 scene")
    names, mats, lights = [], [], []
    for _ in range(nt):
        n, = _record(f, _U32)
        if n > 1048576:
            raise ValueError("invalid texture path length")
        names.append(f.read(n).decode("utf-8"))
    for _ in range(nm):
        a = _record(f, _MAT)
        finish, tex, flags = a[9:]
        if tex >= nt:
            raise ValueError("invalid texture index")
        mats.append(Material(a[:3], a[3], a[4], a[5:8], a[8], finish,
                             names[tex] if tex >= 0 else None,
                             tex == -2, bool(flags & 1), bool(flags & 2)))
    for _ in range(nl):
        a = _record(f, _LAMP)
        lights.append(Light(a[:3], a[3:6], a[6:9], a[9:12]))
    return Header(tuple(mats), tuple(lights), nb, nf)


def read_header(filepath):
    """Inspect the material and light palette without reading the geometry."""
    with open(filepath, "rb") as f:
        return _header(f)


def _chunks(f, header):
    size = os.fstat(f.fileno()).st_size
    total = 0
    for _ in range(header.meshes):
        index, nv, nf = _record(f, _BLOCK)
        if (index >= len(header.materials) or not 0 < nf <= 2**24 or
                not 0 < nv <= 3 * nf or f.tell() + 32 * nv + 12 * nf > size):
            raise ValueError(f"{f.name}: invalid or truncated mesh block")
        p = np.fromfile(f, "<f4", 3 * nv).reshape(nv, 3)
        n = np.fromfile(f, "<f4", 3 * nv).reshape(nv, 3)
        uv = np.fromfile(f, "<f4", 2 * nv).reshape(nv, 2)
        tri = np.fromfile(f, "<i4", 3 * nf).reshape(nf, 3)
        if tri.min() < 0 or tri.max() >= nv:
            raise ValueError(f"{f.name}: face references a missing vertex")
        total += nf
        yield Chunk(header.materials[index], p, n, uv, tri)
    if f.tell() != size or total != header.triangles:
        raise ValueError(f"{f.name}: inconsistent triangle count or trailing data")


def iter_meshes(filepath):
    """Yield one indexed NumPy chunk at a time, including hidden emitter proxies."""
    with open(filepath, "rb") as f:
        yield from _chunks(f, _header(f))


# P6 is top-down on disk. Preserve the row order in the PNG and leave st
# unchanged: UsdUVTexture and the source both use lower-left (0, 0) UVs.
def _ppm_token(f):
    c = f.read(1)
    while c.isspace() or c == b"#":
        if c == b"#":
            f.readline()
        c = f.read(1)
    token = bytearray()
    while c and not c.isspace() and len(token) < 32:
        token.extend(c)
        c = f.read(1)
    if not token or not c.isspace():
        raise ValueError(f"{f.name}: invalid PPM header")
    if c == b"\r" and f.peek(1)[:1] == b"\n":
        f.read(1)
    return bytes(token)


def _png_chunk(f, kind, payload):
    f.write(struct.pack(">I", len(payload)))
    f.write(kind)
    f.write(payload)
    f.write(struct.pack(">I", zlib.crc32(payload, zlib.crc32(kind))))


def _png(path, width, height, blocks, srgb=False):
    """Stream RGB8 PNGs to a sibling file and atomically publish on completion."""
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = tempfile.NamedTemporaryFile(dir=path.parent, suffix=".png.tmp", delete=False)
    try:
        with tmp as f:
            f.write(b"\x89PNG\r\n\x1a\n")
            _png_chunk(f, b"IHDR", struct.pack(">2I5B", width, height, 8, 2, 0, 0, 0))
            if srgb:
                _png_chunk(f, b"sRGB", b"\0")
            encoder = zlib.compressobj(3)
            rows = 0
            for pixels in blocks:
                count = len(pixels)
                # PNG Sub predictor in uint8 space; memory bounded by strip size.
                strip = np.empty((count, 1 + 3 * width), dtype=np.uint8)
                strip[:, 0] = 1
                strip[:, 1:4] = pixels[:, 0]
                strip[:, 4:] = (pixels[:, 1:] - pixels[:, :-1]).reshape(count, -1)
                data = encoder.compress(strip)
                if data:
                    _png_chunk(f, b"IDAT", data)
                rows += count
            if rows != height:
                raise ValueError("incomplete PNG image")
            _png_chunk(f, b"IDAT", encoder.flush())
            _png_chunk(f, b"IEND", b"")
        os.replace(tmp.name, path)
    finally:
        Path(tmp.name).unlink(missing_ok=True)


def ppm_to_png(source, destination):
    """Convert 8/16-bit binary P6 with comments to a portable sRGB PNG."""
    with open(source, "rb") as f:
        if _ppm_token(f) != b"P6":
            raise ValueError(f"{source}: expected a P6 image")
        w, h, maximum = (int(_ppm_token(f)) for _ in range(3))
        if not (0 < w <= 32768 and 0 < h <= 32768 and 0 < maximum <= 65535):
            raise ValueError(f"{source}: unsupported dimensions or precision")

        def rows():
            dtype = np.dtype("u1" if maximum < 256 else ">u2")
            step = max(1, 1048576 // (3 * w))
            for y in range(0, h, step):
                count = min(step, h - y)
                data = f.read(count * w * 3 * dtype.itemsize)
                if len(data) != count * w * 3 * dtype.itemsize:
                    raise ValueError(f"{source}: truncated PPM")
                pixels = np.frombuffer(data, dtype=dtype).reshape(count, w, 3)
                if maximum != 255:
                    scaled = (pixels.astype(np.uint32) * 255 + maximum // 2) // maximum
                    pixels = np.minimum(scaled, 255).astype(np.uint8)
                yield pixels
        _png(Path(destination), w, h, rows(), srgb=True)


def _texture(name, out):
    rel = Path(name.replace("\\", "/"))
    if rel.is_absolute() or ".." in rel.parts or not rel.name:
        raise ValueError(f"expected relative asset path: {name!r}")
    stripped = Path(*rel.parts[1:]) if rel.parts[0] == "assets" else rel
    roots = [Path(__file__).resolve().parents[2] / "apex", out]
    if os.environ.get("BRIDGE_TEXTURE_ROOT"):
        roots.insert(0, Path(os.environ["BRIDGE_TEXTURE_ROOT"]))
    source = next((base / key for base in roots for key in (rel, stripped)
                   if (base / key).is_file()), None)
    if source is None:
        raise FileNotFoundError(f"{name} not found under {roots}; build PPMs or set BRIDGE_TEXTURE_ROOT")
    dest = out / stripped.with_suffix(".png")
    if dest.is_file() and dest.stat().st_mtime_ns >= source.stat().st_mtime_ns:
        return dest
    if source.suffix.lower() == ".png":
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source, dest)
    else:
        ppm_to_png(source, dest)
    return dest


def _carbon_maps(out):
    # Four 2 mm tows per 8 mm repeat; tangent-space slopes and strand tint
    # approximate the analytic 2-over/2-under finish in apex/shading.cuh.
    albedo, normal = out / "twill_2x2_linear.png", out / "twill_2x2_normal.png"
    if albedo.is_file() and normal.is_file():
        return albedo, normal
    n = 256
    y, x = (np.indices((n, n), dtype=np.float32) + 0.5) * (4.0 / n)
    y = 4.0 - y
    ix, iy = np.floor(x), np.floor(y)
    k = np.mod(ix - iy, 4)
    warp = k < 2
    u = np.where(warp, x - ix, y - iy)
    v = np.where(warp, 1 - k + y - iy, k - 2 + x - ix) - 1.0
    gap = np.clip(10 * np.minimum(u, 1 - u), 0, 1)
    streak = np.sin(2 * np.pi * (17.0 * u + 0.08 * v))
    tint = (0.35 + 0.65 * gap) * (0.89 + 0.08 * streak)
    cross, along = 0.26 * (2 * u - 1) + 0.035 * streak, 0.19 * v**3
    vec = np.stack([np.where(warp, cross, along), np.where(warp, along, cross),
                    np.ones_like(u)], axis=2)
    vec /= np.linalg.norm(vec, axis=2, keepdims=True)
    rgb = np.repeat(np.rint(255 * tint)[..., None], 3, axis=2).astype(np.uint8)
    _png(albedo, n, n, [rgb])
    _png(normal, n, n, [np.rint((vec + 1) * 127.5).astype(np.uint8)])
    return albedo, normal


def _relative(stage, file):
    layer = stage.GetEditTarget().GetLayer()
    original = layer.realPath or stage.GetRootLayer().realPath
    anchor = Path(original).parent if original else Path.cwd()
    rel = Path(os.path.relpath(file, anchor)).as_posix()
    return rel if rel.startswith("../") else "./" + rel


def _sampler(stage, path, uv, file, scale, raw=False, bias=None):
    from pxr import Gf, Sdf, UsdShade
    t = Sdf.ValueTypeNames
    image = UsdShade.Shader.Define(stage, path)
    image.CreateIdAttr("UsdUVTexture")
    image.CreateInput("file", t.Asset).Set(Sdf.AssetPath(file))
    image.CreateInput("sourceColorSpace", t.Token).Set("raw" if raw else "sRGB")
    image.CreateInput("wrapS", t.Token).Set("repeat")
    image.CreateInput("wrapT", t.Token).Set("repeat")
    image.CreateInput("scale", t.Float4).Set(Gf.Vec4f(*scale))
    if bias is not None:
        image.CreateInput("bias", t.Float4).Set(Gf.Vec4f(*bias))
    image.CreateInput("st", t.Float2).ConnectToSource(uv)
    return image.CreateOutput("rgb", t.Float3)


def _material(stage, looks, m, out, wet):
    from pxr import Gf, Sdf, UsdShade
    t = Sdf.ValueTypeNames
    rough, metal, coat = m.rough, m.metal, m.coat
    coat_rough, opacity = (0.045 if m.name == "PAINT" else 0.12), 1.0
    if m.name == "CARBON":
        rough, metal, coat_rough = max(0.42, rough), 0.0, m.rough
    elif m.name == "GLASS":
        transmission = sum(c * w for c, w in zip(m.color, (0.2126, 0.7152, 0.0722)))
        opacity = max(0.06, 1 - transmission * (1 - metal))
        metal = 0.0
    elif m.name == "STEEL" and metal <= 0:
        metal = 1.0
    elif m.name in ("FABRIC", "RUBBER", "SKIN", "LEAF", "TURF", "BLADE"):
        metal = 0.0
    if wet and m.name in ("ASPHALT", "ROADPAINT", "RUNOFF", "RUBBER"):
        rough = min(rough, 0.32 if m.name == "RUBBER" else 0.23)
        coat, coat_rough = max(coat, 0.72), 0.12
    image, normal = None, None
    if m.texture:
        image = _relative(stage, _texture(m.texture, out))
    elif m.twill:
        image, normal = (_relative(stage, f) for f in _carbon_maps(out))
    # Stable across repeated imports, independent of the source material index.
    ident = (m, rough, metal, coat, coat_rough, opacity, image, normal)
    key = hashlib.blake2s(repr(ident).encode(), digest_size=8).hexdigest()
    path = looks.AppendChild(f"{m.name}_{key}")
    existing = UsdShade.Material.Get(stage, path)
    if existing:
        return existing
    material = UsdShade.Material.Define(stage, path)
    material.GetPrim().SetCustomDataByKey("bridge:finish", m.name)
    shader = UsdShade.Shader.Define(stage, path.AppendChild("Surface"))
    shader.CreateIdAttr("UsdPreviewSurface")
    color = shader.CreateInput("diffuseColor", t.Color3f)
    color.Set(Gf.Vec3f(*m.color))
    for name, value in (("roughness", rough), ("metallic", metal), ("clearcoat", coat),
                        ("clearcoatRoughness", coat_rough), ("opacity", opacity)):
        shader.CreateInput(name, t.Float).Set(max(0.0, min(value, 1.0)))
    shader.CreateInput("emissiveColor", t.Color3f).Set(Gf.Vec3f(*m.emit))
    if image:
        st = UsdShade.Shader.Define(stage, path.AppendChild("ST"))
        st.CreateIdAttr("UsdPrimvarReader_float2")
        st.CreateInput("varname", t.String).Set("weaveST" if m.twill else "st")
        uv = st.CreateOutput("result", t.Float2)
        rgb = _sampler(stage, path.AppendChild("Albedo"), uv, image, (*m.color, 1), m.twill)
        color.ConnectToSource(rgb)
        if normal:
            n = _sampler(stage, path.AppendChild("Normal"), uv, normal,
                         (2, 2, 2, 1), True, (-1, -1, -1, 0))
            shader.CreateInput("normal", t.Normal3f).ConnectToSource(n)
    material.CreateSurfaceOutput().ConnectToSource(shader.CreateOutput("surface", t.Token))
    return material


def _author_mesh(stage, path, c, material):
    from pxr import Sdf, UsdGeom, UsdShade, Vt
    t = UsdGeom.Tokens
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreateSubdivisionSchemeAttr(t.none)
    mesh.CreateOrientationAttr(t.rightHanded)
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(c.positions))
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(c.triangles), 3, np.int32)))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(c.triangles.ravel()))
    mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(c.normals))
    mesh.SetNormalsInterpolation(t.vertex)
    bound = np.stack((c.positions.min(axis=0), c.positions.max(axis=0)))
    mesh.CreateExtentAttr(Vt.Vec3fArray.FromNumpy(bound))
    mesh.CreateDisplayColorAttr([c.material.color])
    api = UsdGeom.PrimvarsAPI(mesh)

    def coords(name, array, interpolation):
        pv = api.CreatePrimvar(name, Sdf.ValueTypeNames.TexCoord2fArray, interpolation)
        pv.Set(Vt.Vec2fArray.FromNumpy(np.ascontiguousarray(array, dtype=np.float32)))

    coords("st", c.uv, t.vertex)
    if c.material.twill:
        if c.material.metric_uv:
            coords("weaveST", c.uv * 125.0, t.vertex)
        else:
            # Dominant-plane projection per triangle avoids stretching seams
            # across curved non-metric parts. Never overwrite the input st.
            axis = np.abs(c.normals[c.triangles].sum(axis=1)).argmax(axis=1)
            plane = (axis[:, None, None] + np.array([1, 2])) % 3
            xy = np.take_along_axis(c.positions[c.triangles], plane, axis=2)
            coords("weaveST", xy.reshape(-1, 2) * 125.0, t.faceVarying)
    if c.material.emitter_proxy:
        mesh.CreateVisibilityAttr(t.invisible)
        mesh.GetPrim().SetCustomDataByKey("bridge:emitterProxy", True)
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(material)
    return mesh


def _author_light(stage, path, light):
    from pxr import Gf, UsdLux
    p, u, v, rgb = np.asarray((light.p, light.u, light.v, light.emission), np.float64)
    n = np.cross(u, v)
    w, h, a = (np.linalg.norm(x) for x in (u, v, n))
    if (not np.isfinite((p, u, v, rgb)).all() or a <= 0 or rgb.min() < 0):
        raise ValueError(f"{path}: bad area light")
    # USD row-vector transforms; RectLight shines down local -Z. Reflect
    # both local Y and Z so the matrix retains positive handedness.
    matrix = np.eye(4)
    matrix[:, :3] = [u / w, -v / h, -n / a, p]
    rect = UsdLux.RectLight.Define(stage, path)
    rect.MakeMatrixXform().Set(Gf.Matrix4d(matrix.tolist()))
    rect.CreateWidthAttr(float(2 * w))
    rect.CreateHeightAttr(float(2 * h))
    peak = float(rgb.max())
    rect.CreateColorAttr(Gf.Vec3f(*(rgb / (peak or 1)).tolist()))
    rect.CreateIntensityAttr(peak)
    rect.CreateNormalizeAttr(False)
    rect.CreateExposureAttr(0.0)
    return rect


def import_scene(stage, path, filepath, texture_dir, wet=False, *,
                 looks_path=None, mesh_hook=None):
    """Author a new assembly and return counts; the caller owns saving the layer.

    texture_dir is a PNG output directory; set BRIDGE_TEXTURE_ROOT for input
    PPMs outside apex/assets. Use a file-backed edit layer for portable assets.
    A shared looks_path must remain inside the referenced asset root.
    mesh_hook(UsdGeom.Mesh, UsdShade.Material, Chunk) runs after each binding.
    wet=True provides a uniform finish override, not a simulated water mask.
    """
    from pxr import Sdf, UsdGeom
    path = Sdf.Path(str(path))
    looks = Sdf.Path(str(looks_path)) if looks_path else path.AppendChild("Looks")
    for p in (path, looks):
        if not p.IsAbsolutePath() or not p.IsPrimPath():
            raise ValueError(f"requires absolute USD prim path, got {p}")
    out = Path(texture_dir).resolve()
    with open(filepath, "rb") as f:
        header = _header(f)
        if not stage.GetPrimAtPath(path):
            UsdGeom.Xform.Define(stage, path)
        geo = path.AppendChild("Geometry")
        UsdGeom.Scope.Define(stage, geo)
        if not stage.GetPrimAtPath(looks):
            UsdGeom.Scope.Define(stage, looks)
        materials = {}
        vertices = proxies = 0
        for i, c in enumerate(_chunks(f, header)):
            m = c.material
            if m not in materials:
                materials[m] = _material(stage, looks, m, out, wet)
            mesh = _author_mesh(stage, geo.AppendChild(f"{m.name}_{i:04d}"), c, materials[m])
            vertices += len(c.positions)
            if m.emitter_proxy:
                proxies += len(c.triangles)
            if mesh_hook is not None:
                mesh_hook(mesh, materials[m], c)
        if header.lights:
            lights = path.AppendChild("Lights")
            UsdGeom.Scope.Define(stage, lights)
            for i, light in enumerate(header.lights):
                _author_light(stage, lights.AppendChild(f"Rect_{i:04d}"), light)
    return dict(meshes=header.meshes, triangles=header.triangles, vertices=vertices,
                materials=len(materials), lights=len(header.lights),
                emitter_proxy_triangles=proxies,
                quantized_materials=sum(m.quantized for m in materials))


def add_instance(stage, path, prototype_path, matrix=None):
    """Reference an identity prototype, optionally with a USD row-vector matrix.

    Place the prototype beneath a hidden parent, not on an invisible prim.
    Unlike a PointInstancer, this also preserves arbitrary affine shear.
    """
    from pxr import Gf, Sdf, UsdGeom
    if not stage.GetPrimAtPath(prototype_path):
        raise ValueError(f"prototype does not exist: {prototype_path}")
    xform = UsdGeom.Xform.Define(stage, path)
    xform.GetPrim().GetReferences().AddInternalReference(Sdf.Path(str(prototype_path)))
    xform.GetPrim().SetInstanceable(True)
    if matrix is not None:
        xform.MakeMatrixXform().Set(Gf.Matrix4d(np.asarray(matrix, np.float64).tolist()))
    return xform


def add_instances(stage, path, prototype_paths, proto_indices, positions,
                  orientations=None, scales=None):
    """Point-instanced placements. Orientations are quaternions in w,x,y,z order.

    Author prototypes under the instancer itself so they are not also drawn as
    standalone geometry. Do not mark those children invisible.
    """
    from pxr import Sdf, UsdGeom, Vt
    targets = [Sdf.Path(str(p)) for p in prototype_paths]
    if not targets or not all(stage.GetPrimAtPath(p) for p in targets):
        raise ValueError("missing PointInstancer prototypes")
    ids = np.ascontiguousarray(proto_indices, np.int32).reshape(-1)
    if len(ids) and (ids.min() < 0 or ids.max() >= len(targets)):
        raise ValueError("PointInstancer prototype index out of range")

    def vectors(values, width):
        array = np.ascontiguousarray(values, np.float32).reshape(-1, width)
        if len(array) != len(ids) or not np.isfinite(array).all():
            raise ValueError("invalid PointInstancer transforms")
        return array

    inst = UsdGeom.PointInstancer.Define(stage, path)
    inst.CreatePrototypesRel().SetTargets(targets)
    inst.CreateProtoIndicesAttr(Vt.IntArray.FromNumpy(ids))
    inst.CreatePositionsAttr(Vt.Vec3fArray.FromNumpy(vectors(positions, 3)))
    if orientations is not None:
        q = vectors(orientations, 4)
        norm = np.linalg.norm(q, axis=1, keepdims=True)
        if (norm == 0).any():
            raise ValueError("zero-length instance orientation")
        # Vt.QuathArray's NumPy memory layout is imaginary XYZ then real W.
        xyzw = np.ascontiguousarray((q / norm)[:, [1, 2, 3, 0]], np.float16)
        inst.CreateOrientationsAttr(Vt.QuathArray.FromNumpy(xyzw))
    if scales is not None:
        inst.CreateScalesAttr(Vt.Vec3fArray.FromNumpy(vectors(scales, 3)))
    return inst
