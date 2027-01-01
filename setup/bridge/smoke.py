"""Run from any directory: python setup/bridge/smoke.py. No persistent outputs."""
import json
import os
from pathlib import Path
import struct
import subprocess
from tempfile import TemporaryDirectory
import zlib

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdLux, UsdShade
from bridge import (add_instance, add_instances, import_scene, iter_meshes,
                    ppm_to_png, read_header)


def check_png(file, reference):
    """Independent check of the generated PNG CRCs, pixels and row order."""
    data = Path(file).read_bytes()
    assert data[:8] == b"\x89PNG\r\n\x1a\n"
    offset, payload = 8, bytearray()
    while offset < len(data):
        n, tag = struct.unpack_from(">I4s", data, offset)
        block = data[offset + 8:offset + n + 8]
        assert zlib.crc32(tag + block) == struct.unpack_from(">I", data, offset + n + 8)[0]
        if tag == b"IDAT":
            payload.extend(block)
        offset += 12 + n
    h, w = reference.shape[:2]
    scan = np.frombuffer(zlib.decompress(payload), np.uint8).reshape(h, 1 + 3 * w)
    assert (scan[:, 0] == 1).all()
    actual = np.cumsum(scan[:, 1:].reshape(h, w, 3), axis=1, dtype=np.uint8)
    np.testing.assert_array_equal(actual, reference)


def test(work):
    here = Path(__file__).resolve().parent
    apex = here.parents[1] / "apex"
    exe, source, small = work / "fixture", work / "box.bin", work / "palette.bin"
    subprocess.run([os.getenv("CXX", "g++"), "-std=c++17", "-O1", "-I", str(apex),
                    here / "smoke.cpp", apex / "scene.cpp", "-o", exe], check=True)
    subprocess.run([exe, source, small], check=True)
    meta = read_header(source)
    assert (meta.triangles, meta.meshes, len(meta.materials), len(meta.lights)) == (22, 5, 5, 2)
    chunks = list(iter_meshes(source))
    cube = chunks[0]
    assert len(cube.triangles) == 12 and len(cube.positions) == 24
    assert len(np.unique(cube.positions, axis=0)) == 8
    assert [len(c.triangles) for c in iter_meshes(small)] == [5, 5, 5, 1]
    mat, = read_header(small).materials
    assert mat.quantized and abs(mat.color[0] - .25035) < 1e-6

    (work / "assets").mkdir()
    os.environ["BRIDGE_TEXTURE_ROOT"] = str(work)
    # First channel deliberately matches newline: do not strip pixel bytes.
    rgb = np.array([[[10, 0, 0], [0, 255, 0]], [[0, 0, 255], [255, 255, 255]]], np.uint8)
    ppm = work / "assets/check.ppm"
    ppm.write_bytes(b"P6\n# colour orientation\n2 2\n255\n" + rgb.tobytes())
    hi = work / "test16.ppm"
    hi.write_bytes(b"P6\r\n2 2\r\n65535\r\n" + (rgb.astype(np.uint16)*257).astype(">u2").tobytes())
    ppm_to_png(hi, work / "test16.png")
    check_png(work / "test16.png", rgb)

    usd, out = work / "scene.usdc", work / "textures"
    stage = Usd.Stage.CreateNew(str(usd))
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    stage.SetTimeCodesPerSecond(120)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    hook = []
    stats = import_scene(stage, "/World/Fixture", source, out, looks_path="/World/Looks",
                         mesh_hook=lambda mesh, material, c: hook.append(mesh.GetPath()))
    assert (stats["triangles"], stats["vertices"], stats["emitter_proxy_triangles"]) == (22, 44, 4)
    check_png(out / "check.png", rgb)
    import_scene(stage, "/World/Wet", source, out, wet=True, looks_path="/World/Looks")
    assert len(stage.GetPrimAtPath("/World/Looks").GetChildren()) == 6

    # Use a self-contained prototype with bindings beneath its own root.
    holder = UsdGeom.Scope.Define(stage, "/World/Library")
    holder.MakeInvisible()
    import_scene(stage, "/World/Library/Strip", small, out)
    shear = np.eye(4)
    shear[0, 2], shear[3, 0] = .15, 2.0
    for i in range(2):
        add_instance(stage, f"/World/Strip{i}", "/World/Library/Strip", shear)
        shear[3, 0] += 1
    inst = UsdGeom.PointInstancer.Define(stage, "/World/Array")
    prototype = "/World/Array/Proto"
    UsdGeom.Cube.Define(stage, prototype)
    add_instances(stage, inst.GetPath(), [prototype], [0, 0], [[0, 0, 0], [1, 2, 3]],
                  orientations=[[1, 0, 0, 0], [0, 0, 0, 1]], scales=[[1, 1, 1], [2, 2, 2]])
    stage.GetRootLayer().Save()
    del stage

    stage = Usd.Stage.Open(str(usd))
    assert stage.GetDefaultPrim().GetPath() == "/World"
    assert len(hook) == len(chunks)
    for path, c in zip(hook, chunks):
        mesh = UsdGeom.Mesh.Get(stage, path)
        assert mesh.GetSubdivisionSchemeAttr().Get() == UsdGeom.Tokens.none
        assert mesh.GetNormalsInterpolation() == UsdGeom.Tokens.vertex
        assert all(x == 3 for x in mesh.GetFaceVertexCountsAttr().Get())
        np.testing.assert_array_equal(mesh.GetPointsAttr().Get(), c.positions)
        np.testing.assert_array_equal(mesh.GetNormalsAttr().Get(), c.normals)
        np.testing.assert_array_equal(mesh.GetFaceVertexIndicesAttr().Get(), c.triangles.ravel())
        st = UsdGeom.PrimvarsAPI(mesh).GetPrimvar("st")
        assert st.GetInterpolation() == UsdGeom.Tokens.vertex
        np.testing.assert_array_equal(st.Get(), c.uv)
        assert (mesh.ComputeVisibility() == "invisible") == c.material.emitter_proxy
        material, _ = UsdShade.MaterialBindingAPI(mesh).ComputeBoundMaterial()
        surf = UsdShade.Shader.Get(stage, material.GetPath().AppendChild("Surface"))
        assert material.GetSurfaceOutput().HasConnectedSource()
        assert surf.GetIdAttr().Get() == "UsdPreviewSurface"
        if c.material.twill:
            uv = UsdGeom.PrimvarsAPI(mesh).GetPrimvar("weaveST")
            assert len(uv.Get()) == (4 if c.material.metric_uv else 6)
            assert surf.GetInput("normal").HasConnectedSource()
        if c.material.texture or c.material.twill:
            assert surf.GetInput("diffuseColor").HasConnectedSource()
            for node in ("Albedo", "Normal") if c.material.twill else ("Albedo",):
                sampler = UsdShade.Shader.Get(stage, material.GetPath().AppendChild(node))
                tex = sampler.GetInput("file").Get()
                assert tex.path.startswith("./textures/") and Path(tex.resolvedPath).is_file()

    lamp = UsdLux.RectLight.Get(stage, "/World/Fixture/Lights/Rect_0000")
    matrix = lamp.GetLocalTransformation()
    np.testing.assert_allclose(matrix.TransformDir(Gf.Vec3d(0, 0, -1)), [0, -.6, -.8], atol=1e-6)
    assert lamp.GetNormalizeAttr().Get() is False
    assert lamp.GetIntensityAttr().Get() == 8.0
    np.testing.assert_allclose(lamp.GetColorAttr().Get(), [.5, .75, 1.0])
    np.testing.assert_allclose([lamp.GetWidthAttr().Get(), lamp.GetHeightAttr().Get()], [1., .5])
    one, two = (stage.GetPrimAtPath(f"/World/Strip{i}") for i in range(2))
    assert one.IsInstance() and one.GetPrototype() == two.GetPrototype()
    assert UsdGeom.Xform(one).GetLocalTransformation()[0][2] == .15
    array = UsdGeom.PointInstancer.Get(stage, "/World/Array")
    assert array.GetOrientationsAttr().Get()[0].GetReal() == 1
    assert array.GetOrientationsAttr().Get()[1].GetImaginary()[2] == 1
    return {"bridge": "PASS", "usd": Usd.GetVersion(), "numpy": np.__version__,
            "cube_faces": 12, "cube_vertices": 24, "palette_chunks": 4,
            "reopened": True, "relative_textures": True, "native_instances": 2,
            "point_instances": 2, "dry_scene": stats}


if __name__ == "__main__":
    with TemporaryDirectory(prefix="bridge-check-") as workdir:
        print(json.dumps(test(Path(workdir)), sort_keys=True))
