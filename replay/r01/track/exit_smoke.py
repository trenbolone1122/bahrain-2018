"""CPU-only composition and grade tests. No renderer, production USD or network."""
from contextlib import redirect_stdout
import io
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

# Load this folder's test helper before author imports setup/bridge.
import smoke
import author
import boards
import climb
import exit_finish as finish
import look
import road_finish as road


def grade():
    """Every coincident integer-station edge sample in setup/targets/road.npz."""
    source = Path(__file__).resolve().parents[3]/"setup/targets/road.npz"
    with np.load(source, allow_pickle=False) as data:
        xyz = data["points"].astype(float)
    s = np.arange(1010., 1201.)
    p, left, wl, wr = climb.road(s)
    errors = []
    for edge in (wl+.12, -wr-.12):
        q = p+left*edge[:, None]
        i = np.argmin(np.sum((xyz[:, :2]-q[0])**2, axis=-1))
        original = xyz[i+13*np.arange(len(s))]
        errors.append(np.abs(original-np.c_[q, climb.ground(q)[0]]))
    maximum = np.vstack(errors).max(axis=0)
    assert maximum.max() < .0001, maximum
    s = np.arange(1010., 1360.5, .5)
    for side, old, new in ((1, .13, .24), (-1, .22, .22)):
        a, b = climb.stripe(s, side)
        assert np.allclose((b-a)[[0, -1]], old)
        assert np.allclose((b-a)[(s >= 1035) & (s <= 1336)], new)
        assert np.all(a >= -old-1e-6) and np.all(b >= -1e-6)
        for w in (0., .65, 1.):
            lo, hi = climb.worn_edge(s, side, w)
            assert np.max(lo-a) < .023 and np.max(b-hi) < .035
            assert np.max(np.abs((hi-lo)-(b-a))) < .012
            assert np.allclose((hi-lo)[[0, -1]], old)
            if w == 0.:
                assert np.array_equal(lo, a) and np.array_equal(hi, b)
    return list(maximum*1000)


def marks():
    """Check the same deposit crosses all three pigments, in metres."""
    d = np.broadcast_to([5.8, 6.96, 8.35], (4, 3))
    s = np.array([1124.5, 1131.0, 1227., 1245.])[:, None] - d*np.array([1.85, 1.85, 1.35, 1.35])[:, None]
    vals = np.column_stack((
        climb.asphalt(s[:, 0], d[:, 0], 7., 7., wear=1.),
        climb.pigment(s[:, 1], d[:, 1], 0., 1.),
        climb.sand(s[:, 2], d[:, 2], 1.3, wear=1.)))
    assert np.all(vals[0] < vals[1]-.12), vals
    assert np.all(vals[2] < vals[3]-.10), vals
    assert np.all((vals >= .28) & (vals <= 1.15))
    return np.round(vals, 3).tolist()


def fixture(root):
    smoke.fixture(root)
    os.environ["BRIDGE_TEXTURE_ROOT"] = str(root)
    with redirect_stdout(io.StringIO()):
        author.build(root, root/"track", resolution=(128, 40))
        look.build(root/"track"/author.ENTRY, root/"look")
        road.build(root/"look"/look.ENTRY, root/"road", contrast=.36, dry_rough=.89,
                   wet_rough=.78, coat=.08)
    board = root/boards.ENTRY
    layer = boards.wrapper(root/"road"/road.ENTRY, board)
    stage = Usd.Stage.Open(layer)
    for branch in (boards.PIT, boards.EDITION):
        prim = UsdGeom.Xform.Define(stage, branch).GetPrim()
        state = prim.CreateAttribute("display:drawing", Sdf.ValueTypeNames.String)
        state.Set("first", 0)
        state.Set("second", 75)
    # The common tiny scene has only one source asphalt tone. Supply a
    # family of references to it to exercise real per-batch selection.
    sample = stage.GetPrimAtPath(road.LOOKS[0]).GetChildren()[0].GetPath()
    for i in range(34, 117, 2):
        path = Sdf.Path(road.LOOKS[1]+f"/ASPHALT_Sample{i}")
        mat = UsdShade.Material.Define(stage, path)
        assert mat.GetPrim().GetReferences().AddInternalReference(sample)
        scale = road.node(stage, path, "Albedo").GetInput("scale")
        scale.Set(Gf.Vec4f(*(finish.ROAD_TINT*(i*.01)), 1.))
    assert layer.Save() and not stage.GetCompositionErrors()
    return board


def test(root, wear):
    source = fixture(root)
    control = {p: p.read_bytes() for p in root.rglob("*") if p.is_file()}
    out = root/"climb"
    options = dict(white_gain=1.045, sand_gain=1.18, wear=wear) if wear else {}
    report = finish.build(source, out, **options, _limits=(1103., 1128.))
    assert report["ok"] and report["material_range"]["count"] == 42
    assert report["wear"] == wear
    assert (report["meshes"]["LinePlusD"]["batches"] > 1) == bool(wear)
    assert report["meshes"]["Paving"]["batches"] >= 20
    with Image.open(out/finish.SAND) as image:
        highest = max(t[1] for t in image.getextrema())
    assert 1.12*((highest/255+.055)/1.055)**2.4 <= 1.
    assert sum(p.stat().st_size for p in root.rglob("*") if p.is_file()) < 5_000_000
    stage = Usd.Stage.CreateInMemory()
    track = UsdGeom.Xform.Define(stage, boards.TRACK).GetPrim()
    assert track.GetReferences().SetReferences([Sdf.Reference(str(out/finish.ENTRY), boards.TRACK)])
    for mode in ("dry", "wet", "dry"):
        assert track.GetVariantSet("weather").SetVariantSelection(mode)
        for path in (boards.PIT, boards.EDITION):
            state = stage.GetPrimAtPath(path).GetAttribute("display:drawing")
            assert (state.Get(20), state.Get(985)) == ("first", "second")
        assert not stage.GetCompositionErrors()
    assert all(p.read_bytes() == data for p, data in control.items())

    # Exercise the entire 350 m grid and extreme cells without persisting a
    # full-size scene. Use a separate in-memory stage and the same bindings.
    full = Usd.Stage.CreateInMemory()
    track = UsdGeom.Xform.Define(full, boards.TRACK).GetPrim()
    assert track.GetReferences().AddReference(str(source), boards.TRACK)
    palette, edge = finish.sources(full)[:2]
    UsdGeom.Scope.Define(full, finish.ROOT)
    sand = finish.materials(full, edge, finish.SAND_TINT, 1., wear)
    records = finish.geometry(full, palette, sand, finish.LIMITS, wear)
    total = 0
    for name in records:
        for prim in full.GetPrimAtPath(finish.ROOT+"/"+name).GetChildren():
            mesh = UsdGeom.Mesh(prim)
            xyz = np.asarray(mesh.GetPointsAttr().Get())
            tri = np.asarray(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1, 3)
            a, b, c = (xyz[tri[:, j]] for j in range(3))
            assert np.all(np.cross(b-a, c-a)[:, 2] > 0)
            assert np.all(np.asarray(mesh.GetNormalsAttr().Get())[:, 2] > .999)
            height = xyz[:, 2]-climb.ground(xyz[:, :2])[0]
            if name.startswith("Joint"):
                assert np.allclose(height, .00158, atol=.000004, rtol=0)
            elif name == "Paving":
                assert height.min() >= .001436 and height.max() <= .003454
            elif name.startswith("Line"):
                assert np.allclose(height, .00393, atol=.000004, rtol=0)
            elif name.startswith("Sand"):
                assert np.allclose(height, .00044, atol=.000004, rtol=0)
            total += len(tri)
    assert total == (372400 if wear else 364000) and not full.GetCompositionErrors()
    print(json.dumps(dict(smoke="PASS", wear=wear, usd=Usd.GetVersion(), max_edge_error_mm=grade(),
                          reduced_triangles=report["triangles"], full_in_memory_triangles=total,
                          reduced_geometry_bytes=report["geometry_bytes"],
                          worn_mark_ratios=marks() if wear else None,
                          source_files_unchanged=len(control), checked=report["checked"])))


if __name__ == "__main__":
    for amount in (0., 1.):
        with TemporaryDirectory(prefix="sakhir-climb-") as tmp:
            test(Path(tmp), amount)
