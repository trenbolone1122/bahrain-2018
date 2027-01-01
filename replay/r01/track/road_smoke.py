"""Small CPU-only composition check. The synthetic cards are not render assets."""
from contextlib import redirect_stdout
import io
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory

from pxr import Sdf, Usd, UsdGeom

# Import first: author prepends setup/bridge, which has its own smoke.py.
import smoke
import author
import boards
import look
import road_finish as road


def test(root):
    smoke.fixture(root)
    os.environ["BRIDGE_TEXTURE_ROOT"] = str(root)
    with redirect_stdout(io.StringIO()):
        author.build(root, root/"track", resolution=(128, 40))
        look.build(root/"track"/author.ENTRY, root/"look")
    board = root/boards.ENTRY
    layer = boards.wrapper(root/"look"/look.ENTRY, board)
    stage = Usd.Stage.Open(layer)
    for branch in (boards.PIT, boards.EDITION):
        card = UsdGeom.Xform.Define(stage, branch)
        state = card.GetPrim().CreateAttribute("display:drawing", Sdf.ValueTypeNames.String)
        state.Set("first", 0)
        state.Set("second", 75)
    layer.Save()
    del stage, layer
    control = {p: p.read_bytes() for p in root.rglob("*") if p.is_file()}
    for i, contrast in enumerate((1., 0.)):
        out = root/("road"+str(i))
        report = road.build(board, out, contrast=contrast)
        assert report["ok"] and report["binder"]["size"] == [32, 32]
        assert report["film"]["size"] == [128, 40] and report["film"]["max"][1] < 30
        assert (out/road.ALBEDO).exists() == bool(contrast)
        parent = Usd.Stage.CreateInMemory()
        track = UsdGeom.Xform.Define(parent, road.TRACK).GetPrim()
        assert track.GetReferences().SetReferences([Sdf.Reference(str(out/road.ENTRY), road.TRACK)])
        for mode in ("dry", "wet", "dry"):
            assert track.GetVariantSet("weather").SetVariantSelection(mode)
            mat = parent.GetPrimAtPath(road.LOOKS[0]).GetChildren()[0]
            source = mat.GetChild("Surface").GetAttribute("inputs:roughness").GetConnections()
            node = "DryBinder" if mode == "dry" else "Film"
            assert source == [mat.GetPath().AppendPath(node+".outputs:r")]
            for branch in (boards.PIT, boards.EDITION):
                state = parent.GetPrimAtPath(branch).GetAttribute("display:drawing")
                assert (state.Get(12), state.Get(112)) == ("first", "second")
            assert not parent.GetCompositionErrors()
        assert all(p.read_bytes() == data for p, data in control.items())
    print(json.dumps(dict(smoke="PASS", usd=Usd.GetVersion(), choices=2,
                          switches=6, source_files_unchanged=len(control))))


if __name__ == "__main__":
    with TemporaryDirectory(prefix="sakhir-road-") as tmp:
        test(Path(tmp))
