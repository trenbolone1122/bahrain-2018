"""Small local test. Pass the Signage.bhs sample from board_probe.cpp.

No car assets, renderer or production files are needed. The two physical
drawings, housing triangles and 3,282 camera samples are from the real tools.
"""
import argparse
import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

from pxr import Usd, UsdGeom

import boards

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path[:0] = [str(HERE.parent), str(ROOT/"setup/targets")]
from display import author as ads
from bridge import import_scene
from candidates import candidate
import camera_layer


def fixture(root, sample):
    frozen = root/"Frozen.usdc"
    exe = ads.compile_source(root)
    ads.original_fixture(exe, frozen)
    stage = Usd.Stage.Open(str(frozen))
    import_scene(stage, boards.SIGNS, sample, root)
    stage.GetRootLayer().Save()
    del stage
    before = boards.build(frozen, root/"old")
    assert not before["art"]["animated"] and before["unchanged_signage_triangles"] == 4

    pilot, display = root/"parity", root/"animated"
    (pilot/"return").mkdir(parents=True)
    clock = pilot/"lenses.csv"
    clock.write_bytes(candidate.as_bytes(candidate.build(candidate.source(), "zoom")))
    rows = ads.read_clock(clock)
    ads.build(exe, frozen, display, rows)
    stage = ads.new_stage(pilot/"lenses.usdc")
    camera_layer.write(stage, clock)
    stage.GetRootLayer().Save()
    del stage
    probe = []
    for mode in ("dry", "wet"):
        name = "matched-"+mode+".usdc"
        stage = ads.new_stage(pilot/(mode+".usdc"))
        track = UsdGeom.Xform.Define(stage, boards.TRACK).GetPrim()
        track.GetReferences().AddReference("../Frozen.usdc", boards.TRACK)
        track.GetVariantSet("weather").SetVariantSelection(mode)
        UsdGeom.Xform.Define(stage, "/World/Cars/Test")
        if mode == "wet":
            UsdGeom.Xform.Define(stage, "/World/Spray")
        stage.GetRootLayer().Save()
        del stage, track
        stage = ads.new_stage(pilot/name)
        stage.GetRootLayer().subLayerPaths = ["./lenses.usdc", "./"+mode+".usdc"]
        stage.GetRootLayer().Save()
        del stage
        probe.append(dict(path=name, weather=mode, spray=mode=="wet", car_ids=["Test"]))
    (pilot/"return/probe.json").write_text(json.dumps(probe))
    out = root/"boards"
    opts = dict(track=display/ads.ENTRY, out=out, pilots=pilot, shot_dir=root/"shots")
    result = boards.build(**opts)
    assert result["art"]["animated"] and result["unchanged_signage_triangles"] == 4
    report = boards.reopen(**opts)
    sequence = ads.verify(display, rows, out/boards.ENTRY)
    assert sequence["ok"] and sequence["checks"] == 13128
    report["exposure_checks"] = sequence["checks"]
    report["fixture_bytes"] = sum(p.stat().st_size for p in root.rglob("*") if p.is_file())
    return report


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("sample", type=Path)
    arg = cli.parse_args()
    with TemporaryDirectory() as directory:
        print(json.dumps(fixture(Path(directory), arg.sample.absolute()), allow_nan=False))
