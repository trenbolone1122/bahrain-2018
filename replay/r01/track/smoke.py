"""Tiny synthetic CPU test; never use the synthetic scene as a render asset."""
import csv
import json
import os
from pathlib import Path
import struct
from tempfile import TemporaryDirectory

import numpy as np
from pxr import Usd, UsdGeom

import author
import placements
from bridge import FINISHES


def example_file(file, section):
    # The same on-disk structures as setup/bridge/bridge.h.
    lamp = int(section == "Floodlights")
    kind = {"Circuit": "ASPHALT", "Pavement": "ROADPAINT",
            "Pits": "RUNOFF"}.get(section, "PLAIN")
    texture = {"ASPHALT": b"assets/road.ppm", "RUNOFF": b"assets/verge_grass.ppm"}.get(kind)
    points = np.array([[100, 0, 0], [104, 0, 0], [104, 4, 0], [100, 4, 0]], "<f4")
    with file.open("wb") as f:
        f.write(struct.pack("<8s5IQ", b"BHSCN17!", 1, int(bool(texture)), 1, lamp, 1, 2))
        if texture:
            f.write(struct.pack("<I", len(texture))+texture)
        emission = [4., 5., 6.] if lamp else [0., 0., 0.]
        f.write(struct.pack("<9fiiI", .72, .75, .68, .85, 0., *emission, 0.,
                            FINISHES.index(kind), 0 if texture else -1, lamp))
        if lamp:
            f.write(struct.pack("<12f", 102, 2, 16, .25, 0, 0, 0, -.25, 0, *emission))
        f.write(struct.pack("<3I", 0, 4, 2))
        f.write(points.tobytes())
        f.write(np.tile(np.array((0, 0, 1), "<f4"), (4, 1)).tobytes())
        f.write((points[:, :2]/8).astype("<f4").tobytes())
        f.write(struct.pack("<6i", 0, 1, 2, 0, 2, 3))


def fixture(root):
    yy, xx = np.indices((32, 32))
    for name in ("road", "verge_grass"):
        pixels = np.stack((xx*7, yy*8, (xx+yy)*4), axis=2).astype(np.uint8)
        (root/(name+".ppm")).write_bytes(b"P6\n32 32\n255\n"+pixels.tobytes())
    with (root/"index.tsv").open("w") as f:
        output = csv.writer(f, delimiter="\t")
        output.writerow(["section", "model", "file", "triangles", "materials", "lights"])
        for key in author.SECTIONS:
            n = 1
            if key in placements.GROUPS:
                n = 2
                x = np.zeros(6, placements.DTYPE)
                x["model"] = [0, 1, 1, 1, 0, 1]
                for i, angle in enumerate([0, .91, np.pi, -np.pi/2, .19, 2.61]):
                    c, s = np.cos(angle), np.sin(angle)
                    x["m"][i, :, :] = [[c, -s, 0, 30*i], [s, c, 0, 0], [0, 0, 1, 1+i]]
                if key != "Spectators":
                    x["m"][0, 2, 0] = .12
                x.tofile(root/(key+".xforms"))
            for model in range(n):
                file = root/f"{key}_{model}.bhs"
                example_file(file, key)
                output.writerow([key, model, file.name, 2, 1, int(key == "Floodlights")])
    (root/"headings.tsv").write_text(
        "index\tmast\tx\ty\tz\tdx\tdy\tdz\tyaw_deg\tdown_deg\tground_x\tground_y\tground_z"
        "\twidth\theight\tr\tg\tb\n"
        "0\tTestMast\t102\t2\t16\t0\t0\t-1\t0\t90\t102\t2\t0\t.5\t.5\t4\t5\t6\n")
    (root/"photometry.tsv").write_text(
        "station_m\tx\ty\tz\trelative_irradiance\n102\t102\t2\t0\t.005\n")


def test(root):
    fixture(root)
    os.environ["BRIDGE_TEXTURE_ROOT"] = str(root)
    out = root/"track"
    info = author.build(root, out, resolution=(128, 40))
    assert info["totals"]["triangles"] == 30
    assert info["totals"]["native_instances"] == 4
    assert info["totals"]["point_instances"] == 14
    assert info["totals"]["lights"] == 1
    report = author.verify(out)
    assert report["switched_dry_wet_dry"] == 3
    assert report["geometry"]["emitter_proxy_triangles"] == 2
    # Compose by a relative reference as an editor would, switch on the
    # containing stage and verify the original layer still opens dry.
    parent = author.new_stage(root/"edit.usda", "/World")
    track = UsdGeom.Xform.Define(parent, author.TRACK).GetPrim()
    track.GetReferences().AddReference("./track/Sakhir.usda", author.TRACK)
    track.GetVariantSet("weather").SetVariantSelection("wet")
    parent.GetRootLayer().Save()
    del parent, track
    reopened = Usd.Stage.Open(str(root/"edit.usda"))
    wet = reopened.GetPrimAtPath(author.TRACK)
    assert wet.GetVariantSet("weather").GetVariantSelection() == "wet"
    assert author.asset_path(wet.GetAttribute("sakhir:waterDepthUm").Get())
    native = reopened.GetPrimAtPath(author.TRACK+"/Foliage/Affine/G0000/I0000000")
    assert native.IsInstance() and UsdGeom.Xform(native).GetLocalTransformation()[0][2] == .12
    assert not reopened.GetCompositionErrors()
    del reopened, wet, native
    source = Usd.Stage.Open(str(out/author.ENTRY))
    assert source.GetPrimAtPath(author.TRACK).GetVariantSet("weather").GetVariantSelection() == "dry"
    print(json.dumps({"smoke": "PASS", "usd": Usd.GetVersion(), "numpy": np.__version__,
                      "external_wet_reference": True, "dry_source_unchanged": True}))


if __name__ == "__main__":
    with TemporaryDirectory(prefix="sakhir-smoke-") as work:
        test(Path(work))
