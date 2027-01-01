"""Check a composed archive read-only, or smoke-test the real rig on tiny stand-in geometry."""
from __future__ import annotations

import argparse
from itertools import product
import json
from pathlib import Path
import sys
import tempfile

from pxr import Gf, Usd, UsdGeom, UsdShade

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from review.studio import CAM, CAR, FPS, VIEWS, WIDTH_M, studio
from rig import prepare
from spec import IDS, read_manifest


def fixture(folder, asset):
    info = read_manifest()[asset]
    stage = Usd.Stage.CreateNew(str(folder / "car.usd"))
    stage.SetFramesPerSecond(FPS)
    stage.SetTimeCodesPerSecond(FPS)
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    root = UsdGeom.Xform.Define(stage, "/Car").GetPrim()
    stage.SetDefaultPrim(root)
    variants = root.GetVariantSets().AddVariantSet("tires")
    for tire in ("wet", "dry"):
        variants.AddVariant(tire)
        variants.SetVariantSelection(tire)
        with variants.GetVariantEditContext():
            UsdGeom.Scope.Define(stage, "/Car/" + tire)
    for wheel in info["wheels"].values():
        UsdGeom.Xform.Define(stage, "/Car/" + wheel["tire"])
        for item in wheel["links"] + wheel["services"]:
            UsdGeom.Xform.Define(stage, "/Car/" + item["path"])
    sleeves = {"Sleeve" + side: [(2.1, .15*k, .76), (2.67, .12*k, .7)]
               for side, k in (("L", 1.), ("R", -1.))}
    for path in [info["drs"]["path"], info["drs"]["actuator"], info["cockpit"]["path"],
                 *("Cockpit/"+s for s in sleeves)]:
        UsdGeom.Xform.Define(stage, "/Car/" + path)
    part = UsdGeom.Cube.Define(stage, "/Car/Body")
    original = UsdShade.Material.Define(stage, "/Car/Paint")
    UsdShade.MaterialBindingAPI.Apply(part.GetPrim()).Bind(original)
    prepare(stage, "/Car", asset, info, sleeves)
    stage.GetRootLayer().Save()


def check(folder, asset):
    # Conservative boxes around the subject of each full-frame or detail camera.
    entire = ((-.705, 4.9114), (-1.01, 1.01), (0., 1.126))
    measurements = folder.parent / "verification.json"
    if measurements.is_file():
        bounds = json.loads(measurements.read_text())["checks"][asset]["bounds_m"]
        entire = tuple(zip(*bounds, strict=True))
        assert len(entire) == 3 and all(len(axis) == 2 and axis[0] < axis[1] for axis in entire)
    details = {"Corner": ((3.375, 4.075), (.06, 1.01), (0., .67)),
               "Wheel": ((3.39, 4.06), (.625, 1.013), (0., .67)),
               "DRS": ((-.705, -.24), (-.55, .55), (.60, 1.01))}
    worst = 0.
    for layer in ("studio", "studio_wet", "studio_gray"):
        stage = Usd.Stage.Open(str(folder / (layer+".usda")))
        assert stage and not stage.GetCompositionErrors(), layer
        assert stage.GetDefaultPrim().GetPath() == "/Studio"
        assert UsdGeom.GetStageUpAxis(stage) == "Z" and UsdGeom.GetStageMetersPerUnit(stage) == 1.
        assert stage.GetTimeCodesPerSecond() == stage.GetFramesPerSecond() == FPS
        assert (stage.GetStartTimeCode(), stage.GetEndTimeCode()) == (0., 60.)
        assert all(not Path(p).is_absolute() for loaded in stage.GetUsedLayers()
                   for p in loaded.GetExternalReferences())
        root = stage.GetPrimAtPath(CAR)
        assert root.GetAttribute("rig:assetId").Get() == asset
        variant = "wet" if layer == "studio_wet" else "dry"
        assert root.GetVariantSet("tires").GetVariantSelection() == variant
        if stage.GetPrimAtPath(CAR + "/Paint"):
            assert stage.GetPrimAtPath(CAR + "/" + variant)
        strip = stage.GetPrimAtPath("/Studio/Light/Strip").GetAttribute("xformOp:transform")
        assert strip.Get(0) != strip.Get(25) and strip.Get(0) == strip.Get(60)
        flap = stage.GetPrimAtPath(CAR + "/Aero/Rear/Flap").GetAttribute("xformOp:rotateY")
        assert abs(flap.Get(25)) > 20 and abs(flap.Get(50)) < .0001
        review = UsdGeom.Camera.Get(stage, CAM+"Review")
        for t, (name, *_) in enumerate(VIEWS, 50):
            fixed = UsdGeom.Camera.Get(stage, CAM+name)
            g = review.GetCamera(t)
            assert fixed.GetCamera(t) == g, (layer, t, name)
            assert abs(g.horizontalAperture / g.verticalAperture - 16/9) < 1e-6
            assert review.GetShutterOpenAttr().Get() == review.GetShutterCloseAttr().Get() == 0.
            if t >= 55:
                assert g.projection == Gf.Camera.Orthographic and g.horizontalAperture == 10*WIDTH_M
            else:
                assert g.projection == Gf.Camera.Perspective
            m = g.frustum.ComputeViewMatrix() * g.frustum.ComputeProjectionMatrix()
            for corner in product(*details.get(name, entire)):
                x, y, z = m.Transform(Gf.Vec3d(*corner))
                assert max(abs(x), abs(y)) < .95 and -1. < z < 1., (name, x, y, z)
                worst = max(worst, abs(x), abs(y))
        if layer == "studio_gray":
            assert not stage.GetPrimAtPath("/Studio/Sweep").IsActive()
            checked = 0
            for prim in Usd.PrimRange(root):
                if not (prim.IsA(UsdGeom.Mesh) or prim.IsA(UsdGeom.Cube)):
                    continue
                mat, rel = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
                assert mat.GetPath() == "/Studio/Looks/Clay", (prim.GetPath(), rel)
                checked += 1
            assert checked
    print(f"{asset}: 3 layers, 11 views each, dry/wet control, DRS and strip, "
          f"{checked} neutral bindings. Minimum projected box margin: {(1-worst)*50:.2f}%.")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--directory", type=Path, help="Check already composed assets, not the test fixture")
    p.add_argument("ids", nargs="*", metavar="ASSET_ID")
    args = p.parse_args()
    if set(args.ids).difference(IDS):
        p.error(f"Expected asset IDs from {IDS}")
    if args.directory:
        for item in args.ids or IDS:
            check(args.directory / item, item)
    else:
        for item in args.ids or IDS[:1]:
            with tempfile.TemporaryDirectory(dir=Path(__file__).parent) as scratch:
                path = Path(scratch)
                fixture(path, item)
                studio(path, item)
                check(path, item)
                print("Control fixture only; temporary bytes:", sum(p.stat().st_size for p in path.iterdir()))
