"""Author the shared broadcast camera. No frame is sampled across a cut."""
import argparse
import csv
from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom

DEFAULT = Path(__file__).resolve().with_name("cameras.csv")
PATH = "/World/ShotCam"
APERTURE = .096  # 9.6 mm sensor in tenths of a metre
FPS = 50


def _read(path):
    with Path(path).open(newline="") as f:
        rows = list(csv.DictReader(f))
    if len(rows) != 1094 or any(int(r["frame"]) != n for n, r in enumerate(rows)):
        raise ValueError("expected continuous frame IDs 0..1093")
    return rows


def _vec(row, prefix):
    return Gf.Vec3d(*(float(row[prefix + "_" + x]) for x in "xyz"))


def _samples(row):
    n = int(row["frame"])
    half = float(row["shutter"])*FPS/2
    for prefix, offset in (("open_", -half), ("", 0.), ("close_", half)):
        yield n + offset, _vec(row, prefix+"eye"), _vec(row, prefix+"target"), _vec(row, "up")


def _matrix(eye, target, up):
    # USD uses row vectors, +X to the right and -Z along the optical axis.
    return Gf.Matrix4d().SetLookAt(eye, target, up).GetInverse()


def write(stage, csv_path=DEFAULT):
    """Create/replace camera animation in the current edit target. Return the camera."""
    rows = _read(csv_path)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetFramesPerSecond(FPS)
    stage.SetTimeCodesPerSecond(FPS)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(len(rows)-1)
    cam = UsdGeom.Camera.Define(stage, PATH)
    prim = cam.GetPrim()
    prim.AddAppliedSchema("OmniSensorGenericCameraCoreAPI")
    prim.CreateAttribute("omni:sensor:frameRate", Sdf.ValueTypeNames.Double2, custom=False).Set(Gf.Vec2d(0, 1))
    cam.CreateProjectionAttr().Set(UsdGeom.Tokens.perspective)
    cam.CreateHorizontalApertureAttr().Set(APERTURE)
    cam.CreateVerticalApertureAttr().Set(APERTURE*9/16)
    cam.CreateHorizontalApertureOffsetAttr().Set(0.)
    cam.CreateVerticalApertureOffsetAttr().Set(0.)
    cam.CreateClippingRangeAttr().Set(Gf.Vec2f(.05, 3000.))
    # External linear-light subframes handle exposure duration. Do not apply
    # native blur a second time, couple ISO to shutter or add stochastic DOF.
    cam.CreateFStopAttr().Set(0.)
    cam.CreateShutterOpenAttr().Set(0.)
    cam.CreateShutterCloseAttr().Set(0.)
    for name, value in (("exposure", 0.), ("exposure:fStop", 1.), ("exposure:iso", 100.),
                        ("exposure:responsivity", 1.), ("exposure:time", 1.)):
        prim.CreateAttribute(name, Sdf.ValueTypeNames.Float, custom=False).Set(value)
    xf = cam.MakeMatrixXform()
    focal, focus = cam.CreateFocalLengthAttr(), cam.CreateFocusDistanceAttr()
    duration = prim.CreateAttribute("bh:shutterSeconds", Sdf.ValueTypeNames.Double)
    event = prim.CreateAttribute("bh:raceSeconds", Sdf.ValueTypeNames.Double)
    shot = prim.CreateAttribute("bh:shot", Sdf.ValueTypeNames.Token)
    for a in (xf.GetAttr(), focal, focus, duration, event, shot):
        a.Clear()

    def key(tc, m, row, when):
        xf.Set(m, tc)
        focal.Set(APERTURE*float(row["focal_px"])/1920, tc)
        focus.Set(float(row["focus"]), tc)
        duration.Set(float(row["shutter"]), tc)
        event.Set(when, tc)
        shot.Set(row["shot"], tc)

    previous = None
    for n, row in enumerate(rows):
        t = float(row["time"])
        for tc, eye, target, up in _samples(row):
            m = _matrix(eye, target, up)
            when = t + (tc-n)/FPS
            if n == 0 and tc == 0:
                key(Usd.TimeCode.Default(), m, row, when)
            if tc < n and previous and previous[1]["shot"] != row["shot"]:
                # Hold both sides up to the cut. Further guard against a
                # viewer accidentally blending between two different towers.
                key(n-.500001, *previous)
                key(n-.5, m, row, when)
            key(tc, m, row, when)
            previous = (m, row, when)
    return cam


def verify(stage, csv_path=DEFAULT):
    """Numerically test all 3,282 shutter poses and lens units after composition."""
    c = UsdGeom.Camera.Get(stage, PATH)
    assert c and stage.GetTimeCodesPerSecond() == 50 and stage.GetFramesPerSecond() == 50
    assert stage.GetStartTimeCode() == 0 and stage.GetEndTimeCode() == 1093
    assert UsdGeom.GetStageUpAxis(stage) == UsdGeom.Tokens.z and UsdGeom.GetStageMetersPerUnit(stage) == 1
    assert abs(c.GetHorizontalApertureAttr().Get()/c.GetVerticalApertureAttr().Get() - 16/9) < 1e-6
    assert c.GetShutterOpenAttr().Get() == c.GetShutterCloseAttr().Get() == 0
    assert c.GetPrim().GetAttribute("omni:sensor:frameRate").Get() == Gf.Vec2d(0, 1)
    if hasattr(c, "ComputeLinearExposureScale"):
        assert abs(c.ComputeLinearExposureScale(0)-1) < 1e-6
    max_pos = max_axis = max_fx = 0.
    for row in _read(csv_path):
        for tc, eye, target, up in _samples(row):
            m = c.GetLocalTransformation(Usd.TimeCode(tc))
            forward = (target-eye).GetNormalized()
            right = Gf.Cross(forward, up).GetNormalized()
            max_pos = max(max_pos, (m.ExtractTranslation()-eye).GetLength())
            max_axis = max(max_axis, (m.TransformDir(Gf.Vec3d(0,0,-1))-forward).GetLength(),
                           (m.TransformDir(Gf.Vec3d(1,0,0))-right).GetLength())
            fx = c.GetFocalLengthAttr().Get(tc)*1920/c.GetHorizontalApertureAttr().Get()
            max_fx = max(max_fx, abs(fx-float(row["focal_px"])))
    assert max_pos < 1e-7 and max_axis < 1e-8 and max_fx < .02, (max_pos,max_axis,max_fx)
    print(f"ShotCam: 1094 x 3 samples, max origin error {max_pos:.3g} m; axis {max_axis:.3g}; "
          f"max lens error {max_fx:.6f} px (1080p).")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path, default=DEFAULT)
    parser.add_argument("--output", type=Path, help="Optional .usdc layer. Default: test in memory.")
    args = parser.parse_args()
    result = Usd.Stage.CreateInMemory()
    UsdGeom.Xform.Define(result, "/World")
    result.SetDefaultPrim(result.GetPrimAtPath("/World"))
    write(result, args.csv)
    if args.output:
        if not result.GetRootLayer().Export(str(args.output)):
            raise RuntimeError("USD layer export failed")
        result = Usd.Stage.Open(str(args.output))
    verify(result, args.csv)
