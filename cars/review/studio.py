"""Author portable OVRTX inspection layers. Called by cars/build.py; no renderer imports."""
from __future__ import annotations

import math
import os
from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdShade

if __package__ == "cars.review":
    from ..rig import CarRig, studio_drive
else:
    from rig import CarRig, studio_drive


CAR = "/Studio/Car"
CAM = "/Studio/Cameras/"
CENTER = (2.10345, 0., .563)
UP = (0., 0., 1.)
WIDTH_M = 6.4
FPS = 50
# Front-left and rear-right are deliberately opposing, not mirrored in post.
# Values are in metres except the perspective focal lengths (mm).
VIEWS = (
    ("Front", (9.27, 6.95, 1.73), (2.59, 0., .45), UP, 58.5),
    ("Rear", (-5.12, -6.88, 2.14), (1.64, 0., .48), UP, 58.5),
    ("Corner", (4.88, 1.48, 2.22), (3.67, .50, .29), UP, 30.5),
    ("Wheel", (4.85, 2.55, .86), (3.75, .826, .32), UP, 40.),
    ("DRS", (-2.35, -1.12, 1.38), (-.42, 0., .77), UP, 46.5),
    ("OrthoFront", (12.10345, 0., .563), CENTER, UP, None),
    ("OrthoRear", (-7.89655, 0., .563), CENTER, UP, None),
    ("OrthoLeft", (CENTER[0], 10., .563), CENTER, UP, None),
    ("OrthoRight", (CENTER[0], -10., .563), CENTER, UP, None),
    ("OrthoTop", (CENTER[0], 0., 10.563), CENTER, (0., 1., 0.), None),
    ("OrthoBottom", (CENTER[0], 0., -9.437), CENTER, (0., -1., 0.), None),
)


def _aim(eye, target, up=UP):
    return Gf.Matrix4d().SetLookAt(eye, target, up).GetInverse()


def _camera(stage, name):
    c = UsdGeom.Camera.Define(stage, CAM + name)
    c.CreateClippingRangeAttr(Gf.Vec2f(.02, 100.))
    c.CreateHorizontalApertureOffsetAttr(0.)
    c.CreateVerticalApertureOffsetAttr(0.)
    c.CreateFStopAttr(0.)
    c.CreateShutterOpenAttr(0.)
    c.CreateShutterCloseAttr(0.)
    p = c.GetPrim()
    p.CreateAttribute("omni:sensor:frameRate", Sdf.ValueTypeNames.Double2,
                      custom=False).Set(Gf.Vec2d(0., 1.))
    for key, value in (("exposure", 0.), ("exposure:fStop", 1.), ("exposure:time", 1.),
                       ("exposure:iso", 100.), ("exposure:responsivity", 1.)):
        p.CreateAttribute(key, Sdf.ValueTypeNames.Float, custom=False).Set(value)
    pose = c.MakeMatrixXform()

    def set_view(view, time=Usd.TimeCode.Default()):
        _, eye, target, up, lens = view
        # On a metre stage an aperture of 0.36 represents a 36 mm filmback.
        width = .36 if lens else WIDTH_M * 10.
        c.GetProjectionAttr().Set("perspective" if lens else "orthographic", time)
        c.GetHorizontalApertureAttr().Set(width, time)
        c.GetVerticalApertureAttr().Set(width * 9/16, time)
        c.GetFocalLengthAttr().Set((lens or 50.) / 100., time)
        c.GetFocusDistanceAttr().Set(math.dist(eye, target), time)
        pose.Set(_aim(eye, target, up), time)

    return set_view


def _cameras(stage):
    UsdGeom.Scope.Define(stage, "/Studio/Cameras")
    cut = _camera(stage, "Review")
    cut(VIEWS[0])
    for frame, view in enumerate(VIEWS, 50):
        _camera(stage, view[0])(view)
        # Hold across the intended sample, including float-rounding at a
        # perspective/orthographic switch. Only render integer review frames.
        for t in (frame - .25, frame, frame + .25):
            cut(view, t)


def _surface(stage, name, value, roughness):
    path = "/Studio/Looks/" + name
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path + "/Surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(value))
    shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.)
    shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(roughness)
    out = shader.CreateOutput("surface", Sdf.ValueTypeNames.Token)
    mat.CreateSurfaceOutput().ConnectToSource(out)
    return mat


def _sweep(stage):
    """Continuous round cyclorama for both three-quarters, 1 mm below contact."""
    mesh = UsdGeom.Mesh.Define(stage, "/Studio/Sweep")
    n = 40
    points, normals, indices = [], [], []
    for row in range(8):
        phi = math.pi/2 * min(row, 6) / 6
        radius = 9. + 2.6*math.sin(phi)
        z = -.001 + 2.6*(1-math.cos(phi)) if row < 7 else 7.
        for j in range(n):
            x, y = math.cos(math.tau*j/n), math.sin(math.tau*j/n)
            points.append((CENTER[0]+radius*x, radius*y, z))
            normals.append((-math.sin(phi)*x, -math.sin(phi)*y, math.cos(phi)))
            a, b = row*n+j, row*n+(j+1)%n
            if row:
                indices.extend((a-n, a, b, b-n))
    mesh.CreatePointsAttr(points)
    mesh.CreateNormalsAttr(normals)
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    mesh.CreateFaceVertexCountsAttr([n] + [4] * (len(indices)//4))
    mesh.CreateFaceVertexIndicesAttr(list(range(n)) + indices)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.CreateExtentAttr(UsdGeom.PointBased.ComputeExtent(points))
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(_surface(stage, "Sweep", .145, .48))
    # No floor blocking an underside inspection. Gray deactivates it entirely.
    mesh.CreateVisibilityAttr().Set(UsdGeom.Tokens.inherited, 54.)
    mesh.GetVisibilityAttr().Set(UsdGeom.Tokens.invisible, 54.75)


def _bank(stage, name, width, height, value, eye=None):
    light = UsdLux.RectLight.Define(stage, "/Studio/Light/" + name)
    light.CreateWidthAttr(width)
    light.CreateHeightAttr(height)
    light.CreateIntensityAttr(value)
    light.CreateNormalizeAttr(False)
    light.CreateColorAttr(Gf.Vec3f(1.))
    light.GetPrim().CreateAttribute("visibleInPrimaryRay", Sdf.ValueTypeNames.Bool,
                                    custom=False).Set(False)
    op = light.MakeMatrixXform()
    if eye is not None:
        op.Set(_aim(eye, CENTER))
    return op


def _lighting(stage):
    # Exposure-normalized banks: preserve specular reflections, no RGB tint.
    UsdGeom.Scope.Define(stage, "/Studio/Light")
    dome = UsdLux.DomeLight.Define(stage, "/Studio/Light/Ambient")
    dome.CreateIntensityAttr(.18)
    dome.CreateColorAttr(Gf.Vec3f(1.))
    _bank(stage, "Key", 6.8, 2.35, 4.2, (CENTER[0], -2.65, 4.8))
    _bank(stage, "Side", 6.6, 1.35, 2.45, (CENTER[0], 3.85, 1.80))
    _bank(stage, "Nose", 3.3, 1.45, 2.85, (7.10, -.48, 1.8))
    _bank(stage, "Tail", 3.3, 1.45, 2.85, (-2.90, .48, 1.8))
    op = _bank(stage, "Strip", 6.5, .18, 5.6)
    for f in range(FPS+1):
        eye = (CENTER[0], 2.36*math.cos(math.tau*f/FPS), 3.25)
        matrix = _aim(eye, CENTER, (0., 1., 0.))
        if not f:
            op.Set(matrix)
        op.Set(matrix, f)


def _layer(directory, asset_id, name):
    scratch = directory / f".{name}.{os.getpid()}.usda"
    try:
        stage = Usd.Stage.CreateNew(str(scratch))
        if name != "studio":
            stage.GetRootLayer().subLayerPaths.append("./studio.usda")
        stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/Studio").GetPrim())
        UsdGeom.SetStageMetersPerUnit(stage, 1.)
        UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
        stage.SetFramesPerSecond(FPS)
        stage.SetTimeCodesPerSecond(FPS)
        stage.SetStartTimeCode(0)
        stage.SetEndTimeCode(60)
        if name == "studio":
            car = UsdGeom.Xform.Define(stage, CAR).GetPrim()
            car.GetReferences().AddReference("./car.usd", "/Car")
            rig = CarRig(stage, CAR, asset_id)
            rig.tires("dry")
            studio_drive(rig)
            UsdGeom.Scope.Define(stage, "/Studio/Looks")
            _lighting(stage)
            _sweep(stage)
            _cameras(stage)
        elif name == "studio_wet":
            # Preserve this identical motion cache; only exchange the tires.
            CarRig(stage, CAR, asset_id).tires("wet")
        else:
            stage.GetPrimAtPath("/Studio/Sweep").SetActive(False)
            op = _bank(stage, "Underfloor", 6.2, 1.6, 2.9)
            op.Set(_aim((CENTER[0], .95, -2.45), CENTER, (0., 1., 0.)))
            gray = _surface(stage, "Clay", .38, .49)
            UsdShade.MaterialBindingAPI.Apply(stage.GetPrimAtPath(CAR)).Bind(
                gray, bindingStrength=UsdShade.Tokens.strongerThanDescendants)
        errors = stage.GetCompositionErrors()
        if errors:
            raise RuntimeError("; ".join(map(str, errors)))
        stage.GetRootLayer().Save()
        os.replace(scratch, directory / (name+".usda"))
    finally:
        scratch.unlink(missing_ok=True)


def studio(directory: Path, asset_id: str):
    directory = Path(directory).resolve()
    if not (directory / "car.usd").is_file():
        raise FileNotFoundError(directory / "car.usd")
    for name in ("studio", "studio_wet", "studio_gray"):
        _layer(directory, asset_id, name)
