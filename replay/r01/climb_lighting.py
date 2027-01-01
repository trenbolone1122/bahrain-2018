"""Optional world-space diffuse fill past the Turn 3 crest, in both weathers.

Call attach(stage, power=.22) once after finish_stage.fill(), before saving.
Zero omits it. Like the other /World/Bounce panels this approximates indirect
illumination, not another surveyed floodlight. No camera/time dependencies.

OVRTX common light controls and RTX per-source ghosting:
https://nvidia-omniverse.github.io/ovrtx/0.7.0/lights/common_attributes.html
https://docs.omniverse.nvidia.com/materials-and-rendering/latest/lighting.html
"""
from math import atan2, cos, hypot, isfinite, pi, radians, sin

from pxr import Gf, Sdf, UsdGeom, UsdLux

PATH = "/World/Bounce/Climb"
POWER = .22
# bh_track.h: the climb runs from (702.6,-210) to (655.0,-535),
# then continues through the S5 foreground at Y ~= -583. The light's
# long axis points along it, from near -208 to -639, with no hard stop
# inside the shot. Horizontal panel; emitting face is local -Z.
CENTRE = (671.85, -423.5, 62.)
WIDTH, LENGTH, YAW = 118., 436., -8.56
PROBES = ((685.9, -60., 1.72), (702.6, -210., 4.97),
          (689.65, -305., 8.03), (670., -436., 10.63),
          (655., -535., 12.54), (648., -583., 13.47))


def view_factor(point):
    """Projected solid angle / pi for an unobstructed horizontal receiver.

    Integrate h²/(x²+y²+h²)² across the rectangle via its four edges.
    This is a geometric estimate; it ignores blockers, grade normals,
    texture, indirect paths and the response of the renderer.
    """
    dx,dy,h = (a-b for a,b in zip(CENTRE,point))
    if h <= 0.:
        return 0.
    c,s = cos(radians(YAW)),sin(radians(YAW))
    x,y = dx*c+dy*s,dy*c-dx*s
    x0,x1 = x-WIDTH/2,x+WIDTH/2
    y0,y1 = y-LENGTH/2,y+LENGTH/2

    def edge(offset,lo,hi):
        d = hypot(h,offset)
        return offset/d*(atan2(hi,d)-atan2(lo,d))

    return (edge(x1,y0,y1)-edge(x0,y0,y1)
            + edge(y1,x0,x1)-edge(y0,x0,x1))/(2*pi)


def attach(stage, power=POWER):
    """Add the single world panel to this edit target; caller owns saving."""
    power = float(power)
    if not isfinite(power) or not 0. <= power <= 12.:
        raise ValueError("Use unnormalized climb fill intensity in [0, 12]")
    if power == 0.:
        return dict(enabled=False, intensity=power)
    if (UsdGeom.GetStageUpAxis(stage) != "Z" or
            UsdGeom.GetStageMetersPerUnit(stage) != 1.):
        raise ValueError("Climb lighting expects the Z-up metre shot stage")
    if stage.GetPrimAtPath(PATH):
        raise ValueError("Climb already present; never stack fills")
    light = UsdLux.RectLight.Define(stage,PATH)
    light.CreateWidthAttr(WIDTH)
    light.CreateHeightAttr(LENGTH)
    light.CreateColorAttr(Gf.Vec3f(1.))
    light.CreateIntensityAttr(power)
    light.CreateExposureAttr(0.)
    light.CreateNormalizeAttr(False)
    prim = light.GetPrim()
    api = UsdLux.LightAPI(prim)
    api.CreateDiffuseAttr(1.)
    api.CreateSpecularAttr(0.)
    # Primary invisibility alone is not a glossy-ray switch. Use standard
    # UsdLux specular=0, plus RTX's per-light ghost for transmission.
    prim.CreateAttribute("visibleInPrimaryRay",Sdf.ValueTypeNames.Bool,custom=True).Set(False)
    prim.CreateAttribute("ghostFactor",Sdf.ValueTypeNames.Float,custom=True).Set(1.)
    light.AddTranslateOp().Set(Gf.Vec3d(*CENTRE))
    light.AddRotateZOp().Set(YAW)
    return dict(enabled=True, path=PATH, intensity=power, specular=0.,
                centre_m=CENTRE, size_m=(WIDTH,LENGTH), yaw_deg=YAW,
                horizontal_unoccluded_E_over_pi_by_y={
                    str(int(p[1])):round(power*view_factor(p),6) for p in PROBES})
