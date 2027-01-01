"""Build an independent, stronger dry sublayer over the incidents01 asset.

This script only needs NumPy, USD and the original incidents.usdc.  It
never loads the opacity mask. Use [SmokeLite.usdc, dry.usda] in that order.
SmokeOff.usda above both is an independent emergency stop.
"""
import argparse
import json
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt

BASE = "/World/Incidents"
OLD = BASE+"/Lockup31FL"
OLD_MAT = BASE+"/Looks/Smoke"
LITE = BASE+"/SmokeLite"
LIB = LITE+"/Library"
# Exact three optical-depth bands used to encode the incidents01 footprints.
LEVELS = np.array([.016,.060,.235])
AGES = np.array([0.,.5,1.5,3.,5.,8.,12.,17.,25.,36.,50.,66.,81.,94.])
GRAINS = 640
BANKS = 3
GAIN = .42
TRI = 3*np.sqrt(3.)/4


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def vecs(x):
    return Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(x,dtype=np.float32).reshape(-1,3))


def area_curve(age):
    # bh_smoke.cpp: area ~ .21+.79*exp(-age/.24), variance grows by
    # .75*age/(1+.9*age). Age is expressed in output time codes here.
    t = age/50.
    return .093*(.21+.79*np.exp(-t/.24))/(2*np.pi*(.022+.75*t/(1.+.9*t)))


def dilution(age):
    # Soften the last part of the residual haze. Never a sudden end on
    # camera or a scale-zero xform. This is extinction, not an alpha map.
    u = np.clip((age-36.)/(AGES[-1]-36.),0.,1.)
    return 1.-u*u*(3.-2.*u)


def field(source):
    require(source and source.GetTimeCodesPerSecond() == 50. and
            UsdGeom.GetStageUpAxis(source) == "Z" and UsdGeom.GetStageMetersPerUnit(source) == 1.,
            "Expected the Z-up 50 Hz incidents layer")
    prim = UsdGeom.Mesh.Get(source,OLD)
    require(prim and prim.GetPrim().IsActive(), "Expected original, unsuppressed incidents01")
    points = prim.GetPointsAttr()
    t = np.array(points.GetTimeSamples())
    require(575. < t[0] < 576. and t[-1] == 719.5 and np.all(np.diff(t)>0),
            "Unexpected incident timeline")
    # Four corners per lobe, three lobes per native puff, always in birth
    # order. Each preceding quad edge measured 6*sigma*sqrt(depth_share).
    # The sum recovers integrated cross section without texture sampling.
    xyz = np.stack([np.asarray(points.Get(float(k)),float) for k in t])
    xyz = xyz.reshape(len(t),130,3,4,3)
    center = xyz[:,:,0].mean(2)
    width2 = np.square(xyz[:,:,:,1]-xyz[:,:,:,0]).sum(-1)/36.
    integral = width2 @ LEVELS
    live = integral > 1.e-9
    require(np.isfinite(xyz).all() and not live[[0,-1]].any() and
            np.all(live.sum(0)>0) and np.all(np.diff(live[:-1].astype(int),axis=0)>=0),
            "Not the native 130-puff cache")
    return t,center,integral


def knots(t, xyz, scale):
    # Adaptive interpolation, sub-centimetre spatial error. Keep real birth
    # and wake timing rather than decimating a rapidly moving wheel uniformly.
    p = np.column_stack((xyz,scale))
    keep = {0,len(t)-1}
    pending = [(0,len(t)-1)]
    while pending:
        a,b = pending.pop()
        if b-a < 2:
            continue
        w = ((t[a+1:b]-t[a])/(t[b]-t[a]))[:,None]
        err = p[a+1:b]-(p[a]+w*(p[b]-p[a]))
        dist = np.maximum(np.linalg.norm(err[:,:3],axis=1)/.003, np.abs(err[:,3])/.002)
        if dist.max() > 1.:
            i = a+1+int(dist.argmax())
            keep.add(i)
            pending.extend([(a,i),(i,b)])
    return np.array(sorted(keep))


def bank(stage, number):
    """Persistent spatial samples of a Gaussian. No planar puff perimeter."""
    rng = np.random.default_rng(310418+number)
    offsets = rng.standard_normal((GRAINS,3))
    # Truncate the underlying distribution by resampling its tails, not
    # clamping to a hard box. Centre each batch to avoid any systematic drift.
    bad = np.linalg.norm(offsets,axis=1)>3.1
    while bad.any():
        offsets[bad] = rng.standard_normal((int(bad.sum()),3))
        bad = np.linalg.norm(offsets,axis=1)>3.1
    offsets -= offsets.mean(axis=0)
    theta = rng.uniform(-.48,.48,(GRAINS,1))
    tilt = rng.uniform(.54,1.08,(GRAINS,1))
    u = np.concatenate((-np.sin(theta),np.cos(theta),np.zeros_like(theta)),axis=1)
    v = np.concatenate((-np.cos(theta)*np.sin(tilt),-np.sin(theta)*np.sin(tilt),np.cos(tilt)),axis=1)
    a = rng.uniform(0,2*np.pi,(GRAINS,1)) + 2*np.pi*np.arange(3)/3
    face = np.cos(a)[...,None]*u[:,None,:] + np.sin(a)[...,None]*v[:,None,:]
    path = LIB+f"/Grains{number}"
    mesh = UsdGeom.Mesh.Define(stage,path)
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(GRAINS,3,np.int32)))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.arange(GRAINS*3,dtype=np.int32)))
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateDoubleSidedAttr(True)
    # A rarefying puff loses projected area instead of becoming refractive.
    # Every receiver triangle is opaque. Most rays miss geometry entirely.
    radius = np.sqrt(2*np.pi*area_curve(AGES)*GAIN/(TRI*GRAINS))*dilution(AGES)
    for dt,r in zip(AGES,radius):
        x = (offsets[:,None,:]+r*face).reshape(-1,3)
        mesh.GetPointsAttr().Set(vecs(x),float(dt))
        mesh.GetExtentAttr().Set(vecs([x.min(0),x.max(0)]),float(dt))
    return path


def write(source, path):
    t,center,integral = field(source)
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageUpAxis(stage,"Z")
    UsdGeom.SetStageMetersPerUnit(stage,1.)
    stage.SetTimeCodesPerSecond(50.)
    stage.SetFramesPerSecond(50.)
    stage.SetStartTimeCode(0.)
    stage.SetEndTimeCode(1093.)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage,"/World").GetPrim())
    root = UsdGeom.Xform.Define(stage,LITE)
    root.GetPrim().SetDocumentation("Dry #31 FL: sparse opaque aerosol coverage. #14 is wake only.")
    for old in (OLD,OLD_MAT):
        stage.OverridePrim(old).SetActive(False)
    mat = UsdShade.Material.Define(stage,LITE+"/Scattering")
    shader = UsdShade.Shader.Define(stage,LITE+"/Scattering/Surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor",Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(.59,.64,.71))
    shader.CreateInput("roughness",Sdf.ValueTypeNames.Float).Set(.97)
    shader.CreateInput("metallic",Sdf.ValueTypeNames.Float).Set(0.)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(),"surface")
    UsdShade.MaterialBindingAPI.Apply(root.GetPrim()).Bind(mat)
    # Child references receive the geometry, not the library's invisibility.
    UsdGeom.Xform.Define(stage,LIB).CreateVisibilityAttr("invisible")
    banks = [bank(stage,i) for i in range(BANKS)]
    rng = np.random.default_rng(2018040831)
    nt = 0
    worst = 0.
    maxedge = 0.
    for j in range(130):
        i = int(np.argmax(integral[:,j]>1.e-9))
        born = float(t[i])
        until = born+float(AGES[-1])
        select = slice(i-1, int(np.searchsorted(t,until))+1)
        time = t[select]
        pos = center[select,j]
        raw = integral[select,j]
        base = np.interp(time-born, AGES, np.sqrt(area_curve(AGES)))
        scale = np.maximum(.0001,np.sqrt(raw)/base)
        chosen = knots(time,pos,scale)
        nt += len(chosen)
        path_j = LITE+f"/Puff{j:03d}"
        puff = UsdGeom.Xform.Define(stage,path_j)
        vis = puff.CreateVisibilityAttr()
        vis.Set("invisible",0.)
        # Keep the preceding collapsed sample unambiguously hidden at an
        # exact shutter key. Then interpolate the birth from near-zero size.
        vis.Set("inherited",float(time[0])+.001)
        vis.Set("invisible",until)
        move = puff.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
        puff.AddRotateZOp().Set(float(rng.uniform(-30.,30.)))
        size = puff.AddScaleOp()
        for k in chosen:
            move.Set(Gf.Vec3d(*pos[k].tolist()),float(time[k]))
            size.Set(Gf.Vec3f(float(scale[k])),float(time[k]))
        child = UsdGeom.Mesh.Define(stage,path_j+"/Scatter")
        ok = child.GetPrim().GetReferences().AddInternalReference(
            Sdf.Path(banks[j%BANKS]),Sdf.LayerOffset(born,1.))
        require(ok, "Failed to instance aerosol samples")
        interp = np.column_stack([np.interp(time,time[chosen],col[chosen]) for col in pos.T])
        worst = max(worst,float(np.linalg.norm(interp-pos,axis=1).max()))
        diameter = 2.*np.sqrt(raw*2*np.pi*GAIN/(TRI*GRAINS))
        maxedge = max(maxedge,float(diameter.max()))
    require(worst < .00301 and maxedge < .020, "Unexpected centre drift or macroscopic grains")
    stage.GetRootLayer().Save()
    return dict(puffs=130,grains_per_puff=GRAINS,banks=BANKS,triangle_cap=130*GRAINS,
                scale_and_translate_keys=nt,max_center_error_m=worst,
                max_nominal_grain_diameter_m=maxedge)


def verify(source,path):
    """Reopen as a strongest sublayer, test real composed motion, then kill it."""
    dry = Usd.Stage.CreateInMemory()
    dry.GetRootLayer().subLayerPaths = [str(path),source.GetRootLayer().identifier]
    dry.SetTimeCodesPerSecond(50.)
    require(not dry.GetCompositionErrors(), "Unresolved smoke overlay")
    for old in (OLD,OLD_MAT):
        require(not dry.GetPrimAtPath(old).IsActive(),"Old cards still present")
    def ensure_sparks():
        for branch in ("Skids","Traffic"):
            prim = source.GetPrimAtPath(BASE+"/"+branch)
            if prim:
                composed = dry.GetPrimAtPath(prim.GetPath())
                require(composed and composed.IsActive() and
                        [q.GetPath() for q in Usd.PrimRange(prim)] ==
                        [q.GetPath() for q in Usd.PrimRange(composed)], "Lost spark branch "+branch)
    ensure_sparks()
    root = dry.GetPrimAtPath(LITE)
    require(root and root.IsActive(),"Replacement inactive")
    shaders = [UsdShade.Shader(p) for p in Usd.PrimRange(root) if p.IsA(UsdShade.Shader)]
    require(len(shaders)==1 and shaders[0].GetIdAttr().Get()=="UsdPreviewSurface" and
            {str(s.GetBaseName()) for s in shaders[0].GetInputs()} ==
            {"diffuseColor","roughness","metallic"}, "Unexpected opacity, texture or emission")
    counts = {}
    expected = {526:0,574:0,576:2,580:21,590:72,600:125,625:130,640:130,700:0,720:0}
    for frame in expected:
        count = 0
        for j in range(130):
            mesh = UsdGeom.Mesh.Get(dry,LITE+f"/Puff{j:03d}/Scatter")
            require(mesh and mesh.GetPointsAttr().GetNumTimeSamples()==len(AGES),
                    "Internal reference or time offset missing")
            if mesh.ComputeVisibility(frame) == "invisible":
                continue
            count += 1
            if j%20 == 0:
                xyz = np.asarray(mesh.GetPointsAttr().Get(frame))
                require(xyz.shape==(3*GRAINS,3) and np.isfinite(xyz).all() and
                        UsdShade.MaterialBindingAPI(mesh).ComputeBoundMaterial()[0].GetPath() ==
                        Sdf.Path(LITE+"/Scattering"), "Lost opaque scattering material")
        counts[str(frame)] = count
    require(counts == {str(k):v for k,v in expected.items()}, "Visibility or time drift")
    off = Path(__file__).resolve().with_name("SmokeOff.usda")
    dry.GetRootLayer().subLayerPaths.insert(0,str(off))
    require(not dry.GetCompositionErrors() and not dry.GetPrimAtPath(LITE).IsActive()
            and not dry.GetPrimAtPath(OLD).IsActive(), "Smoke-off safety failed")
    ensure_sparks()
    return counts


def build(source, out):
    """Generate the lightweight overlay only, never save the original layer."""
    out = Path(out).resolve()
    require(not out.exists() and out.suffix==".usdc", "Use a fresh SmokeLite.usdc")
    out.parent.mkdir(parents=True,exist_ok=True)
    if not isinstance(source,Usd.Stage):
        source = Usd.Stage.Open(str(Path(source).resolve()))
    result = write(source,out)
    result.update(active_puffs=verify(source,out),bytes=out.stat().st_size,
                  stage=out.name,verified=True)
    return result


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("source",type=Path,help="Original incidents.usdc")
    p.add_argument("--out",type=Path,required=True,help="New standalone overlay")
    args=p.parse_args()
    print(json.dumps(build(args.source,args.out),indent=2))
