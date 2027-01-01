"""Opt-in, world-space dry-shot incidents. Use standalone USD and g++17.

    python -B replay/r01/incidents/author.py --physics race.npz \
        --with-traffic --out fresh/incidents.usdc

Only request --with-traffic when also composing the original traffic paths.
--probe generates a separate three-exposure check, never a delivery layer.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np
from PIL import Image
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "setup/warpfx"))
# Reuse the audited interval-colouring and collapsed-slot convention only.
# This script does not read the wet cache, emit water or call Warp.
from mesh import FACES, Topology, as_vecs

BASE = "/World/Incidents"
LOCK = BASE + "/Lockup31FL"
FPS = 50.
PROBES = (410, 498, 590)
LEVELS = np.array([.016, .060, .235], np.float32)
T = Sdf.ValueTypeNames
NATIVE = np.dtype([("key","<i4"), ("id","<i4"), ("car","<i4"), ("kind","<i4"),
                   ("point","<f4",3), ("width","<f4"), ("tau","<f4")])


def check(ok, message):
    if not ok:
        raise ValueError(message)


def sha(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def clock(path):
    with path.open(newline="") as file:
        rows = list(csv.DictReader(file))
    check(len(rows) == 1094 and all(int(r["frame"]) == i for i,r in enumerate(rows)),
          "Expected all 1,094 live camera frames")
    frame = np.arange(len(rows))
    t = np.array([float(r["time"]) for r in rows])
    check(np.allclose(t, (frame-np.where(frame < 306, 167.5, 162.))/FPS,
                      rtol=0, atol=1.e-8), "Not the original live race clock")
    half = .5*np.array([float(r["shutter"]) for r in rows])
    check(((half > 0) & (half < .5/FPS)).all(), "Invalid shutter")
    keys = []
    for i in range(225, 722):
        for d in (-half[i], 0., half[i]):
            keys.append((i+FPS*d, t[i]+d))
        if rows[i+1]["shot"] != rows[i]["shot"]:
            # Hold the true exposure edges up to each side of the cut.
            # In particular do not simulate the missing 110 ms at 305/306.
            keys.extend([(i+.499999, t[i]+half[i]), (i+.5, t[i+1]-half[i+1])])
    return np.array(keys, dtype="<f8")


def rails(source):
    with np.load(source, allow_pickle=False) as d:
        check(d["car"].tolist() == [44,14,31,27] and
              d["wheel"].tolist() == ["FL","FR","RL","RR"], "Unexpected PhysX schema")
        t, front = d["time"], d["front_pos"]
        axis = front-d["asset_pos"]
        yaw = np.unwrap(np.arctan2(axis[...,1], axis[...,0]), axis=0)
        speed = np.linalg.norm(d["vel"][...,:2], axis=-1)
        hub = d["wheel_pos"][:,:,0,:2]
        lock = (8.22 <= t) & (t <= 8.82)
        check(np.all(d["contact"][lock,2,0]), "FL contact lost during #31 lock interval")
        check(t[0] < 1. and t[-1] > 11.16 and np.allclose(np.diff(t),1./120.,
              rtol=0,atol=1.e-7), "Expected 120 Hz race fit in continuous seconds")
        left = np.stack((-np.sin(yaw), np.cos(yaw)), axis=-1)
        residual = np.linalg.norm((hub-front[...,:2]-.814*left)[lock,2],axis=-1)
        check(residual.max() < .075, "FL hub is not at the expected left front corner")
    states = np.concatenate([front, yaw[...,None], speed[...,None], hub], axis=2)
    data = np.column_stack((t, states.reshape(len(t),-1))).astype("<f8")
    check(data.shape == (len(t),29) and np.isfinite(data).all(), "Invalid PhysX rail")
    return data, float(residual.max())


def capture(ticks, keys, traffic, probe):
    chosen = np.arange(len(keys))
    if probe:
        chosen = chosen[np.isin(np.rint(keys[:,0]), PROBES)]
    with tempfile.TemporaryDirectory(prefix="bh-incident-") as tmp:
        binary = Path(tmp)/"capture"
        subprocess.run(["g++", "-pipe", "-std=c++17", "-O2", "-pthread", "-ffp-contract=off",
                        "-ffunction-sections", "-fdata-sections", "-Wl,--gc-sections",
                        "-I"+str(ROOT/"apex"), HERE/"capture.cpp", HERE/"cloud.cpp",
                        ROOT/"apex/bh_motion.cpp", "-o", binary], check=True)
        spec = np.array([len(ticks), len(chosen), int(traffic)], dtype="<i8")
        raw = subprocess.check_output([binary], input=spec.tobytes()+ticks.tobytes()+
                                      keys[chosen].tobytes())
    rows = np.frombuffer(raw, NATIVE)
    rows = rows[np.argsort(rows["key"], kind="stable")]
    check(len(rows) and 0 <= rows["key"].min() <= rows["key"].max() < len(chosen),
          "Invalid native sample keys")
    rows["key"] = chosen[rows["key"]]
    check(np.isfinite(rows["point"]).all() and (rows["width"] > 0).all() and
          np.isfinite(rows["tau"]).all(), "Invalid native particle coordinates")
    return rows


def mask():
    # One fixed UV atlas. Scale smooth concentric coverage lobes, never
    # interpolate different textures or animate a shared material per puff.
    q = (np.arange(128)+.5)/64. - 1.
    x,y = np.meshgrid(q,q)
    r = np.hypot(x,y)
    field = np.exp(-.5*(3*r)**2)*np.clip((1-r)*9.,0.,1.)
    field *= 1. + .07*np.sin(24*y+1.1*np.sin(17*x)) + .055*np.sin(18*x+13*y)
    coverage = np.hstack([-np.expm1(-d*field) for d in LEVELS])
    return np.repeat(np.rint(255*coverage).astype(np.uint8)[...,None],3,axis=2)


def material(stage, name, color=None, texture=None):
    mat = UsdShade.Material.Define(stage, BASE+"/Looks/"+name)
    surface = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild("Surface"))
    surface.CreateIdAttr("UsdPreviewSurface")
    surface.CreateInput("metallic", T.Float).Set(0.)
    surface.CreateInput("roughness", T.Float).Set(.88)
    if color:
        surface.CreateInput("diffuseColor", T.Color3f).Set(Gf.Vec3f(.018))
        surface.CreateInput("emissiveColor", T.Color3f).Set(Gf.Vec3f(*color))
    else:
        surface.CreateInput("diffuseColor", T.Color3f).Set(Gf.Vec3f(.61,.66,.73))
        surface.CreateInput("ior", T.Float).Set(1.)
        surface.CreateInput("opacityThreshold", T.Float).Set(0.)
        reader = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild("UV"))
        reader.CreateIdAttr("UsdPrimvarReader_float2")
        reader.CreateInput("varname", T.String).Set("st")
        tex = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild("Coverage"))
        tex.CreateIdAttr("UsdUVTexture")
        tex.CreateInput("file", T.Asset).Set(Sdf.AssetPath("./"+texture.name))
        tex.CreateInput("sourceColorSpace", T.Token).Set("raw")
        tex.CreateInput("wrapS", T.Token).Set("clamp")
        tex.CreateInput("wrapT", T.Token).Set("clamp")
        tex.CreateInput("fallback", T.Float4).Set(Gf.Vec4f(0.))
        tex.CreateInput("st", T.Float2).ConnectToSource(reader.CreateOutput("result", T.Float2))
        surface.CreateInput("opacity", T.Float).ConnectToSource(tex.CreateOutput("r", T.Float))
    mat.CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(), "surface")
    return mat


def mesh(stage, path, material, n, begin, end, soft=False):
    obj = UsdGeom.Mesh.Define(stage, path)
    obj.CreateSubdivisionSchemeAttr("none")
    obj.CreateDoubleSidedAttr(soft)
    if soft:
        indices = np.arange(4*n, dtype=np.int32)
    else:
        indices = (6*np.arange(n, dtype=np.int32)[:,None]+FACES).ravel()
    counts = np.full(n if soft else n*8, 4 if soft else 3, np.int32)
    obj.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(counts))
    obj.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(indices))
    UsdShade.MaterialBindingAPI.Apply(obj.GetPrim()).Bind(material)
    vis = obj.CreateVisibilityAttr()
    for when,value in [(0.,"invisible"), (begin,"inherited"), (end,"invisible")]:
        vis.Set(value, float(when))
    return obj


def key(obj, when, points):
    x = np.asarray(points, np.float32).reshape(-1,3)
    check(np.isfinite(x).all(), "Non-finite points")
    obj.GetPointsAttr().Set(as_vecs(x), float(when))
    obj.GetExtentAttr().Set(as_vecs([x.min(axis=0),x.max(axis=0)]), float(when))


def sparks(stage, tc, rows, mats):
    # One material and one fixed interval-coloured mesh per car and batch
    # of births. Overlapping lives never move from batch to batch or change
    # material. Bounding the batches avoids storing long runs of empty slots.
    first = np.full(rows["id"].max()+1, len(tc), np.int32)
    np.minimum.at(first, rows["id"], rows["key"])
    group = (rows["car"]*1000 + rows["kind"]*100 +
             (tc[first[rows["id"]]]//56).astype(np.int32))
    total = 0
    slots = 0
    for code in np.unique(group):
        parts = rows[group == code]
        i, j = int(parts["key"][0])-1, int(parts["key"][-1])+1
        ids, number = parts["id"], int(parts["car"][0])
        band = int(parts["kind"][0])
        cache = dict(frame=tc, ids=ids, kind=np.zeros_like(ids), points=parts["point"],
                     widths=2*parts["width"], velocities=np.zeros_like(parts["point"]))
        layout = Topology(cache, parts["key"], 0, 1.)
        total += layout.kept
        slots += layout.capacity
        root = "/Traffic" if number in (10,20) else "/Skids"
        name = f"{BASE}{root}/Car{number}/B{code%100}_{band}"
        obj = mesh(stage, name, mats[band], layout.capacity, tc[i], tc[j])
        obj.GetPrim().SetCustomDataByKey("raceNumber", number)
        for k in range(i, j+1):
            # Zero velocity stretch: an instantaneous octahedron. The actual
            # path trace/sampling plan, not a line or ribbon, makes the blur.
            key(obj, tc[k], layout.geometry(cache,k,1.,0.))
    return dict(trajectories=total, fixed_slots=slots, max_radius_m=float(rows["width"].max()))


def smoke(stage, tc, rows, material):
    n = int(rows["id"].max())+1
    count = n*len(LEVELS)
    begin,end = int(rows["key"][0])-1, int(rows["key"][-1])+1
    obj = mesh(stage, LOCK, material, count, tc[begin], tc[end], True)
    obj.GetPrim().SetDocumentation("Apex #31 front left only. #14 advects the wake, not a second emitter.")
    uv = np.tile(np.array([[0.,0.],[1.,0.],[1.,1.],[0.,1.]], np.float32), (count,1,1))
    uv[1::2,:,1] = 1.-uv[1::2,:,1]
    uv[:,:,0] = (uv[:,:,0] + np.arange(count)[:,None]%len(LEVELS))/len(LEVELS)
    st = UsdGeom.PrimvarsAPI(obj).CreatePrimvar("st", T.TexCoord2fArray, "vertex")
    st.Set(Vt.Vec2fArray.FromNumpy(uv.reshape(-1,2)))
    # Fixed, tilted world-space slices. No plate, screen projection, camera
    # transform or glow; puffs are shaded and cut by physical scene surfaces.
    rand = np.random.default_rng(2018040831).random((2,n,len(LEVELS),1))
    az = (rand[0]-.5)*1.30
    bank = .24+.55*rand[1]
    u = np.concatenate([-np.sin(az),np.cos(az),np.zeros_like(az)],-1)
    v = np.concatenate([-np.sin(bank)*np.cos(az),-np.sin(bank)*np.sin(az),np.cos(bank)],-1)
    axes = np.stack((-u-v,u-v,u+v,-u+v),axis=2)
    threshold = np.cumsum(LEVELS)-LEVELS
    starts = np.full(n,len(rows),np.int32)
    np.minimum.at(starts, rows["id"], np.arange(len(rows)))
    centers = rows["point"][starts].copy()
    span = np.r_[0,np.cumsum(np.bincount(rows["key"],minlength=len(tc)))]
    for k in range(begin,end+1):
        packet = rows[span[k]:span[k+1]]
        m = len(packet)
        check(np.array_equal(packet["id"], np.arange(m)), "Puff birth order drift")
        # Inactive strands collapse at their own birth/death positions.
        centers[:m] = packet["point"]
        scale = np.zeros((n,len(LEVELS)))
        share = np.clip((.93*packet["tau"][:,None]-threshold)/LEVELS,0.,1.)
        scale[:m] = 3.*packet["width"][:,None]*np.sqrt(share)
        key(obj, tc[k], centers[:,None,None,:]+scale[:,:,None,None]*axes)
    return dict(emitter="31 FL", wake="14", puffs=n, first_key=float(tc[begin+1]),
                last_key=float(tc[end-1]), opacity_lobes=len(LEVELS))


def write(stage_path, tex, tc, particles, traffic, metadata):
    stage = Usd.Stage.CreateNew(str(stage_path))
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, "Z")
    stage.SetTimeCodesPerSecond(FPS)
    stage.SetFramesPerSecond(FPS)
    stage.SetStartTimeCode(0.)
    stage.SetEndTimeCode(1093.)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage,"/World").GetPrim())
    base = UsdGeom.Xform.Define(stage,BASE).GetPrim()
    base.SetDocumentation("Dry shot FX only. Observed incident cues, not measured wheel lock or contact forces.")
    base.SetCustomDataByKey("bh:physicsSHA256", metadata["race_sha256"])
    base.SetCustomDataByKey("bh:cameraSHA256", metadata["camera_sha256"])
    base.SetCustomDataByKey("hasBackgroundJets", bool(traffic))
    UsdGeom.Scope.Define(stage, BASE+"/Looks")
    UsdGeom.Xform.Define(stage, BASE+"/Skids")
    if traffic:
        UsdGeom.Xform.Define(stage, BASE+"/Traffic")
    for number in ([31,44,27,10,20] if traffic else [31,44,27]):
        parent = "/Traffic" if number in (10,20) else "/Skids"
        UsdGeom.Xform.Define(stage, BASE+parent+"/Car"+str(number))
    mats = [material(stage,"Warm",(7.8,4.45,2.15)), material(stage,"Hot",(24.,18.8,12.6))]
    is_smoke = particles["kind"] == 2
    metadata["sparks"] = sparks(stage,tc,particles[~is_smoke],mats)
    metadata["smoke"] = smoke(stage,tc,particles[is_smoke],material(stage,"Smoke",texture=tex))
    stage.GetRootLayer().Save()


def verify(path, report):
    stage = Usd.Stage.Open(str(path))
    check(stage and not stage.GetCompositionErrors() and
          stage.GetDefaultPrim().GetPath() == Sdf.Path("/World") and
          UsdGeom.GetStageMetersPerUnit(stage) == 1. and UsdGeom.GetStageUpAxis(stage) == "Z" and
          stage.GetFramesPerSecond() == stage.GetTimeCodesPerSecond() == FPS and
          stage.GetStartTimeCode() == 0. and stage.GetEndTimeCode() == 1093., "Invalid reopened stage")
    base = UsdGeom.Xform.Get(stage,BASE)
    check(base and not base.GetOrderedXformOps(), "Incident rebase")
    check(base.GetPrim().GetCustomDataByKey("bh:physicsSHA256") == report["race_sha256"],
          "Physics provenance mismatch")
    check(bool(stage.GetPrimAtPath(BASE+"/Traffic")) == report["with_traffic"], "Traffic mismatch")
    counts = {int(f):{} for f in report["counts"]}
    meshes = 0
    for prim in stage.Traverse():
        check((prim.GetPath() == Sdf.Path("/World") or prim.GetPath().HasPrefix(BASE)) and
              prim.GetTypeName() in ("Xform","Scope","Mesh","Material","Shader"),
              "Unexpected non-incident prim "+str(prim.GetPath()))
        if not prim.IsA(UsdGeom.Mesh):
            continue
        meshes += 1
        obj = UsdGeom.Mesh(prim)
        attr = obj.GetPointsAttr()
        samples = attr.GetTimeSamples()
        check(len(samples) >= 3 and not obj.GetFaceVertexCountsAttr().ValueMightBeTimeVarying()
              and not obj.GetFaceVertexIndicesAttr().ValueMightBeTimeVarying(), "Topology changed")
        mat = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()[0]
        shader = mat.ComputeSurfaceSource()[0]
        is_puff = str(prim.GetPath()) == LOCK
        n = 4 if is_puff else 6
        size = int(max(obj.GetFaceVertexIndicesAttr().Get()))+1
        if is_puff:
            mask_node = UsdShade.Shader.Get(stage,BASE+"/Looks/Smoke/Coverage")
            asset = mask_node.GetInput("file").Get()
            check(asset.path.startswith("./") and asset.resolvedPath and
                  len(UsdGeom.PrimvarsAPI(obj).GetPrimvar("st").Get()) == size and
                  shader.GetInput("opacity").HasConnectedSource() and not shader.GetInput("emissiveColor"),
                  "Missing mask/UVs or self-lit smoke")
            with Image.open(asset.resolvedPath) as image:
                check(np.array_equal(np.asarray(image),mask()), "Changed smoke coverage")
        else:
            check(shader.GetInput("emissiveColor"), "Missing skid chip shader")
        for t in (samples[0],samples[-1]):
            p = np.asarray(attr.Get(t)).reshape(-1,n,3)
            check(p.size == 3*size and np.isfinite(p).all() and
                  np.all(p == p[:,:1]), "Uncollapsed endpoint")
        for t in counts:
            if not samples[0] < t < samples[-1]:
                continue
            p = np.asarray(attr.Get(float(t))).reshape(-1,n,3)
            check(len(p)*n == size and np.isfinite(p).all(), "Invalid animation sample")
            live = np.any(p != p[:,:1], axis=(1,2))
            if is_puff:
                live = live.reshape(-1,len(LEVELS)).any(axis=1)
                name = "31FL"
            else:
                name = str(prim.GetCustomDataByKey("raceNumber"))
                check(np.ptp(p,axis=1).max() < .0222, "Unexpected pre-baked spark streak")
            if live.any():
                counts[t][name] = counts[t].get(name,0) + int(live.sum())
    check(meshes and {str(k):v for k,v in counts.items()} == report["counts"],
          "Reopened USD disagrees with the native event counts")
    return meshes


def generate(args):
    dst = args.out.resolve()
    tex = dst.with_suffix(".smoke.png")
    receipt = dst.with_suffix(".json")
    check(dst.suffix == ".usdc", "Use a new .usdc filename")
    if args.verify_only:
        report = json.loads(receipt.read_text())
        check(verify(dst,report) == report["mesh_count"] and sha(dst) == report["layer_sha256"],
              "Reopened asset changed")
        return report
    check(args.physics and not any(p.exists() for p in (dst,tex,receipt)),
          "Supply the authoritative PhysX cache and a fresh destination")
    keys = clock(args.cameras)
    tc = keys[:,0]
    ticks, residual = rails(args.physics)
    raw = capture(ticks, keys, args.with_traffic, args.probe)
    times = tc[raw["key"]]
    puffs = raw["kind"] == 2
    expected = {31,44,27} | ({10,20} if args.with_traffic else set())
    check(set(raw["car"][~puffs]) == expected and set(raw["car"][puffs]) == {31},
          "Unexpected source car IDs")
    check(np.all((times[puffs] > 574.6) & (times[puffs] < 719.5)) and
          np.all((times[~puffs] >= 228.53) & (times[~puffs] < 574.6)), "Incident timing drift")
    frames = PROBES if args.probe else (227,228,229,230,231,232,233,234,236,251,267,305,306,357,364,382,410,445,
                                       491,492,493,498,526,570,574,576,580,590,600,625,720)
    counts = {}
    for f in frames:
        cars, n = np.unique(raw["car"][(times == f) & ~puffs],return_counts=True)
        counts[str(f)] = {str(c):int(v) for c,v in zip(cars,n)}
        smoke_count = int(np.count_nonzero((times == f) & puffs))
        if smoke_count:
            counts[str(f)]["31FL"] = smoke_count
    if not args.probe:
        check(not counts['228'] and set(counts['230'])=={'31'} and counts['229'].get('31',0)>0,
              'First #31 contact missing or starts too early')
    check(set(counts["498"]) == {"27","31","44"} and counts["590"].get("31FL",0) > 40
          and (not args.with_traffic or {"20","10"} <= set(counts["410"])),
          "Representative exposures failed")
    report = dict(probe=args.probe, with_traffic=args.with_traffic, usd=list(Usd.GetVersion()),
                  layer=dst.name, mask=tex.name, race_sha256=sha(args.physics),
                  camera_sha256=sha(args.cameras), counts=counts, fl_xy_residual_max_m=residual,
                  apex_sha256={n:sha(ROOT/"apex"/n) for n in
                               ("bh_sparks.cpp","bh_smoke.cpp","bh_motion.cpp","bh_track.h","bh_camera.h")})
    if not args.probe:
        row = raw[puffs][0]
        t = keys[row["key"],1]
        fl = np.array([np.interp(t,ticks[:,0],ticks[:,k]) for k in (20,21)])
        delta = float(np.linalg.norm(row["point"][:2]-fl))
        check(delta < 1.4, "First smoke far from the #31 FL contact")
        report["first_smoke_fl_xy_distance_m"] = delta
    dst.parent.mkdir(parents=True,exist_ok=True)
    Image.fromarray(mask()).save(tex)
    write(dst,tex,tc,raw,args.with_traffic,report)
    report.update(mesh_count=verify(dst,report), bytes=dst.stat().st_size,
                  layer_sha256=sha(dst), status="PASS")
    receipt.write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    return report


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--physics", type=Path)
    ap.add_argument("--cameras", type=Path, default=ROOT/"setup/targets/cameras.csv")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--with-traffic", action="store_true")
    mode = ap.add_mutually_exclusive_group()
    mode.add_argument("--probe", action="store_true")
    mode.add_argument("--verify-only", action="store_true")
    result = generate(ap.parse_args())
    print(json.dumps({k:result[k] for k in ("status","probe","layer","mesh_count","bytes","sparks","smoke")}))
