#!/usr/bin/env python3
"""Separate full-detail traffic layer. Build and verify from the project root.

    make -j8 -f replay/r01/traffic/Makefile
    python -B replay/r01/traffic/author.py build --physics PATH --out DIRECTORY
    python -B replay/r01/traffic/author.py verify --physics PATH --out DIRECTORY

The four-car cache is read only for its clock and identity. None of its
positions, offsets, vehicle prims or simulation state are repurposed.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[2]
sys.path[:0] = [str(HERE), str(HERE.parent), str(PROJECT), str(PROJECT/"cars")]
from source import FIELD, TEAMS, SOFT, samples, write_cache
from compose import Clock, metadata
from build import library
from model_check import inspect
from cars import spec

TRAFFIC = "/World/Traffic"
CAMERAS = PROJECT / "setup/targets/cameras.csv"
KINEMATICS = "Kinematic background, bh_motion.cpp; not dynamic PhysX vehicles."
PRECISION = UsdGeom.XformOp.PrecisionDouble
ORDER = spec.ORDER
TABLE = spec._pickups()
WHEELS = [spec._wheel(c, TABLE) for c in ORDER]
BASE = np.array([spec.BASE, 0., 0.])
PROBES = [0, 120, 305, 306, 333, 415, 491, 492, 587, 719, 720, 844, 959, 960, 985, 1093]


def check(valid, message):
    if not valid:
        raise ValueError(message)


def identity(n):
    return "Car_" + str(n)


def write_json(path, obj):
    path.write_text(json.dumps(obj, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def sha(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def timeline(physics):
    clock = Clock(CAMERAS)
    with np.load(physics, allow_pickle=False) as data:
        check(data["car"].tolist() == [44,14,31,27], "Wrong principal cache")
        native = data["time"].copy()
    check(clock.frames == 1094 and native.shape == (2719,) and
          np.allclose(native, np.arange(2719)/120.-4., rtol=0, atol=1e-9),
          "Unknown camera or 120 Hz clock")
    return native, clock, clock.keys(native)


def geometry(emit, directory, scratch, n):
    """Reuse the full CAD split without changing the primary car whitelist."""
    compound = "Soft" if n in SOFT else "Supersoft"
    directory.mkdir()
    with tempfile.TemporaryDirectory(dir=scratch) as td:
        indexed = Path(td)
        subprocess.run([emit, str(n), compound, indexed], cwd=scratch, check=True)
        with (indexed/"parts.tsv").open() as f:
            rows = list(csv.reader(f, delimiter="\t"))
        with (indexed/"sleeves.tsv").open() as f:
            arms = {key:[list(map(float,row[:3])), list(map(float,row[3:]))]
                    for key,*row in csv.reader(f, delimiter="\t")}
        layers = {k:library(directory, indexed, rows, k) for k in ("model","dry","wet")}
    check(set(arms) == {"SleeveL","SleeveR"}, f"{n}: bad sleeve anchors")
    for label,layer in layers.items():
        check(not (layer["lights"] or layer["emitter_proxy_triangles"] or
                   layer["quantized_materials"]), f"{n}: unexpected fixture/LOD {label}")
    geo = dict(number=n, team=TEAMS[FIELD.index(n)], dry=compound, wet="Intermediate",
               origin="rear axle ground", insert="neutral shell, opaque visor",
               layers=layers, sleeves=arms)
    write_json(directory/"geometry.json", geo)
    write_json(directory/"checked.json", inspect(directory))
    return geo


def outline(directory):
    """Radial support of each authored tire at any spin, both tire sets.

    Work on the actual meshed sidewalls, shoulders, ink and tread. The convex
    hull is only a support-function accelerator, never a visible primitive.
    """
    result = {}
    for v in ("dry","wet"):
        stage = Usd.Stage.Open(str(directory/(v+".usdc")))
        result[v] = []
        for c in ORDER:
            tire = stage.GetPrimAtPath("/Tires/"+c)
            points = np.concatenate([np.asarray(UsdGeom.Mesh(p).GetPointsAttr().Get())
                                     for p in Usd.PrimRange(tire) if p.IsA(UsdGeom.Mesh)])
            x,y,z = points.astype(np.float64).T
            profile = np.column_stack([np.hypot(x,z),y])
            result[v].append(profile[ConvexHull(profile).vertices])
    return result


def heights(profile, tilt):
    return np.max(np.column_stack([np.sqrt(1.-tilt**2), -tilt]) @ profile.T, axis=1)


def placement(d, profiles):
    # bh::onRoad already contains sprung heave, road slope and roll. Static
    # components in cars/model.cpp use the rear ground pivot. Change the
    # front origin to that pivot ONCE. No COM/body offset enters this path.
    r = d["matrix"][:,:,:3]
    trans = d["matrix"][:,:,3]
    root = trans - r @ BASE
    up = np.einsum("nij,nj->ni", r,d["up_local"])
    check(np.max(abs(trans - up*d["heave"][:,None] - d["front"])) < 2e-6,
          "Front axle or sprung frame mismatch")
    check(np.max(abs(np.linalg.det(d["axes"])-1.)) < 2e-6, "Mirrored upright basis")
    hub0 = trans[:,None,:] + np.einsum("nij,nwj->nwi",r,d["hub"])
    lateral = np.einsum("nij,nwj->nwi", r,d["axes"][:,:,:,1])
    tilt = (lateral*d["normal"]).sum(axis=2)
    # Signed perpendicular distance from the nominal hub to the surface
    # tangent at each wheel, not one flat road plane through the chassis.
    height = (hub0[:,:,2]-d["road_z"]) * d["normal"][:,:,2]
    support = {v:np.stack([heights(profile,tilt[:,k]) for k,profile in enumerate(row)],1)
               for v,row in profiles.items()}
    target = np.maximum(support["wet"],support["dry"])
    dz = (target-height) / np.einsum("ni,nwi->nw", up,d["normal"])
    correction = d["up_local"][:,None,:]*dz[:,:,None]
    hub = d["hub"] + BASE + correction
    tips = d["tips"] + BASE + correction[:,:,None,:]
    check(np.max(abs(dz)) < .045, "Unreasonable background hub correction")
    return dict(root=root, r=r, hub=hub, tips=tips, hub0=hub0, target=target,
                support=support, dz=dz)


def aligned(rest, current, origin):
    """Fit the original continuously redrawn link ends, not a second force law.

    The source retessellates from the stationary pickup to a moving upright.
    Carry the same endpoints with axial stretch and a shortest-arc turn while
    keeping the transverse profile. USD uses row vectors.
    """
    length = np.linalg.norm(rest)
    axis = rest / length
    size = np.linalg.norm(current, axis=1)
    direction = current / size[:,None]
    q = np.column_stack([np.cross(axis,direction), 1+direction @ axis])
    stretch = np.eye(3) + (size/length - 1.)[:,None,None]*np.outer(axis,axis)
    result = np.broadcast_to(np.eye(4),(len(size),4,4)).copy()
    result[:,:3,:3] = (Rotation.from_quat(q).as_matrix() @ stretch).swapaxes(1,2)
    result[:,3,:3] = origin
    check(np.max(abs(rest @ result[:,:3,:3] - current)) < 1e-8, "Unanchored link")
    return result


def quaternions(rotations):
    q = Rotation.from_matrix(np.ascontiguousarray(rotations)).as_quat()
    # First entry is the default, followed by the exposed chronology.
    flip = np.sum(q[:-1]*q[1:],axis=1) < 0.
    q[1:] *= np.cumprod(np.where(flip,-1.,1.))[:,None]
    return q


def referenced(stage, path, filename, target):
    prim = UsdGeom.Xform.Define(stage,path).GetPrim()
    check(filename.startswith("./") and prim.GetReferences().AddReference(filename,Sdf.Path(target)),
          "Non-relative or broken reference: "+filename)
    return prim


def drive(directory, geo, clock, keys, d, pos, visible):
    stage = Usd.Stage.CreateNew(str(directory/"motion.usdc"))
    metadata(stage, clock)
    car = referenced(stage, "/Car", "./model.usdc", "/Car")
    stage.SetDefaultPrim(car)
    car.SetDocumentation(KINEMATICS)
    car.SetCustomDataByKey("bh:number",int(geo["number"]))
    car.SetCustomDataByKey("bh:team",geo["team"])
    car.SetCustomDataByKey("bh:origin","rear axle ground")
    tc = [Usd.TimeCode.Default()] + keys[:,0].tolist()
    check(len(tc) == len(d["time"]), "Invalid source clock")

    def node(name):
        path = "/Car" + ("/"+name if name else "")
        obj = UsdGeom.Xform.Get(stage, path)
        check(obj and not obj.GetOrderedXformOps(), "Missing or pre-posed "+path)
        return obj

    def key(op, values, convert):
        check(len(values)==len(tc), "Missing motion sample")
        with Sdf.ChangeBlock():
            for t,v in zip(tc,values):
                op.Set(convert(v), t)

    def flexible(path, a, b, moving):
        a,b = np.array(a),np.array(b)
        transforms = aligned(b-a, moving-a, a)
        key(node(path).AddTransformOp(PRECISION), transforms,
            lambda m:Gf.Matrix4d(m.tolist()))

    def rigid(path, translate, rotations):
        obj = node(path)
        key(obj.AddTranslateOp(PRECISION),translate,lambda v:Gf.Vec3d(*v.tolist()))
        key(obj.AddOrientOp(PRECISION),quaternions(rotations),
            lambda q:Gf.Quatd(*q[[3,0,1,2]].tolist()))

    rigid("",pos["root"],pos["r"])
    # Preserve the source's per-frame active gate, including the whole
    # exposure. Visibility onsets are held tokens, not transform teleports.
    vis = UsdGeom.Imageable(car).CreateVisibilityAttr()
    for i in np.flatnonzero(np.r_[True,visible[1:]!=visible[:-1]]):
        value = UsdGeom.Tokens.inherited if visible[i] else UsdGeom.Tokens.invisible
        if not i:
            vis.Set(value)
        vis.Set(value, float(i)-.5)
    for k,w in enumerate(WHEELS):
        # Upright basis already includes steering and static camber. No
        # rotation on the caliper or duct below it. Spin the disc/hub/rim
        # and the selected tire ONLY about this unspun frame's +Y.
        rigid(w["upright"],pos["hub"][:,k],d["axes"][:,k])
        key(node(w["spin"]).AddRotateYOp(PRECISION),np.degrees(d["spin"][:,k]),float)
        for j,item in enumerate(w["links"]+w["services"]):
            flexible(item["path"],item["in_m"],item["out_m"],pos["tips"][:,k,j])
    steering = Rotation.from_rotvec(d["steer"][:,None]*np.array(spec.COLUMN_AXIS)).as_matrix()
    column = np.asarray(spec.COLUMN)
    rigid("Cockpit/Steering",np.broadcast_to(column,(len(tc),3)),steering)
    for name,(a,b) in geo["sleeves"].items():
        flexible("Cockpit/"+name,a,b,column + steering @ (np.array(b)-column))
    # bh_motion's background DRS channel is closed throughout. Preserve its
    # hinge and actuator origins; do not invent activations on these cars.
    check(not d["drs"].any(), "Unexpected new DRS cue")
    for name,anchor in (("Flap",spec.DRS),("Actuator",spec.JACK)):
        node("Aero/Rear/"+name).AddTranslateOp(PRECISION).Set(Gf.Vec3d(*anchor))
    check(not stage.GetCompositionErrors(), str(stage.GetCompositionErrors()))
    stage.GetRootLayer().Save()


def root_layer(file, clock, numbers):
    stage = Usd.Stage.CreateNew(str(file))
    metadata(stage,clock)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage,"/World").GetPrim())
    traffic = UsdGeom.Xform.Define(stage,TRAFFIC).GetPrim()
    traffic.SetDocumentation(KINEMATICS + " Exact driver clock and camera cuts shared across variants.")
    for n in numbers:
        asset = identity(n)
        referenced(stage,TRAFFIC+"/"+asset,"./"+asset+"/motion.usdc","/Car")
    weather = traffic.GetVariantSets().AddVariantSet("weather")
    for v in ("dry","wet"):
        weather.AddVariant(v)
        weather.SetVariantSelection(v)
        with weather.GetVariantEditContext():
            for n in numbers:
                asset = identity(n)
                for c,w in zip(ORDER,WHEELS):
                    path = TRAFFIC+"/"+asset+"/"+w["tire"]
                    referenced(stage,path,f"./{asset}/{v}.usdc","/Tires/"+c)
    weather.SetVariantSelection("dry")
    check(not stage.GetCompositionErrors(), str(stage.GetCompositionErrors()))
    stage.GetRootLayer().Save()


def materials(stage, path, geo, v):
    """Check bound, composed geometry (not merely unreferenced library counts)."""
    car = stage.GetPrimAtPath(path)
    check(car and car.GetCustomDataByKey("bh:number")==geo["number"], "Swapped traffic entry")
    layers = geo["layers"]
    ink = np.array(spec.GREEN if v=="wet" else spec.DRY[geo["dry"]][1])
    mark, visor, gloss, files, bound = set(), [], [], set(), set()
    meshes = faces = 0
    for p in Usd.PrimRange(car):
        rel = str(p.GetPath())[len(path)+1:]
        if p.IsA(UsdShade.Shader) and p.HasAttribute("inputs:file"):
            fn = p.GetAttribute("inputs:file").Get()
            check(fn.path.startswith("./") and fn.resolvedPath and Path(fn.resolvedPath).is_file(),
                  f"{path} unresolved or absolute texture {fn}")
            files.add(fn.path)
        check("Light" not in p.GetTypeName(), f"{path} unexpected light")
        if not p.IsA(UsdGeom.Mesh):
            continue
        mesh = UsdGeom.Mesh(p)
        check(mesh.GetPurposeAttr().Get()==UsdGeom.Tokens.default_ and
              not p.GetCustomDataByKey("bridge:emitterProxy"), "Non-render mesh in traffic")
        mat = UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()[0]
        check(mat and str(mat.GetPath()).startswith(path+"/"), f"{path} broken binding {rel}")
        shader = mat.ComputeSurfaceSource()[0]
        check(shader and shader.GetIdAttr().Get()=="UsdPreviewSurface", "Unexpected surface")
        bound.add(str(mat.GetPath()))
        meshes += 1
        faces += len(mesh.GetFaceVertexCountsAttr().Get())
        if rel.startswith("Cockpit/Helmet/Visor/"):
            visor.append(shader.GetInput("opacity").Get())
        if rel.startswith("Cockpit/Helmet/Shell/") and mat.GetPrim().GetCustomDataByKey("bridge:finish")=="PAINT":
            gloss.append(np.asarray(shader.GetInput("diffuseColor").Get()))
        if "/Spin/Tire/Lettering/" in rel:
            color = np.asarray(shader.GetInput("diffuseColor").Get())
            if np.linalg.norm(color-ink)<1e-5:
                mark.add(rel.split("/")[1])
    check(visor and min(visor)==1. and gloss and np.allclose(gloss,[.46,.48,.50],atol=1e-6),
          f"{path}: insert is not neutral and opaque")
    check(files and set(ORDER)==mark and bound, f"{path}: missing weave, ink or materials")
    check(meshes == layers["model"]["meshes"]+layers[v]["meshes"] and
          faces == layers["model"]["triangles"]+layers[v]["triangles"],
          f"{path}: dropped or duplicated visible geometry")
    for w in WHEELS:
        tire = path+"/"+w["tire"]
        check(all(bool(stage.GetPrimAtPath(tire+"/"+part)) == (v==which)
                  for part,which in (("Slick","dry"),("DirectionalBlocks","wet"),("WaterChannels","wet"))),
              f"Wrong or doubled tire {tire}")
    return dict(meshes=meshes, triangles=faces, bindings=len(bound), images=len(files))


def matrices(obj, times):
    # Read the actual composed xform (including op order), not the source data.
    xf = UsdGeom.Xformable(obj)
    return np.stack([np.asarray(xf.GetLocalTransformation(t)).T for t in times])


def inspect_motion(stage, path, clock, keys, data, pos, center):
    car = stage.GetPrimAtPath(path)
    times = keys[:,0].tolist()
    for op in ("translate","orient"):
        check(np.allclose(car.GetAttribute("xformOp:"+op).GetTimeSamples(), times,
                          rtol=0,atol=1e-9), "Lost native time codes")
    vis = UsdGeom.Imageable(car).GetVisibilityAttr()
    actual = [vis.Get(i) != UsdGeom.Tokens.invisible for i in range(clock.frames)]
    check(np.array_equal(actual,center["active"]), "Incorrect traffic entry/exit")
    base = matrices(car, times)
    front = base[:,:3,3] + base[:,:3,:3] @ BASE
    front_err = float(np.linalg.norm(front-data["matrix"][:,:,3],axis=1).max())
    check(front_err < 2e-6 and np.max(abs(base[:,:3,:3]-pos["r"])) < 2e-6,
          "Incorrect world transform or repeated axle offset")
    scan = matrices(car,list(range(clock.frames)))
    shutter = scan[:,:3,3] + scan[:,:3,:3] @ BASE
    center_err = float(np.linalg.norm(shutter-center["matrix"][:,:,3],axis=1).max())
    check(center_err < .004, f"Bad frame-center interpolation: {center_err:.7f} m")
    selected = sorted(set([0,len(times)-1]+[int(np.argmin(abs(keys[:,0]-i))) for i in PROBES]+
                          [times.index(float(t)) for t,_ in clock.guards]))
    spin_err = axle_err = rod_err = 0.
    for k,w in enumerate(WHEELS):
        def get(rel):
            return stage.GetPrimAtPath(path+"/"+rel)
        upright = matrices(get(w["upright"]),times)
        axle_err = max(axle_err, float(np.max(abs(upright[:,:3,3]-pos["hub"][:,k]))),
                       float(np.max(abs(upright[:,:3,:3]-data["axes"][:,k]))))
        angle = get(w["spin"]).GetAttribute("xformOp:rotateY")
        check(angle.GetTypeName()==Sdf.ValueTypeNames.Double and angle.GetNumTimeSamples()==len(times),
              "Wheel spin must be unwrapped double degrees")
        travel = np.radians([angle.Get(t) for t in times])
        check(np.diff(travel).min()>=-1e-8 and np.ptp(travel)>1000.,
              "Reversed, wrapped or frozen wheel")
        spin_err = max(spin_err,float(np.max(abs(travel-data["spin"][:,k]))))
        for i in selected:
            cache = UsdGeom.XformCache(Usd.TimeCode(times[i]))
            def world(rel):
                return np.asarray(cache.GetLocalToWorldTransform(get(rel))).T
            # Check non-spinning caliper AND independently rotating hub,
            # disc and selected tire in composed world space.
            axle = base[i] @ upright[i]
            rotating = axle.copy()
            rotating[:3,:3] = axle[:3,:3] @ Rotation.from_rotvec([0,travel[i],0]).as_matrix()
            for component in ("caliper","duct","rim","disc","tire"):
                expected = axle if component in ("caliper","duct") else rotating
                axle_err = max(axle_err,float(np.max(abs(world(w[component])-expected))))
            for j,item in enumerate(w["links"]+w["services"]):
                rest = np.array(item["out_m"])-item["in_m"]
                observed = world(item["path"]) @ np.r_[rest,1.]
                expected = base[i] @ np.r_[pos["tips"][i,k,j],1.]
                rod_err = max(rod_err,float(np.linalg.norm(observed-expected)))
    check(spin_err < 1e-8 and axle_err < 2e-6 and rod_err < 2e-6,
          f"Axle or endpoint mismatch: {spin_err}, {axle_err}, {rod_err}")
    return dict(front_anchor_m=front_err, frame_centers_m=center_err, link_tip_m=rod_err,
                spin_rad=spin_err, axle_matrix=axle_err)


def inspect_root(file, clock, keys, pose, numbers):
    stage = Usd.Stage.Open(str(file))
    check(stage and not stage.GetCompositionErrors() and
          str(stage.GetDefaultPrim().GetPath())=="/World" and
          UsdGeom.GetStageUpAxis(stage)==UsdGeom.Tokens.z and UsdGeom.GetStageMetersPerUnit(stage)==1.
          and stage.GetFramesPerSecond()==50. and stage.GetTimeCodesPerSecond()==50.
          and stage.GetStartTimeCode()==0. and stage.GetEndTimeCode()==clock.end, "Invalid root")
    traffic = stage.GetPrimAtPath(TRAFFIC)
    check(traffic and not UsdGeom.Xform(traffic).GetOrderedXformOps() and
          set(c.GetName() for c in traffic.GetChildren())==set(map(identity,numbers)),
          "Missing/duplicate/rebased field")
    stage.SetEditTarget(stage.GetSessionLayer())
    selector = traffic.GetVariantSet("weather")
    check(selector.GetVariantSelection()=="dry", "Expected dry default")
    report = dict(numbers=list(numbers), keys=len(keys), frames=clock.frames, variants={}, max_errors={})
    for v in ("dry","wet"):
        check(selector.SetVariantSelection(v) and selector.GetVariantSelection()==v and
              not stage.GetCompositionErrors(), f"Composition failed: {v}")
        totals = dict(triangles=0, meshes=0, bindings=0, images=0)
        for n in numbers:
            path = TRAFFIC+"/"+identity(n)
            directory = file.parent/identity(n)
            geo = json.loads((directory/"geometry.json").read_text())
            counts = materials(stage,path,geo,v)
            for name,value in counts.items():
                totals[name] += value
            data = samples(n,keys[:,1],pose)
            center = samples(n,clock.t,pose)
            pos = placement(data,outline(directory))
            errors = inspect_motion(stage,path,clock,keys,data,pos,center)
            errors["support_gap_m"] = float(np.max(pos["target"]-pos["support"][v]))
            check(errors["support_gap_m"] < .003, "Wet-dry support mismatch")
            for k,x in errors.items():
                report["max_errors"][k] = max(report["max_errors"].get(k,0.), x)
            print("Reopened",v,n,counts["triangles"],"triangles",flush=True)
        report["variants"][v] = totals
    return report


def assemble(dest, exe, physics):
    native,clock,keys = timeline(physics)
    dest.mkdir(parents=True,exist_ok=False)
    os.environ.pop("WHEEL_Z",None)
    emit,pose = exe/"emit",exe/"pose"
    # All bridge files and the original donor's temporary maps live only in
    # scratch. The exported rivals do not use the painted donor textures.
    with tempfile.TemporaryDirectory(dir=dest.parent) as scratch_name:
        scratch = Path(scratch_name)
        os.environ["BRIDGE_TEXTURE_ROOT"] = str(scratch)
        subprocess.run([emit,"--paint"],cwd=scratch,check=True)
        cars = {}
        for n in FIELD:
            start = time.monotonic()
            target = dest/identity(n)
            geo = geometry(emit,target,scratch,n)
            data = samples(n,np.r_[clock.t[0],keys[:,1]],pose)
            controls = placement(data,outline(target))
            visible = samples(n,clock.t,pose)["active"]
            drive(target,geo,clock,keys,data,controls,visible)
            cars[n] = dict(team=geo["team"],compound=geo["dry"],
                           faces={name:info["triangles"] for name,info in geo["layers"].items()},
                           active_frames=int(visible.sum()), peak_hub_correction_m=float(abs(controls["dz"]).max()))
            print("Authored",n,cars[n],"s",round(time.monotonic()-start,2),flush=True)
            if n == FIELD[0]:
                # A real car, both weather choices, real trajectory. No reduced
                # fixture or proxy can cause the remaining nine to start.
                first = dest/"representative.usda"
                root_layer(first,clock,[n])
                print("Representative passed",inspect_root(first,clock,keys,pose,[n]),flush=True)
                first.unlink()
    write_cache(dest/"traffic.npz",native,pose)
    root_layer(dest/"Traffic.usda",clock,FIELD)
    write_json(dest/"manifest.json",dict(vehicles=cars, classification=KINEMATICS,
               frames=clock.frames, fps=50, keys=len(keys), guards=clock.cuts,
               clock_source_sha256=sha(physics), cameras_sha256=sha(CAMERAS),
               cache_sha256=sha(dest/"traffic.npz")))


def verify(dest, exe, physics):
    native,clock,keys = timeline(physics)
    manifest = json.loads((dest/"manifest.json").read_text())
    check(manifest["clock_source_sha256"]==sha(physics) and manifest["cameras_sha256"]==sha(CAMERAS)
          and manifest["cache_sha256"]==sha(dest/"traffic.npz"), "Input changed")
    with np.load(dest/"traffic.npz",allow_pickle=False) as d:
        check(tuple(d["car"])==FIELD and np.array_equal(d["time"],native), "Wrong traffic cache")
        for j,n in enumerate(FIELD):
            src = samples(n,native,exe/"pose")
            for channel in ("front","matrix","active","spin","yaw","speed","steer","road_steer"):
                check(np.array_equal(d[channel][:,j],src[channel]), f"Bad cache {n}/{channel}")
    report = inspect_root(dest/"Traffic.usda",clock,keys,exe/"pose",FIELD)
    report.update(ok=True, traffic_cache_sha256=manifest["cache_sha256"],
                  physics_sha256=manifest["clock_source_sha256"],
                  bytes=sum(p.stat().st_size for p in dest.rglob("*") if p.is_file()))
    write_json(dest/"verify.json",report)
    print(json.dumps(report),flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("phase", choices=["build","verify"])
    parser.add_argument("--out",type=Path,required=True)
    parser.add_argument("--physics",type=Path,required=True)
    parser.add_argument("--exe",type=Path,default=HERE/"build")
    args = parser.parse_args()
    (assemble if args.phase=="build" else verify)(
        args.out.resolve(), args.exe.resolve(), args.physics.resolve())
