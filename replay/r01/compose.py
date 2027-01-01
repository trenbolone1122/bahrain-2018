#!/usr/bin/env python3
"""Compose one motion layer and dry/wet shot roots. Run in the standalone USD environment.

    python -B replay/r01/compose.py --fixtures
    python -B replay/r01/compose.py --dry-only
    python -B replay/r01/compose.py
    python -B replay/r01/compose.py --traffic replay/r01/traffic/Traffic.usda
    python -B replay/r01/compose.py --incidents replay/r01/incidents/incidents.usdc
    python -B replay/r01/compose.py --verify-only

There is no implicit fixture, static-car or missing-effects fallback. The
camera and all physics clocks are seconds; authored USD time codes are frames.
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
import hashlib
import json
import os
from pathlib import Path
import sys
from uuid import uuid4

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parents[1]
sys.path[:0] = [str(PROJECT), str(PROJECT / "setup"), str(PROJECT / "setup" / "targets")]
import camera_layer
from cars.rig import CarRig
from newton_link.api import LinkageCache, validate_linkage_cache
from newton_link.geometry import quat_rotate_vec


IDS = ("W09_44", "MCL33_14", "VJM11_31", "RS18_27")
CORNERS = ("FL", "FR", "RL", "RR")
FPS = 50
TRACK = "/World/Track"
TRAFFIC = "/World/Traffic"
SPRAY = "/World/Spray"
INCIDENTS = "/World/Incidents"
STEERING_RATIO = 10.0  # estimate, consistent with the source wheel/road-wheel ratio
# Opening front-axle x [m] estimated from qualifying, then S2 last-open and
# first-closed frame from the live view. Not measured race telemetry. See EVIDENCE.md.
DRS_CUES = {"W09_44": (-180.,472,475), "MCL33_14": (-219.,386,389),
            "VJM11_31": (-193.,477,480), "RS18_27": (-210.,477,480)}
OPEN_RAMP = .10


@dataclass(frozen=True)
class Paths:
    manifest: Path = PROJECT / "cars/manifest.json"
    physics: Path = HERE / "cache/physx/race.npz"
    links: Path = HERE / "cache/newton/race_links.npz"
    cameras: Path = PROJECT / "setup/targets/cameras.csv"
    track: Path = HERE / "track/Sakhir.usda"
    spray: Path = HERE / "cache/warp/spray.usdc"
    traffic: Path | None = None
    incidents: Path | None = None
    out: Path = HERE

    def relative(self, file):
        name = Path(os.path.relpath(file, self.out)).as_posix()
        return name if name.startswith("../") else "./" + name


def check(condition, message):
    if not condition:
        raise ValueError(message)


def car_path(asset_id):
    return "/World/Cars/" + asset_id


def digest(path):
    with path.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


class Clock:
    """Piecewise 1:1 race clock; a broadcast cut is never a velocity ramp."""

    def __init__(self, csv_path):
        with csv_path.open(newline="") as f:
            rows = list(csv.DictReader(f))
        self.frames = len(rows)
        self.end = self.frames - 1
        check(rows and all(int(row["frame"]) == n for n, row in enumerate(rows)),
              "Camera frame IDs must run from zero without omissions")
        self.t = np.array([float(r["time"]) for r in rows])
        self.half = .5 * np.array([float(r["shutter"]) for r in rows])
        self.cuts = [i for i in range(1, self.frames) if rows[i]["shot"] != rows[i-1]["shot"]]
        check(np.isfinite(self.t).all() and (np.diff(self.t) > 0).all(), "Non-monotone race clock")
        check(((self.half > 0) & (self.half < .5 / FPS)).all(), "Invalid film shutter")
        self.gaps = [int(i+1) for i in np.flatnonzero(abs(np.diff(self.t) - 1/FPS) > 1e-7)]
        check(set(self.gaps) <= set(self.cuts), "Race-time discontinuity inside a shot")
        self.shots = list(zip([0] + self.cuts, [i-1 for i in self.cuts] + [self.end]))
        # QA includes actual shutter edges, centres, two interior times and
        # both sides of each protected cut.
        offsets = self.half[:, None] * np.array([-1., -.5, 0., .5, 1.])
        self.probes = np.column_stack(((np.arange(self.frames)[:, None]+FPS*offsets).ravel(),
                                      (self.t[:, None]+offsets).ravel()))
        self.guards = []
        for i in self.cuts:
            self.guards.extend([(i-.500001, self.t[i-1]+self.half[i-1]),
                                (i-.5, self.t[i]-self.half[i])])
        if self.guards:
            self.probes = np.vstack([self.probes, self.guards])

    def keys(self, native):
        """Keep every native physics sample inside the exposed shot spans.

        USD linearly interpolates translation and unbounded double rotateY;
        orient ops interpolate quaternions. Guard values mirror camera_layer.
        """
        check(native[0] <= self.t[0]-self.half[0] and native[-1] >= self.t[-1]+self.half[-1],
              "Physics cache does not cover both outer shutter edges")
        pairs = list(self.guards)
        for first, last in self.shots:
            a, b = self.t[first]-self.half[first], self.t[last]+self.half[last]
            ticks = native[(native > a+1e-10) & (native < b-1e-10)]
            pairs.extend([(first-FPS*self.half[first], a), (last+FPS*self.half[last], b)])
            pairs.extend(zip(first + (ticks-self.t[first])*FPS, ticks))
        keys = np.array(sorted(pairs), dtype=float)
        tc, sec = keys.T
        check((np.diff(tc) > 0).all(), "Ambiguous USD time samples")
        check(np.max(abs(np.interp(self.probes[:, 0], tc, sec)-self.probes[:, 1])) < 1e-8,
              "Shutter-time mapping drifted across a cut")
        return keys


def slerp(a, b, u):
    """Batch shortest-arc interpolation of unit xyzw quaternions."""
    dot = np.sum(a*b, axis=-1, keepdims=True)
    b = np.where(dot < 0, -b, b)
    theta = np.arccos(np.clip(abs(dot), 0., 1.))
    # sin(x)/x is well-conditioned at zero and normalizing removes the
    # shared factor sinc(theta). No zero-angle divide or long-arc sign flip.
    q = (1-u)*np.sinc((1-u)*theta/np.pi)*a + u*np.sinc(u*theta/np.pi)*b
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


def refine_orientation(keys, q):
    """Reduce raw Gf quaternion interpolation error for nearly aligned rotations.

    Gf.Slerp has a near-angle linear branch. Its result can be slightly
    shorter than one, and the Xform angle built from 2*acos(real) then
    differs from that of a normalized SLERP, especially near the identity.
    Estimate that angular error at the midpoint, subdivide quadratically
    to target one microradian, and check the actual axle in the reopened USD.
    Do not insert anything between opposite sides of a cut.
    """
    a, b = q[:-1], q[1:]
    b = np.where(np.sum(a*b,axis=-1,keepdims=True)<0, -b, b)
    mid = .5*(a+b)
    real = abs(mid[:,3])
    normalized = real / np.linalg.norm(mid,axis=-1)
    error = 2*abs(np.arccos(np.minimum(real,1.))-np.arccos(np.minimum(normalized,1.)))
    splits = np.maximum(1, np.ceil(np.sqrt(error/1e-6)).astype(int))
    splits[np.diff(keys[:,0]) < 1e-5] = 1
    # Only the interior knots. The native poses and hold keys stay untouched.
    idx = np.repeat(np.arange(len(splits)),splits-1)
    k = np.arange(len(idx)) - np.cumsum(splits-1)[idx] + splits[idx]
    u = k/splits[idx]
    tc = keys[idx,0]+u*(keys[idx+1,0]-keys[idx,0])
    return tc, slerp(a[idx],b[idx],u[:,None])


def resample(data, sec):
    times = data["time"]
    check(np.min(sec) >= times[0] and np.max(sec) <= times[-1], "Cache extrapolation forbidden")
    i = np.clip(np.searchsorted(times, sec, side="right")-1, 0, len(times)-2)
    u = ((sec-times[i])/(times[i+1]-times[i]))[:, None, None]
    result = {}
    for k in ("asset_pos", "spin", "wheel_steer", "compression"):
        x = data[k]
        result[k] = x[i] + u*(x[i+1]-x[i])
    q = data["quat"]
    result["quat"] = slerp(q[i], q[i+1], u)
    return result


def physics(path, manifest):
    names = ("time car wheel body_offset wheelbase radius width pos asset_pos front_pos quat "
             "compression spin wheel_speed wheel_steer").split()
    with np.load(path, allow_pickle=False) as src:
        d = {k: src[k] for k in names}
    numbers = [manifest[a]["number"] for a in IDS]
    check(d["car"].tolist() == numbers and tuple(d["wheel"]) == CORNERS,
          "PhysX car or wheel IDs do not match the manifest")
    t = d["time"]
    check(t.ndim == 1 and len(t) > 1 and np.isfinite(t).all() and (np.diff(t) > 0).all(),
          "Invalid physics clock")
    hz = round(1/np.median(np.diff(t)))
    check(hz >= 120 and np.max(abs(np.diff(t)-1/hz)) < 1e-7, "Expected fixed 120 Hz or finer")
    for k, width in (("pos",3), ("asset_pos",3), ("front_pos",3), ("quat",4),
                     ("compression",4), ("spin",4), ("wheel_speed",4), ("wheel_steer",4)):
        shape = (len(t), 4, width)
        check(d[k].shape == shape and np.isfinite(d[k]).all(), f"Invalid physics channel: {k}")
        d[k] = d[k].astype(np.float64, copy=False)
    for j, asset in enumerate(IDS):
        m = manifest[asset]
        wheels = [m["wheels"][c] for c in CORNERS]
        for key, expected in (("body_offset", m["body_offset_m"]), ("wheelbase", m["wheelbase_m"]),
                              ("radius", [w["loaded_radius_m"] for w in wheels]),
                              ("width", [w["tread_width_m"] for w in wheels])):
            check(np.shape(d[key][j]) == np.shape(expected)
                  and np.allclose(d[key][j], expected, rtol=0, atol=1e-6),
                  f"{asset}: {key} does not match the rig")
        for name, field in (("front_steer_rad", "wheel_steer"), ("compression_m", "compression")):
            lo, hi = m["limits"][name]
            check(lo <= d[field][:, j].min() and d[field][:, j].max() <= hi,
                  f"{asset}: {field} outside the declared rig envelope")

    q = d["quat"]
    norm = np.linalg.norm(q, axis=-1, keepdims=True)
    check(np.max(abs(norm-1)) < 1e-5, "Non-unit chassis quaternion")
    q /= norm
    flips = np.sum(q[1:]*q[:-1], axis=-1, keepdims=True) < 0
    q[1:] *= np.cumprod(np.where(flips, -1., 1.), axis=0)
    # Only audit this subtraction. Use the already-corrected rear-axle
    # ground origin for animation, never COM, front_pos or a second offset.
    offset_error = np.max(abs(d["pos"]-quat_rotate_vec(q,d["body_offset"])-d["asset_pos"]))
    wheelbase = d["wheelbase"][:, None]*np.array([1.,0.,0.])
    axle_error = np.max(abs(d["asset_pos"]+quat_rotate_vec(q,wheelbase)-d["front_pos"]))
    check(max(offset_error, axle_error) < 1e-5, "PhysX body offset or axle origin was applied incorrectly")
    residual = np.diff(d["spin"], axis=0) - np.diff(t)[:, None, None]*d["wheel_speed"][1:]
    check(np.max(abs(residual)) < .03, "Wheel rotation is wrapped or inconsistent with angular velocity")
    return d, dict(hz=hz, ticks=len(t), offset_residual_m=float(offset_error),
                   front_axle_residual_m=float(axle_error), max_spin_step_residual_rad=float(np.max(abs(residual))))


def linkage(paths, manifest, data):
    cache = LinkageCache(paths.links)
    check(tuple(cache.asset_id) == IDS and np.array_equal(cache.car, data["car"])
          and tuple(cache.wheel) == CORNERS and cache.corners_solved.tolist() == [True]*4,
          "Require four complete Newton rigs in PhysX car and wheel order")
    check(np.array_equal(cache.time, data["time"]), "Newton and PhysX timestamps differ")
    for j, asset in enumerate(IDS):
        rows = [manifest[asset]["wheels"][c] for c in CORNERS]
        names = [[r["name"] for r in w["links"]] for w in rows]
        lengths = [[r["length_m"] for r in w["links"]] for w in rows]
        check(cache.link_name.tolist() == names and
              np.allclose(cache.nominal_length[j], lengths, rtol=0, atol=1e-6),
              f"{asset}: wrong Newton linkage topology")
        rest = np.array([w["center_m"][2] for w in rows])
        error = cache.upright_pos[:, j, :, 2] - rest - data["compression"][:, j]
        check(np.max(abs(error)) <= .00051, f"{asset}: Newton hub travel disagrees with PhysX")
    audit = validate_linkage_cache(paths.links, physx_npz_path=paths.physics)
    check(audit["passed"], "Newton linkage audit failed; do not substitute the studio solver")
    return cache, {k:v for k,v in audit.items() if k != "solver_meta"}


def flap_times(data):
    """Infer the unresolved opening, then fit the visibly different S2 closures."""
    windows = {}
    for i, asset in enumerate(IDS):
        station, last_open, shut = DRS_CUES[asset]
        x = data["front_pos"][:, i, 0]
        crossed = np.flatnonzero(x >= station)
        check(len(crossed) > 0 and crossed[0] > 0, f"{asset}: missing DRS activation crossing")
        span = slice(crossed[0]-1, crossed[0]+1)
        begin = float(np.interp(station,x[span],data["time"][span]))
        # The S2 broadcast clock has the 110 ms cut already removed.
        windows[asset] = [begin, (last_open-162)/FPS, (shut-162)/FPS]
    return windows


def flap(window, t):
    if window is None:
        return 0.
    def smooth(u):
        f = min(1., max(0., u))
        return f*f*(3.-2.*f)
    start, closing, end = window
    return smooth((t-start)/OPEN_RAMP) * (1.-smooth((t-closing)/(end-closing)))


def load(paths, dry_only):
    for name, path in vars(paths).items():
        if path is not None and name != "out" and not (name == "spray" and dry_only) and not path.is_file():
            raise FileNotFoundError(f"Missing {name}: {path}")
    manifest = json.loads(paths.manifest.read_text(encoding="utf-8"))
    check(set(manifest) == set(IDS), "Expected precisely the four race assets")
    for asset in IDS:
        m = manifest[asset]
        check(m["number"] == int(asset.split("_")[1]) and m["meters_per_unit"] == 1
              and m["axes"] == dict(forward="+X", left="+Y", up="+Z", handedness="right")
              and tuple(m["wheel_order"]) == CORNERS and m["default_prim"] == "/Car"
              and m["tires"]["variant_set"] == "tires" and not Path(m["usd"]).is_absolute(),
              f"Incompatible asset contract: {asset}")
        if not (paths.manifest.parent / m["usd"]).is_file():
            raise FileNotFoundError(f"Missing car layer: {m['usd']}")
    clock = Clock(paths.cameras)
    data, phys_audit = physics(paths.physics, manifest)
    keys = clock.keys(data["time"])
    links, joint_audit = linkage(paths, manifest, data)
    drs = flap_times(data)
    report = dict(frames=clock.frames, frames_per_second=FPS, animated_keys_per_car=len(keys),
                  first_last_shutter_tc=keys[[0,-1],0].tolist(), race_seconds=clock.t[[0,-1]].tolist(),
                  cuts=clock.cuts, omitted_time_s={str(i):round(float(clock.t[i]-clock.t[i-1]-1/FPS),9)
                                                 for i in clock.gaps},
                  physics=phys_audit, newton=joint_audit, steering_ratio_estimate=STEERING_RATIO,
                  drs_estimate=dict(open_closeStart_closeEnd_s=drs, opening_duration_s=OPEN_RAMP,
                      x_m_lastOpenFrame_firstClosedFrame=DRS_CUES,
                      rule="Open at estimated qualifying stations, close on S2 visual cues (about +/-2 frames). "
                           "No T3 reopening. Not telemetry. Both passes use the same animation."),
                  inputs={name:paths.relative(file) for name,file in vars(paths).items()
                          if file is not None and name != "out" and not (name == "spray" and dry_only)},
                  sha256={k:digest(getattr(paths,k)) for k in ("physics","links","manifest","cameras")})
    return manifest, clock, data, keys, links, drs, report


def metadata(stage, clock):
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    stage.SetFramesPerSecond(FPS)
    stage.SetTimeCodesPerSecond(FPS)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(clock.end)


def composition_ok(stage):
    errors = stage.GetCompositionErrors()
    check(not errors, "USD composition failed: " + "; ".join(map(str,errors)))


def reference(stage, paths, dest, source, prim):
    layer = Sdf.Layer.FindOrOpen(str(source))
    check(layer and layer.GetPrimAtPath(prim), f"Missing reference root {prim} in {source}")
    check(layer.pseudoRoot.GetInfo("upAxis") == "Z" and layer.pseudoRoot.GetInfo("metersPerUnit") == 1
          and layer.timeCodesPerSecond == FPS, f"Unexpected units, up axis or clock in {source}")
    obj = UsdGeom.Xform.Define(stage, dest)
    ok = obj.GetPrim().GetReferences().AddReference(paths.relative(source), Sdf.Path(prim))
    check(ok, f"Could not reference {source} at {dest}")
    return obj


def motion_layer(file, paths, source, camera):
    manifest, clock, data, keys, links, drs, report = source
    stage = Usd.Stage.CreateNew(str(file))
    metadata(stage, clock)
    world = UsdGeom.Xform.Define(stage, "/World").GetPrim()
    stage.SetDefaultPrim(world)
    UsdGeom.Xform.Define(stage, "/World/Cars")
    camera.write(stage, paths.cameras)
    for k, sha in report["sha256"].items():
        world.SetCustomDataByKey("bh:"+k+"SHA256", sha)
    world.SetDocumentation("One PhysX trajectory and Newton suspension cache for both passes. "
                           "No wet grip prediction. Asset origins already include the COM correction.")
    # A useful, aligned default pose for editors that open at Usd.TimeCode.Default().
    sec = np.r_[clock.t[0], keys[:,1]]
    samples = resample(data, sec)
    nearest = np.searchsorted(data["time"], sec)
    for j, asset in enumerate(IDS):
        m = manifest[asset]
        root = car_path(asset)
        car = reference(stage, paths, root, paths.manifest.parent/m["usd"], m["default_prim"])
        check(not car.GetOrderedXformOps(), f"{asset}: unexpected asset-root transform")
        translate = car.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
        orient = car.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
        rig = CarRig(stage, root, asset)
        check(rig.info["wheels"] == m["wheels"], f"{asset}: rig and input manifest differ")
        lo, hi = m["limits"]["cockpit_rad"]
        for i, seconds in enumerate(sec):
            tc = Usd.TimeCode.Default() if i == 0 else float(keys[i-1,0])
            translate.Set(Gf.Vec3d(*samples["asset_pos"][i,j].tolist()), tc)
            x, y, z, w = samples["quat"][i,j].tolist()
            orient.Set(Gf.Quatd(w,x,y,z), tc)
            row = int(nearest[i])
            solved = (links.frame(row, car=asset) if data["time"][row] == seconds
                      else links.sample(float(seconds), car=asset))
            steer = samples["wheel_steer"][i,j]
            cockpit = min(hi, max(lo, STEERING_RATIO*float(steer[:2].mean())))
            # Newton owns all upright/rod transforms. Do not additionally
            # apply wheel_quat, which contains steer and spin already.
            rig.drive(tc, samples["spin"][i,j], steer, samples["compression"][i,j],
                      cockpit=cockpit, drs=flap(drs.get(asset), seconds), links=solved)
        extra, qs = refine_orientation(keys, samples["quat"][1:,j])
        for timecode, quat in zip(extra.tolist(),qs):
            x,y,z,w = quat.tolist()
            orient.Set(Gf.Quatd(w,x,y,z), timecode)
        print(f"Keyed {root}: {len(keys)} motion samples + default, "
              f"{len(extra)} additional orientation samples", flush=True)
    reference(stage, paths, TRACK, paths.track, TRACK)
    if paths.traffic is not None:
        reference(stage, paths, TRAFFIC, paths.traffic, TRAFFIC)
    composition_ok(stage)
    stage.GetRootLayer().Save()


def shot_root(file, paths, motion, weather, clock):
    stage = Usd.Stage.CreateNew(str(file))
    metadata(stage, clock)
    stage.GetRootLayer().subLayerPaths = [paths.relative(motion)]
    stage.SetDefaultPrim(stage.GetPrimAtPath("/World"))
    for asset in IDS:
        CarRig(stage, car_path(asset), asset).tires(weather)
    for path in ((TRACK,TRAFFIC) if paths.traffic is not None else (TRACK,)):
        variant = stage.GetPrimAtPath(path).GetVariantSet("weather")
        check(weather in variant.GetVariantNames() and variant.SetVariantSelection(weather),
              f"Missing {path} weather variant {weather}")
    if weather == "wet":
        reference(stage, paths, SPRAY, paths.spray, SPRAY)
    elif paths.incidents is not None:
        reference(stage, paths, INCIDENTS, paths.incidents, INCIDENTS)
    composition_ok(stage)
    stage.GetRootLayer().Save()


def check_ref(layer, dest, path, prim):
    spec = layer.GetPrimAtPath(dest)
    check(spec and tuple(spec.referenceList.GetAddedOrExplicitItems()) == (Sdf.Reference(path, prim),),
          f"Expected a relative reference to {path}<{prim}> at {dest}")


def verify_spray(stage, paths, clock):
    check_ref(stage.GetRootLayer(), SPRAY, paths.relative(paths.spray), SPRAY)
    check(not UsdGeom.Xform.Get(stage, SPRAY).GetOrderedXformOps(), "Spray must stay in world space")
    times = set(range(clock.frames))
    for i in clock.gaps:
        times.update((i-.500001, i-.5))
    info = {}
    for label in ("Fan", "Mist"):
        mesh = UsdGeom.Mesh.Get(stage, SPRAY+"/"+label)
        check(mesh, f"Missing Warp {label} mesh")
        points = mesh.GetPointsAttr()
        samples = points.GetTimeSamples()
        check(times <= set(samples), f"Incomplete Warp {label} animation or missing gap guards")
        size = None
        for tc in (0, clock.end//2, clock.end):
            p = np.asarray(points.Get(tc))
            if size is None:
                size = len(p)
            check(size and p.shape == (size,3) and np.isfinite(p).all(),
                  f"Invalid Warp {label} mesh at {tc}")
        mat = UsdShade.MaterialBindingAPI(mesh.GetPrim()).ComputeBoundMaterial()[0]
        shader = mat.ComputeSurfaceSource()[0] if mat else None
        check(shader and not shader.GetInput("emissiveColor"),
              f"Require non-emissive production {label} from setup/warpfx/film.py")
        if label == "Mist":
            opacity = shader.GetInput("opacity")
            if opacity and opacity.HasConnectedSource():
                coverage = UsdShade.Shader.Get(stage, SPRAY+"/Looks/Mist/Coverage")
                tex = coverage.GetInput("file").Get() if coverage else None
                check(tex and tex.path.startswith("./") and tex.resolvedPath,
                      "Missing or non-relative Warp mist texture")
                info["mist_texture"] = tex.path
            else:
                check(opacity and opacity.Get() is not None and 0. < opacity.Get() < 1.,
                      "Missing mist coverage or grain opacity")
                info["mist_texture"] = None  # explicitly authored grain variant
        info[label] = dict(samples=len(samples), vertices=size)
    return info


def xyzw(value):
    return (*value.GetImaginary(), value.GetReal())


def quaternion_error(actual, expected):
    """Orientation difference as a sign-independent unit quaternion chord."""
    # Gf uses a near-angle linear branch. The raw interpolant can have a
    # tiny length deficit; also audit the effective transform separately.
    def normalized(q):
        norm = np.linalg.norm(q, axis=-1, keepdims=True)
        check(np.max(abs(norm-1.)) < 1.e-4, "Non-unit animated orientation")
        return q / norm
    actual, expected = normalized(actual), normalized(expected)
    return np.minimum(np.linalg.norm(actual-expected, axis=-1),
                      np.linalg.norm(actual+expected, axis=-1))


def verify_rigs(stage, paths, layer, weather, source):
    manifest, clock, data, keys, links, drs, _ = source
    tc, sec = clock.probes.T
    times = tc.tolist()
    native = keys[:,0].tolist()
    expected = resample(data, sec)
    errors = dict(translation_m=0., quaternion_chord=0., spin_rad=0.,
                  linkage_m=0., linkage_quaternion_chord=0.)
    axle_error = 0.
    additional = {}
    # Check a sub-shutter in each shot and both sides of every edit on all
    # 96 rods and 16 upright assemblies. The chassis and spins are checked
    # at five times per picture in addition to the hold keys.
    audit = [tuple(clock.probes[((a+b)//2)*5+1]) for a,b in clock.shots] + clock.guards
    for j, asset in enumerate(IDS):
        m = manifest[asset]
        path = car_path(asset)
        check_ref(layer, path, paths.relative(paths.manifest.parent/m["usd"]), m["default_prim"])
        car = UsdGeom.Xform.Get(stage, path)
        rig = CarRig(stage, path, asset)
        check(car and not car.GetResetXformStack()
              and rig.root.GetVariantSet("tires").GetVariantSelection() == weather
              and list(rig.root.GetAttribute("rig:bodyOffset").Get()) == m["body_offset_m"],
              f"Incorrect {asset} composition in {weather}")
        ops = car.GetOrderedXformOps()
        check([op.GetOpType() for op in ops] == [UsdGeom.XformOp.TypeTranslate, UsdGeom.XformOp.TypeOrient]
              and all(op.GetPrecision()==UsdGeom.XformOp.PrecisionDouble for op in ops)
              and ops[0].GetAttr().GetTimeSamples()==native
              and set(native) <= set(ops[1].GetAttr().GetTimeSamples()),
              f"{asset}: wrong chassis transform order, precision or sample times")
        position, rotation = (op.GetAttr() for op in ops)
        additional[asset] = rotation.GetNumTimeSamples()-len(native)
        actual = np.array([tuple(position.Get(t)) for t in times])
        q = np.array([xyzw(rotation.Get(t)) for t in times])
        errors["translation_m"] = max(errors["translation_m"],
                                      float(np.max(abs(actual-expected["asset_pos"][:,j]))))
        errors["quaternion_chord"] = max(errors["quaternion_chord"],
                                         float(quaternion_error(q,expected["quat"][:,j]).max()))
        axle = Gf.Vec3d(m["wheelbase_m"],0,0)
        front = np.array([tuple(car.GetLocalTransformation(Usd.TimeCode(t)).Transform(axle))
                          for t in times])
        target = expected["asset_pos"][:,j]+quat_rotate_vec(expected["quat"][:,j],tuple(axle))
        axle_error = max(axle_error,float(np.linalg.norm(front-target,axis=-1).max()))
        for k, (upright, spin, rods, lines) in enumerate(rig.wheels):
            w = m["wheels"][CORNERS[k]]
            check(stage.GetPrimAtPath(path+"/"+w["tire"]), f"Missing tire under {path}/{CORNERS[k]}")
            check(spin.GetTypeName() == Sdf.ValueTypeNames.Double and spin.GetTimeSamples() == native,
                  f"{asset}/{CORNERS[k]}: missing unwrapped double wheel samples")
            angles = np.deg2rad([spin.Get(t) for t in times])
            errors["spin_rad"] = max(errors["spin_rad"],
                                     float(np.max(abs(angles-expected["spin"][:,j,k]))))
            attrs = [*upright, *(a for pair in rods for a in pair), *(line[0] for line in lines)]
            check(all(a.GetNumTimeSamples() == len(keys) for a in attrs),
                  f"{asset}/{CORNERS[k]}: incomplete suspension or service animation")
        check(all(attr.GetNumTimeSamples() == len(keys)
                  for attr in (rig.flap, rig.jack[0], *rig.column, *(s[0] for s in rig.sleeves))),
              f"{asset}: incomplete steering or flap animation")
        for timecode, seconds in audit:
            solved = links.sample(float(seconds), car=asset)
            for k, (upright, _, rods, _) in enumerate(rig.wheels):
                poses = [upright, *rods]
                xyz = np.array([tuple(p.Get(float(timecode))) for p, _ in poses])
                rot = np.array([xyzw(q.Get(float(timecode))) for _, q in poses])
                local = np.vstack([solved["upright_pos"][k], solved["in_m"][k]])
                quat = np.vstack([solved["upright_quat"][k], solved["quat"][k]])
                errors["linkage_m"] = max(errors["linkage_m"], float(np.max(abs(xyz-local))))
                errors["linkage_quaternion_chord"] = max(errors["linkage_quaternion_chord"],
                                                         float(quaternion_error(rot,quat).max()))
        full = np.rad2deg(m["drs"]["range_rad"][1])
        angles = [rig.flap.Get(t) for t in native]
        predicted = [full*flap(drs[asset],s) for s in keys[:,1]]
        check(np.allclose(angles, predicted, rtol=0., atol=1e-6), f"{asset}: wrong DRS motion")
    check(max(errors.values()) < 2e-6, f"USD motion and source caches disagree: {errors}")
    check(axle_error < 1e-5, f"Transformed front axle drifted {axle_error:.6g} m from SLERP")
    return dict(max_abs_error=errors, chassis_and_spin_probes_per_car=len(times),
                linkage_probes_per_car=len(audit), max_axle_drift_m=axle_error,
                extra_orientation_keys=additional)


def verify(file, paths, motion, weather, source, camera):
    clock, report = source[1], source[-1]
    stage = Usd.Stage.Open(str(file))
    check(stage, f"Could not reopen {file}")
    composition_ok(stage)
    root = stage.GetRootLayer()
    check(list(root.subLayerPaths) == [paths.relative(motion)], "Wrong or non-relative shared motion layer")
    layer = Sdf.Layer.FindOrOpen(str(motion))
    check(layer and not layer.subLayerPaths, "Unexpected additional animation layer")
    world = stage.GetDefaultPrim()
    check(world and world.GetPath() == Sdf.Path("/World") and stage.GetTimeCodesPerSecond() == FPS
          and stage.GetFramesPerSecond() == FPS and stage.GetStartTimeCode() == 0
          and stage.GetEndTimeCode() == clock.end and UsdGeom.GetStageMetersPerUnit(stage) == 1.
          and UsdGeom.GetStageUpAxis(stage) == UsdGeom.Tokens.z,
          f"World, units or clock mismatch: {weather}")
    for k, sha in report["sha256"].items():
        check(world.GetCustomDataByKey("bh:"+k+"SHA256") == sha, f"Stale motion input: {k}")
    for path in ("/World", "/World/Cars", TRACK):
        check(not UsdGeom.Xform.Get(stage, path).GetOrderedXformOps(), "Unexpected rebase at "+path)
    camera.verify(stage, paths.cameras)
    event = stage.GetPrimAtPath(camera_layer.PATH).GetAttribute("bh:raceSeconds")
    err = max(abs(event.Get(float(tc))-s) for tc,s in clock.probes)
    check(err < 1e-8, "Composed camera and car clocks disagree")
    check_ref(layer, TRACK, paths.relative(paths.track), TRACK)
    track = stage.GetPrimAtPath(TRACK)
    check(track.GetVariantSet("weather").GetVariantSelection() == weather, "Weather selection lost")
    traffic = stage.GetPrimAtPath(TRAFFIC)
    check(bool(traffic) == (paths.traffic is not None), "Unexpected or missing optional traffic layer")
    if traffic:
        check_ref(layer, TRAFFIC, paths.relative(paths.traffic), TRAFFIC)
        check(not UsdGeom.Xform(traffic).GetOrderedXformOps()
              and traffic.GetVariantSet("weather").GetVariantSelection() == weather,
              "Traffic rebase or weather mismatch")
    mask = track.GetAttribute("sakhir:waterDepthUm")
    if mask:
        water = mask.Get()
        check(weather == "wet" and water and water.resolvedPath, "Broken track water mask")
    check(not layer.GetPrimAtPath(SPRAY) and bool(stage.GetPrimAtPath(SPRAY)) == (weather == "wet"),
          "Spray must be referenced only in wet.usda")
    spray = verify_spray(stage, paths, clock) if weather == "wet" else None
    incidents = stage.GetPrimAtPath(INCIDENTS)
    check(not layer.GetPrimAtPath(INCIDENTS)
          and bool(incidents) == (weather == "dry" and paths.incidents is not None),
          "Dry incidents must be referenced only in dry.usda")
    if incidents:
        check_ref(root, INCIDENTS, paths.relative(paths.incidents), INCIDENTS)
        check(not UsdGeom.Xform(incidents).GetOrderedXformOps(), "Unexpected incident rebase")
    rigs = verify_rigs(stage, paths, layer, weather, source)
    return dict(camera_clock_error_s=float(err), spray=spray, **rigs)


def compose(paths, dry_only=False, verify_only=False, camera=camera_layer):
    if not __debug__:
        raise RuntimeError("Use Python without -O: the camera verifier requires assertions")
    source = load(paths, dry_only)
    report = source[-1]
    modes = ("dry",) if dry_only else ("dry","wet")
    final = paths.out/"motion.usdc"
    if verify_only:
        report["roots"] = {mode:verify(paths.out/(mode+".usda"), paths, final, mode, source, camera)
                           for mode in modes}
        return report

    # Build next to the destinations, so reference anchoring is identical.
    # Keep the last good output untouched through a failed dependency/QA pass.
    paths.out.mkdir(parents=True, exist_ok=True)
    prefix = ".compose-"+uuid4().hex+"-"
    motion = paths.out/(prefix+final.name)
    roots = {mode:paths.out/(prefix+mode+".usda") for mode in modes}
    summary = paths.out/(prefix+"composition.json")
    try:
        motion_layer(motion, paths, source, camera)
        report["roots"] = {}
        for mode, file in roots.items():
            shot_root(file, paths, motion, mode, source[1])
            report["roots"][mode] = verify(file, paths, motion, mode, source, camera)
            layer = Sdf.Layer.FindOrOpen(str(file))
            layer.subLayerPaths = [paths.relative(final)]
            layer.Save()
            del layer
        report["motion_bytes"] = motion.stat().st_size
        summary.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n", encoding="utf-8")
        os.replace(motion, final)
        for mode, file in roots.items():
            os.replace(file, paths.out/(mode+".usda"))
        os.replace(summary, paths.out/"composition.json")
    finally:
        for path in (motion, *roots.values(), summary):
            path.unlink(missing_ok=True)
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--fixtures", action="store_true", help="Run local unit + USD fixture tests only")
    p.add_argument("--dry-only", action="store_true", help="Do not require or author wet spray")
    p.add_argument("--verify-only", action="store_true", help="Reopen existing outputs; no writes")
    for k, path in vars(Paths()).items():
        help_text = {"traffic":"Optional /World/Traffic USD file",
                     "incidents":"Optional dry-only /World/Incidents USD file"}.get(k,"Default: "+str(path))
        p.add_argument("--"+k, type=Path, default=path, help=help_text)
    args = p.parse_args()
    paths = Paths(**{k:getattr(args,k).absolute() for k in vars(Paths()) if getattr(args,k) is not None})
    if args.fixtures:
        if args.verify_only or args.dry_only or paths != Paths():
            p.error("--fixtures is a standalone test, not a production data source")
        import unittest
        import test_compose
        tests = unittest.defaultTestLoader.loadTestsFromModule(test_compose)
        return 0 if unittest.TextTestRunner(verbosity=2).run(tests).wasSuccessful() else 1
    report = compose(paths, args.dry_only, args.verify_only)
    print(json.dumps(report, indent=2, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
