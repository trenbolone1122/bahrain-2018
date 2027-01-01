"""Validate a dry OVPhysX cache and simulate its wet-only effect in Warp.

Run from the project root. The subsequent mesh.py command needs OpenUSD but
not Warp. Neither command changes car paths, hub positions or tyres.
"""

import argparse
import importlib.util
import json
from pathlib import Path

import numpy as np

from contact import (FPS, assess, frame_clock, load_cache, probe_centres,
                     road_data, stats, unit)

INTEGRATION_HZ = 240
DEMO_BURST = (1.72, 3.50)
EVENTS = {-1: "unloaded", -2: "dry", -3: "missed_road", -4: "detached",
          -5: "slow", -6: "rate_rejection", 0: "fan", 1: "mist"}


def write_report(file, record):
    file.write_text(json.dumps(record, indent=2, allow_nan=False) + "\n")
    print(file.name, record["status"], record["device"], flush=True)


def water_function(path):
    spec = importlib.util.spec_from_file_location("bahrain_wet_surface", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.depth_mm


def patch_samples(d, slots, seed, depth_mm):
    """Feed the exact renderer mask at every sub-tick, sub-tread launch XY.

    Stratified times avoid frame-spaced emission. The CPU only pre-samples
    the common NumPy water field; Warp ray-tests and emits on the device.
    """
    t = d["time"]
    width = d["width"].ravel()
    wheels = len(width)
    count = (len(t)-1)*wheels*slots
    rid = np.arange(count, dtype=np.int32)
    source = rid // slots
    w = source % wheels
    rng = np.random.Generator(np.random.PCG64(seed))
    noise = rng.random((count, 3), dtype=np.float32)
    u = ((rid % slots + noise[:, 0]) / slots).astype(np.float32)

    def mix(field):
        a = field.reshape(-1, 3).astype(np.float32)
        return a[source]*(1-u[:, None]) + a[source+wheels]*u[:, None]

    # Sample inside the trailing half of the contact patch, not from a
    # one-tick-old groundHitPosition. Width is the cache's actual tread width.
    hub = mix(d["wheel_pos"])
    across = (noise[:, 1]-.5) * .96 * width[w]
    behind = .048 + .039*noise[:, 2]
    xy = (hub[:, :2] + unit(mix(d["axis"]))[:, :2]*across[:, None]
          - unit(mix(d["forward"]))[:, :2]*behind[:, None]).astype(np.float32)
    if depth_mm is None:
        k = source // wheels
        sec = t[k] + u*(t[k+1] - t[k])
        depth = np.where((sec >= DEMO_BURST[0]) & (sec < DEMO_BURST[1]), .71, 0.)
    else:
        depth = np.broadcast_to(depth_mm(xy[:, 0], xy[:, 1]), (count,))
    if not np.isfinite(depth).all() or np.min(depth) < 0:
        raise ValueError("Nonphysical depth mask")
    return np.ascontiguousarray(np.column_stack((u, xy, depth)), dtype=np.float32)


class WarpPass:
    def __init__(self, name, p, index):
        import warp as wp
        import kernels
        wp.init()
        self.wp = wp
        self.kernels = kernels
        self.device = wp.get_device(name)
        if name.startswith("cuda") and not self.device.is_cuda:
            raise RuntimeError("CUDA requested but not selected")
        self.info = dict(device=str(self.device), device_name=str(self.device.name),
                         is_cuda=bool(self.device.is_cuda), warp_version=wp.__version__,
                         triangle_count=int(len(index)))
        self.mesh = wp.Mesh(points=self.data(p, 3), indices=self.data(index, 0))

    def data(self, a, components=1):
        wp = self.wp
        if components in (3, 4):
            array = np.ascontiguousarray(a, np.float32).reshape(-1, components)
            dtype = wp.vec3 if components == 3 else wp.vec4
        else:
            array = np.ascontiguousarray(a, np.float32 if components else np.int32).ravel()
            dtype = wp.float32 if components else wp.int32
        return wp.array(array, dtype=dtype, device=self.device)

    def launch(self, kernel, n, inputs, types):
        wp = self.wp
        outputs = [wp.zeros(size, dtype=typ, device=self.device) for size, typ in types]
        wp.launch(kernel, dim=n, inputs=[self.mesh.id, *inputs], outputs=outputs, device=self.device)
        wp.synchronize_device(self.device)
        if not all(a.device == self.device for a in outputs):
            raise RuntimeError("Unexpected result device")
        return [a.numpy().copy() for a in outputs]

    def check(self, d, kind):
        wp = self.wp
        c, r = probe_centres(d)
        n = r.size
        face, point, normal, gap = self.launch(
            self.kernels.probe_road, n, [self.data(c, 3), self.data(r)],
            [(n, wp.int32), (n, wp.vec3), (n, wp.vec3), (n, wp.float32)])
        return assess(d, kind, face.reshape(r.shape), point.reshape(c.shape),
                      normal.reshape(c.shape), gap.reshape(r.shape))

    def emit(self, d, patch, slots, seed, rate):
        wp = self.wp
        n = len(patch)
        a = self.data
        args = [d["width"].size, slots, seed, float(rate), a(d["time"] - d["time"][0]),
                a(d["wheel_pos"], 3), a(d["hub_vel"], 3), a(d["forward"], 3),
                a(d["loaded"], 0), a(d["width"]), a(d["radius"]), a(patch, 4)]
        event, x, v, props = self.launch(self.kernels.emit, n, args,
                                         [(n, wp.int32), (n, wp.vec3), (n, wp.vec3), (n, wp.vec4)])
        ids = np.flatnonzero(event >= 0).astype(np.int64)
        if not len(ids):
            raise RuntimeError(f"No emissions: {event_totals(event)}")
        return event, ids, x[ids], v[ids], props[ids]

    def fly(self, times, x, v, props):
        wp = self.wp
        dt = 1./INTEGRATION_HZ
        n = len(x)
        first = np.searchsorted(times, props[:, 0], side="left").astype(np.int32)
        spacing = np.min(np.diff(times))
        if spacing <= dt:
            raise ValueError("Sampling must be slower than integration")
        lifetime = float(props[:, 1].max())
        stride = int(np.ceil(lifetime/spacing)) + 2
        steps = int(np.ceil(lifetime/dt)) + 1
        args = [dt, steps, stride, self.data(np.r_[times, np.float32(1.e9)]),
                self.data(first, 0), self.data(x, 3), self.data(v, 3), self.data(props, 4)]
        count, impact, points, velocities = self.launch(
            self.kernels.fly, n, args, [(n, wp.int32), (n, wp.float32),
                                       (n*stride, wp.vec3), (n*stride, wp.vec3)])
        if np.any(count >= stride) or np.any(count + first > len(times)):
            raise RuntimeError("Frame-sample buffer overrun")
        return first, count, impact, points.reshape(n, stride, 3), velocities.reshape(n, stride, 3)


def event_totals(event):
    return {name: int(np.count_nonzero(event == code)) for code, name in EVENTS.items()}


def pack(d, frame, sec, slots, event, ids, x, v, props, result):
    first, count, impact, pos, vel = result
    # Stable ID order per frame, no slot reuse in the physical cache.
    particle, step = np.nonzero(np.arange(pos.shape[1]) < count[:, None])
    f = first[particle] + step
    order = np.argsort(f, kind="stable")
    particle, step, f = particle[order], step[order], f[order]
    offsets = np.r_[0, np.cumsum(np.bincount(f, minlength=len(frame)))]
    age = ((sec[f]-d["time"][0]) - props[particle, 0]).astype(np.float32)
    if not len(age) or age.min() < -1.e-5:
        raise ValueError("No camera samples or invalid particle age")
    age = np.maximum(age, 0)
    life = np.where(impact > 0, impact, props[:, 1])[particle]
    if np.max(age - life) > 1.e-5:
        raise ValueError("Sample past impact or lifetime")
    kind = event[ids[particle]].astype(np.uint8)
    # Render parcels, not dinner-plate-sized physical droplets. The width here
    # represents a cluster's footprint; drag used its true diameter in metres.
    progress = np.clip(age / np.maximum(life, .001), 0, 1)
    coarse = .034 + .043*np.clip((props[particle, 2]-.00115)/.00185, 0, 1)
    mist = .075 + .185*np.sqrt(progress)
    growth = np.minimum(1., .35 + age/.022)
    fade = np.minimum(1., np.maximum(0., (life-age) / np.where(kind, .12, .042)))
    widths = (np.where(kind, mist, coarse)*growth*np.sqrt(fade)).astype(np.float32)
    emitter = ((ids//slots) % d["width"].size).astype(np.int16)
    return dict(t=sec, frame=frame, fps=np.int32(FPS), offsets=offsets,
                points=pos[particle, step], velocities=vel[particle, step],
                widths=widths, ids=ids[particle], kind=kind, age=age,
                emission_ids=ids, emitter=emitter, emission_kind=event[ids].astype(np.uint8),
                birth_s=props[:, 0].astype(np.float64)+d["time"][0], lifetime_s=props[:, 1],
                diameter_m=props[:, 2], depth_mm=props[:, 3], impact_age_s=impact,
                launch_position=x, launch_velocity=v, car=d["car"], wheel=d["wheel"])


def summarize(d, data, event, settings):
    ids = data["emission_ids"]
    start = ids // settings.slots
    valid = d["loaded"].ravel()
    hits = data["impact_age_s"] > 0
    totals = event_totals(event)
    violations = (~valid[start] | ~valid[start+d["width"].size] | (data["depth_mm"] <= 0))
    live = np.diff(data["offsets"])
    idx = np.flatnonzero(live)
    frames = data["frame"]
    checks = dict(wet_and_loaded=not violations.any(), both_populations=bool(totals["fan"] and totals["mist"]),
                  some_collisions=bool(hits.any()),
                  finite=all(np.all(np.isfinite(data[key])) for key in ("points","velocities","widths")),
                  bounded_lifetime=float(data["lifetime_s"].max()) <= .60)
    if settings.demo:
        checks["visible_at_demo_times"] = all(np.any((frames == f) & (live > 0)) for f in (100, 120))
        checks["burst_only"] = bool(np.all(live[(data["t"] < DEMO_BURST[0])
                                                 | (data["t"] > DEMO_BURST[1] + .6)] == 0))
    else:
        checks["visible_from_opening"] = bool(live.min() > 0)
        checks["pre_roll"] = bool(data["t"][0] - d["time"][0] >= data["lifetime_s"].max())
    counts = np.bincount(data["emitter"], minlength=d["width"].size).reshape(d["width"].shape)
    checks["all_wheels"] = bool(np.all(counts > 0))
    marked = [0, 100, 120, 305, 306, 1093]
    return dict(status="PASS" if all(checks.values()) else "FAIL",
                checks=checks, seed=settings.seed, integrated_hz=INTEGRATION_HZ,
                requested_parcels_per_litre=settings.rate,
                mask="demo burst" if settings.demo else settings.water.name,
                candidates=len(event), results=totals, emitted=len(ids),
                emitted_per_wheel=counts.tolist(), order=d["car"].tolist(),
                emission_violations=int(violations.sum()), ground_hits=int(hits.sum()),
                retired_by_lifetime=int((~hits).sum()),
                physical_diameter_m=stats(data["diameter_m"]),
                parcel_width_m=stats(data["widths"]), emitted_depth_mm=stats(data["depth_mm"]),
                first_live_frame=int(frames[idx[0]]), last_live_frame=int(frames[idx[-1]]),
                visible=stats(live), frames=len(frames), fps=FPS,
                sampled_at={str(f): int(n) for f, n in zip(frames, live) if int(f) in marked},
                preroll_s=float(data["t"][0] - d["time"][0]),
                skip_after_frames=frames[:-1][np.diff(data["t"]) > 1.5/FPS].tolist(),
                sampled_particles=int(live.sum()))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("cache", type=Path)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--demo", action="store_true", help="one car, flat road, 1.72-3.50 s test burst")
    ap.add_argument("--device", default="cuda:0")
    ap.add_argument("--road", type=Path, default=Path("setup/targets/road.npz"))
    ap.add_argument("--cameras", type=Path, default=Path("setup/targets/cameras.csv"))
    ap.add_argument("--water", type=Path, default=Path("replay/r01/track/water.py"))
    ap.add_argument("--seed", type=int, default=20180408)
    ap.add_argument("--rate", type=float, default=36., help="visible parcels per litre swept")
    ap.add_argument("--slots", type=int, default=16, help="candidates per tyre per simulation tick")
    ap.add_argument("--dry-only", action="store_true", help="stop after contact/slip diagnostics")
    ap.add_argument("--strict", action="store_true", help="fail the process for persistent contact flags")
    args = ap.parse_args()
    if (not np.isfinite(args.rate) or args.rate <= 0 or args.slots < 1
            or not 0 <= args.seed < 2**31):
        ap.error("rate, slots or seed outside range")
    args.out.mkdir(parents=True, exist_ok=True)
    d = load_cache(args.cache, args.demo)
    p, index, kind = road_data(args.road, d, args.demo)
    backend = WarpPass(args.device, p, index)
    report, series = backend.check(d, kind)
    report.update(backend.info, cache=args.cache.name,
                  road="flat z=0" if args.demo else args.road.name)
    np.savez_compressed(args.out/"contacts.npz", **series)
    write_report(args.out/"contacts.json", report)
    if report["persistent"]:
        print("Persistent contact flags:", report["persistent"][:10], flush=True)
        if args.strict:
            raise SystemExit(2)
    if args.dry_only:
        return
    frame, sec = frame_clock(args.cameras, d["time"], args.demo)
    patch = patch_samples(d, args.slots, args.seed, None if args.demo else water_function(args.water))
    event, ids, x, v, props = backend.emit(d, patch, args.slots, args.seed, args.rate)
    result = backend.fly((sec - d["time"][0]).astype(np.float32), x, v, props)
    data = pack(d, frame, sec, args.slots, event, ids, x, v, props, result)
    summary = summarize(d, data, event, args)
    summary.update(backend.info, cache=args.cache.name, contact_status=report["status"])
    write_report(args.out/"spray.json", summary)
    print("Emitted:", len(ids), "impacts:", summary["ground_hits"],
          "live:", summary["sampled_at"], flush=True)
    if summary["status"] != "PASS":
        raise RuntimeError(f"Spray checks failed: {summary['checks']}")
    np.savez_compressed(args.out/"droplets.npz", **data)


if __name__ == "__main__":
    main()
