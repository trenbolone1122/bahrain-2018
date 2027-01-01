"""Single-clock, wet-only CUDA spray for one disjoint displacement ledger slice.

The primary group is the exact physfit02 cache. Traffic takes its own proxy
hub vectors and *only* columns 4:14 of the same ledger. No camera, path, load,
water mask, or ground material is edited. There is no CPU simulation fallback.
"""

import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from contact import CORNERS, FPS, dot, frame_clock, load_cache, road_data, stats, unit
from spray import WarpPass, event_totals, water_function

ORDER = [44, 14, 31, 27, 10, 20, 28, 55, 9, 18, 8, 2, 35, 11]
HZ = 240
SEED = 20180408
MARKS = [0, 60, 230, 305, 306, 333, 410, 498, 526, 590, 624, 640, 650, 720, 787, 844, 985, 1093]


def require(test, why):
    if not test:
        raise ValueError(why)


def save_json(path, report):
    path.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")


def inputs(file, cache, traffic):
    group = slice(4, 14) if traffic else slice(4)
    ledger = {}
    with np.load(file, allow_pickle=False) as f:
        t = np.asarray(f["time"], np.float64)
        require(t.shape == (2719,) and np.max(np.abs(np.diff(t)-1./120.)) < 2.e-6
                and f["car"].astype(int).tolist() == ORDER
                and f["wheel"].astype(str).tolist() == CORNERS, "Wrong displacement clock or axes")
        for key in ("airborne_l", "available_l", "ridge_l", "swept_l", "depth_mm"):
            value = np.asarray(f[key], np.float64)
            require(value.shape == (2718, 14, 4) and np.isfinite(value).all()
                    and np.min(value) >= -1.e-7, "Invalid displacement "+key)
            ledger[key] = np.maximum(value[:, group], 0.)
        require(np.allclose(ledger["airborne_l"]+ledger["ridge_l"], ledger["swept_l"],
                            rtol=2.e-5, atol=2.e-7), "Water accounting mismatch")
        require(np.all(ledger["swept_l"] <= ledger["available_l"]+2.e-7),
                "Removed more than available water")
        if traffic:
            d = {"time": t, "car": f["car"][group], "wheel": f["wheel"]}
            for key in ("wheel_pos", "forward", "axis", "hub_vel", "contact"):
                d[key] = f[key][:, group].copy()
            for key in ("width", "radius"):
                d[key] = f[key][group].copy()
            # Proxy traffic already has displaced water after removal. If
            # explicit tyre dynamics are unavailable, do not invent a second
            # vehicle solve. Use measured longitudinal decel for air flow.
            speed = dot(d["hub_vel"], d["forward"])
            decel = -np.gradient(speed.mean(axis=-1), t, axis=0)
            d["brake"] = (f["brake"][:, group].copy() if "brake" in f
                          else np.clip(decel/34., 0., 1.))
            d["brake_rear"] = d["brake"]
            d["wheel_speed"] = (f["wheel_speed"][:, group].copy() if "wheel_speed" in f
                                else speed / d["radius"][None])
            d["load"] = (f["load"][:, group].copy() if "load" in f
                         else np.where(d["contact"], 1900.+.57*speed**2, 0.))
            d["loaded"] = d["contact"].astype(bool) & (d["load"] > 1.)
        else:
            d = load_cache(cache, False)
            require(np.allclose(t, d["time"], rtol=0., atol=2.e-7)
                    and d["car"].astype(int).tolist() == ORDER[:4], "Not aligned with physfit02")
            for key in ("width", "radius"):
                if key in f:
                    require(np.allclose(f[key][group], d[key], atol=5.e-5),
                            "Displacement uses different tyre "+key)
    shape = (len(d["time"]), len(d["car"]), 4)
    for key in ("wheel_pos", "forward", "axis", "hub_vel", "wheel_speed", "load", "brake"):
        want = shape[:-1] if key == "brake" else shape if key in ("load", "wheel_speed") else shape+(3,)
        require(d[key].shape == want and np.isfinite(d[key]).all(), "Invalid "+key)
    wet = ledger["airborne_l"] > 0.
    require(np.all(d["loaded"][:-1][wet] & d["loaded"][1:][wet]),
            "Airborne water on an unloaded tyre")
    require(np.all(ledger["depth_mm"][wet] > 0.), "Water over a dry interval")
    return d, ledger


def wheel_state(d):
    front = np.arange(4) < 2
    brake = np.where(front, d["brake"][..., None], d["brake_rear"][..., None])
    state = np.stack((d["loaded"], d["load"], d["wheel_speed"]*d["radius"], brake), axis=-1)
    # Derive track and wheelbase once from the selected physical axes. Keep
    # the axle pair locations distinct even where the front wheels steer.
    w = d["wheel_pos"]
    half = .5*np.median(np.linalg.norm(w[:, :, ::2]-w[:, :, 1::2], axis=-1), axis=0)
    rear = w[:, :, 2:].mean(axis=2)
    axle = np.median(np.linalg.norm(w[:, :, :2].mean(axis=2)-rear, axis=-1), axis=0)
    tyre = np.stack((d["width"], d["radius"], np.repeat(half, 2, axis=1),
                     np.where(front, axle[:, None], 0.)), axis=-1)
    return state, tyre


def patches(d, ledger, packets, seed, mask):
    """Importance sample in time, then across tread, before CUDA ray tests.

    The stratified allocation is a numerical resolution decision, not a
    multiplier on swept water. Every live stratum gets a representative.
    A packet's litres are assigned after contact tests; the per-interval sum
    remains exactly the supplied airborne volume independent of sampling.
    """
    flux = ledger["airborne_l"].ravel()
    active = (flux > 0.).astype(np.int32)
    require(packets >= active.sum() > 0, "Not enough samples for all wet intervals")
    # Spend extra quadrature samples on thin, fast-changing films, without
    # taking volume from deep puddles. Avoid a fixed-slot cap on high flux.
    weight = flux**.82
    cdf = np.cumsum(weight, dtype=np.float64)
    extra = np.rint(cdf*((packets-int(active.sum()))/cdf[-1])).astype(np.int64)
    count = active + np.diff(extra, prepend=0)
    require(count.sum() == packets and np.all((count > 0) == (flux > 0.)),
            "Unbalanced sampling allocation")
    source = np.repeat(np.arange(len(flux), dtype=np.int32), count)
    width = d["width"].astype(np.float32).ravel()
    wheels = len(width)
    first = np.cumsum(count, dtype=np.int32) - count
    noise = np.random.Generator(np.random.PCG64(seed)).random((packets, 3), dtype=np.float32)
    j = np.arange(packets, dtype=np.int32)-first[source]
    u = ((j + noise[:, 0])/count[source]).astype(np.float32)
    across = (.97*width[source % wheels])*(noise[:, 1]-.5)
    behind = .042 + .046*noise[:, 2]
    # Keep one centre ray at the ledger's known contact. This prevents
    # thin edge strata over a kerb or the beginning of the road query mesh
    # from losing the entire interval when all outer rays miss.
    across[j == 0] = 0.
    behind[j == 0] = 0.

    def mix(field):
        a = d[field].astype(np.float32).reshape(-1, 3)
        return a[source]*(1.-u[:, None])+a[source+wheels]*u[:, None]

    # The same unshifted water.py depth field as the track, now normalised
    # by the incoming dynamic film after vehicles ahead cleared their paths.
    xy = (mix("wheel_pos")[:, :2] + unit(mix("axis"))[:, :2]*across[:, None]
          - unit(mix("forward"))[:, :2]*behind[:, None])
    depth = mask(xy[:, 0], xy[:, 1])
    require(np.isfinite(depth).all() and np.all(depth >= 0.), "Invalid depth mask")
    mean = np.bincount(source, weights=depth, minlength=len(count)) / np.maximum(1, count)
    gain = ledger["depth_mm"].ravel()/np.maximum(1.e-12, mean)
    p = np.column_stack((u, xy, depth*gain[source])).astype(np.float32)
    return source, p


def distribute(ledger, source, depth):
    flux = ledger["airborne_l"].ravel()
    total = np.bincount(source, depth.astype(float), minlength=len(flux))
    missed = (flux > 0.) & (total <= 0.)
    packet = (depth*(flux/np.maximum(1.e-12, total))[source]).astype(np.float32)
    actual = np.bincount(source, packet.astype(float), minlength=len(flux))
    require(np.all(packet > 0.) and np.allclose(actual[~missed], flux[~missed],
                                                 rtol=1.e-6, atol=1.e-8), "Water budget drift")
    return packet, dict(airborne_l=float(flux.sum()), represented_l=float(actual.sum()),
                        unrepresented_l=float(flux[missed].sum()),
                        missed_intervals=int(missed.sum()), intervals=int((flux > 0.).sum()),
                        max_abs_error_l=float(np.max(np.abs(actual-flux))))


class WakePass(WarpPass):
    def __init__(self, points, faces, d, seed):
        super().__init__("cuda:0", points, faces)
        import wake_kernels
        self.wake = wake_kernels
        wp = self.wp
        require(self.device.is_cuda and str(self.device) == "cuda:0" and wp.__version__ == "1.19.0",
                "Expected CUDA device 0 under Warp 1.19.0")
        a = self.data
        state, tyre = wheel_state(d)
        self.shared = [int(d["width"].size), seed, a(d["time"]-d["time"][0]),
                       a(d["wheel_pos"], 3), a(d["hub_vel"], 3), a(d["forward"], 3),
                       a(state, 4), a(tyre, 4)]

    def emit_wake(self, source, patch):
        wp = self.wp
        args = [*self.shared, self.data(source, 0), self.data(patch, 4)]
        fields = [wp.int32, wp.vec3, wp.vec3, wp.vec4, wp.vec3, wp.vec3, wp.vec4, wp.vec4]
        results = self.launch(self.wake.eject, len(patch), args, [(len(patch), k) for k in fields])
        return results

    def integrate(self, sec, release):
        wp = self.wp
        x, v, props, axis, normal, flow, eddy = release
        n = len(x)
        dt = 1./HZ
        times = np.asarray(sec, np.float32)
        first = np.searchsorted(times, props[:, 0], side="left").astype(np.int32)
        lifetime = float(props[:, 1].max())
        require(lifetime < .65 and np.min(np.diff(times)) > dt, "Bad integration horizon")
        stride = int(np.ceil(lifetime/np.min(np.diff(times))))+2
        steps = int(np.ceil(lifetime/dt))+1
        a = self.data
        args = [dt, steps, stride, a(np.r_[times, np.float32(1.e9)]), a(first, 0),
                a(x, 3), a(v, 3), a(props, 4), a(axis, 3), a(normal, 3), a(flow, 4), a(eddy, 4)]
        outputs = [(n, wp.int32), (n, wp.float32), (n*stride, wp.vec3), (n*stride, wp.vec3)]
        count, impact, pos, vel = self.launch(self.wake.advect, n, args, outputs)
        require(np.all(count < stride) and np.all(count+first <= len(times)),
                "Frame sample buffer overrun")
        return first, count, impact, pos.reshape(n, stride, 3), vel.reshape(n, stride, 3)

    def probe(self, sec, source, patch):
        # Representative subset of real wet intervals plus a dry bypass.
        # The seed and the entire integration are rerun for determinism only
        # on this small fixture, never on the full fleet.
        i = np.linspace(0, len(source)-1, 2048, dtype=int)
        test = patch[i].copy()
        test[:32, 3] = 0.

        def once():
            event, *born = self.emit_wake(source[i], test)
            use = event >= 0
            require(np.all(event[:32] == -2) and use.sum() > 1450
                    and np.any(event == 0) and np.any(event == 1), "CUDA wet/dry fixture failed")
            batch = [data[use] for data in born]
            result = self.integrate(sec, batch)
            return (event, *result)

        first = once()
        other = once()
        require(all(np.array_equal(a, b) and np.isfinite(a).all() for a, b in zip(first, other))
                and int(first[2].sum()) > 5000, "Failed deterministic CUDA flight sample")
        return dict(status="PASS", rays=len(i), dry_bypasses=32, repeat_bitwise=True,
                    admitted=int((first[0] >= 0).sum()), samples=int(first[2].sum()),
                    impacts=int(np.count_nonzero(first[3])), **self.info)


def pack(d, frame, sec, source, wet, packet, release, result):
    """Transfer only active samples to the cache. No frame-spaced emission."""
    x, v, props, axis, normal, flow, eddy = release
    first, count, impact, p, velocity = result
    n = len(frame)
    order = np.argsort(first, kind="stable").astype(np.int32)
    starts = np.r_[0, np.cumsum(np.bincount(first, minlength=n+1))]
    ends = np.bincount(first+count, minlength=n+1)
    live = starts[1:n+1]-np.cumsum(ends[:n])
    offsets = np.r_[0, np.cumsum(live)]
    require(int(offsets[-1]) == int(count.sum()) and np.all(live > 0), "Lost motion data")
    total = int(offsets[-1])
    points = np.empty((total, 3), np.float32)
    vel = np.empty_like(points)
    ids = np.empty(total, np.int32)
    age = np.empty(total, np.float32)
    duration = np.where(impact > 0., impact, props[:, 1])
    for i in range(n):
        active = order[starts[max(0, i-p.shape[1]+1)]:starts[i+1]]
        a = active[first[active]+count[active] > i]
        step = i-first[a]
        sl = slice(offsets[i], offsets[i+1])
        points[sl] = p[a, step]
        vel[sl] = velocity[a, step]
        ids[sl] = a
        elapsed = sec[i]-d["time"][0]-props[a, 0].astype(np.float64)
        require(elapsed.min() >= -1.e-5 and np.max(elapsed-duration[a]) < 1.e-5,
                f"Sample outside physical lifetime at frame {i}")
        age[sl] = np.maximum(elapsed, 0.)
    return dict(t=sec, frame=frame, fps=np.int32(FPS), offsets=offsets,
                points=points, velocities=vel, ids=ids, kind=wet[ids], age=age,
                emission_ids=np.arange(len(source), dtype=np.int32),
                source_interval=source//d["width"].size,
                emitter=(source % d["width"].size).astype(np.int16), emission_kind=wet,
                birth_s=props[:, 0].astype(np.float64)+d["time"][0], lifetime_s=props[:, 1],
                diameter_m=props[:, 2], depth_mm=props[:, 3], impact_age_s=impact,
                launch_position=x, launch_velocity=v, axis=axis, normal=normal, flow=flow, eddy=eddy,
                first=first, count=count, packet_l=packet, car=d["car"], wheel=d["wheel"])


def summary(d, data, ledger, event, budget, traffic):
    n = len(data["frame"])
    lives = np.diff(data["offsets"])
    impacts = data["impact_age_s"] > 0.
    counts = np.bincount(data["emitter"], minlength=d["width"].size).reshape(d["width"].shape)
    checks = dict(water_budget=budget["missed_intervals"] == 0,
                  wet_patches=bool(np.all(data["depth_mm"] > 0.)),
                  complete_clock=bool(n == 1094 and np.array_equal(data["frame"], np.arange(1094))),
                  both_phases=bool(np.any(event == 0) and np.any(event == 1)),
                  all_wheels=bool(np.all(counts > 0)), finite=bool(np.isfinite(data["points"]).all()
                              and np.isfinite(data["velocities"]).all()),
                  pre_roll=bool(data["t"][0]-d["time"][0] >= data["lifetime_s"].max()),
                  all_frames_live=bool(lives.min() > 0), road_impacts=bool(np.any(impacts)))
    weights = data["packet_l"]
    budget.update(fan_l=float(weights[data["emission_kind"] == 0].sum(dtype=float)),
                  mist_l=float(weights[data["emission_kind"] == 1].sum(dtype=float)),
                  available_l=float(ledger["available_l"].sum()),
                  swept_l=float(ledger["swept_l"].sum()), ridge_l=float(ledger["ridge_l"].sum()),
                  airborne_l_per_wheel=ledger["airborne_l"].sum(axis=0).tolist())
    return dict(status="PASS" if all(checks.values()) else "FAIL", checks=checks, traffic=traffic,
                water=budget, frames=n, fps=FPS, integrated_hz=HZ, order=d["car"].tolist(),
                emitted=len(weights), sampled_particles=int(lives.sum()),
                emitted_per_wheel=counts.tolist(), results=event_totals(event),
                ground_hits=int(impacts.sum()), live=stats(lives),
                packet_l=stats(weights), physical_diameter_m=stats(data["diameter_m"]),
                skip_after_frames=data["frame"][:-1][np.diff(data["t"]) > 1.5/FPS].tolist(),
                preroll_s=float(data["t"][0]-d["time"][0]), sample=profiles(data))


def profiles(data):
    """Per-car local rear-axle section, not an image-quality measurement."""
    records = {}
    car_idx = data["emitter"]//4
    for f in MARKS:
        sl = slice(data["offsets"][f], data["offsets"][f+1])
        i = data["ids"][sl]
        flow = data["flow"][i]
        age = data["age"][sl]
        delta = data["points"][sl]-data["launch_position"][i]
        normal = data["normal"][i]
        axis = data["axis"][i]
        lateral = flow[:, 1]+dot(delta, np.cross(normal, axis))
        height = dot(delta, normal)
        behind = flow[:, 0]*age-dot(delta, axis)-flow[:, 2]
        cars = records[str(f)] = {}
        for j, num in enumerate(data["car"]):
            sel = (car_idx[i] == j) & (behind > 0.)
            if sel.sum() < 8:
                continue
            lo, hi = np.percentile(lateral[sel], [2, 98])
            cars[str(num)] = dict(packets=int(sel.sum()),
                                  speed_mps=round(float(np.median(flow[sel, 0])), 3),
                                  width96_m=round(float(hi-lo), 3),
                                  height98_m=round(float(np.percentile(height[sel], 98)), 3),
                                  aft98_m=round(float(np.percentile(behind[sel], 98)), 3),
                                  center_fraction=round(float(np.mean(abs(lateral[sel]) < .55)), 4))
    return records


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--cache", type=Path, default=Path("/work/jobs/physfit02/race.npz"))
    ap.add_argument("--film", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--traffic", action="store_true")
    ap.add_argument("--packets", type=int, default=2450000)
    ap.add_argument("--road", type=Path, default=Path("setup/targets/road.npz"))
    ap.add_argument("--cameras", type=Path, default=Path("setup/targets/cameras.csv"))
    ap.add_argument("--water", type=Path, default=Path("replay/r01/track/water.py"))
    args = ap.parse_args()
    require(125000 <= args.packets <= 3500000, "Out-of-range CUDA allocation")
    out = args.out
    out.mkdir(parents=True, exist_ok=True)
    require(not any((out/k).exists() for k in ("spray.json", "droplets.npz", "wake_probe.json")),
            "Use a fresh output directory")
    seed = SEED + (7919 if args.traffic else 0)
    start = time.monotonic()
    d, ledger = inputs(args.film, args.cache, args.traffic)
    frame, sec = frame_clock(args.cameras, d["time"], False)
    times = sec-d["time"][0]
    points, indices, kind = road_data(args.road, d, False)
    device = WakePass(points, indices, d, seed)
    print("DEVICE", device.info, flush=True)
    # Traffic's source was contact-tested separately; do not apply the four
    # PhysX cars' free-roll audit to kinematic background proxy wheels.
    if not args.traffic:
        contact, _ = device.check(d, kind)
        contact.update(device.info)
        save_json(out/"contacts.json", contact)
        require(contact["status"] == "PASS" and not contact["persistent"]
                and contact["ray_count"] == contact["ray_hits"] == 130512, "Contact gate failed")
    source, patch = patches(d, ledger, args.packets, seed, water_function(args.water))
    probe = device.probe(times, source, patch)
    save_json(out/"wake_probe.json", probe)
    print("PROBE", probe, flush=True)
    event, *released = device.emit_wake(source, patch)
    good = event >= 0
    release = [a[good] for a in released]
    del released
    src = source[good]
    packet, budget = distribute(ledger, src, release[2][:, 3])
    print("EJECT", event_totals(event), budget, flush=True)
    require(budget["missed_intervals"] == 0, "Contact rejected an entire wet interval")
    result = device.integrate(times, release)
    print("INTEGRATED", len(packet), "emissions", int(result[1].sum()), "samples", flush=True)
    data = pack(d, frame, sec, src, event[good].astype(np.uint8), packet, release, result)
    del result
    report = summary(d, data, ledger, event, budget, args.traffic)
    report.update(device.info, seed=seed, film=args.film.name, seconds=round(time.monotonic()-start, 3))
    save_json(out/"spray.json", report)
    require(report["status"] == "PASS", str(report["checks"]))
    print("WAKE", report["status"], report["live"], report["sample"]["333"], flush=True)
    # Store a normal NPZ so the separate OpenUSD process can read it without
    # pickle or Warp. The launcher may stream-compress it for volume storage.
    np.savez(out/"droplets.npz", **data)


if __name__ == "__main__":
    main()
