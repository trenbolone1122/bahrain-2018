"""Bahrain cache adapter and physical contact diagnostics. No Warp or USD imports."""

import csv
from pathlib import Path

import numpy as np

FPS = 50
CORNERS = ["FL", "FR", "RL", "RR"]
LOAD_N = 1.0
TREAD_PROBES = np.array([-.40, 0., .40], dtype=np.float32)
FLOAT_M, SINK_M = .018, .024
FREE_MPS, SLIP_FRACTION, PERSIST_S = 8., .08, .075


def unit(v):
    return v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-12)


def dot(a, b):
    return np.sum(a*b, axis=-1)


def rotated_y(q):
    # World orientation xyzw. Spin is about local +Y; no second spin or steer.
    q = unit(q)
    y = np.array([0., 1., 0.])
    return y + 2*np.cross(q[..., :3], np.cross(q[..., :3], y) + q[..., 3:]*y)


def load_cache(path, demo):
    with np.load(path, allow_pickle=False) as data:
        keys = ("time car wheel radius width pos vel angvel throttle brake wheel_pos "
                "wheel_quat wheel_speed wheel_dir contact load").split()
        d = {key: data[key] for key in keys}
        d["brake_rear"] = data["brake_rear"] if "brake_rear" in data else d["brake"]
    t = d["time"] = np.asarray(d["time"], dtype=np.float64)
    n, c = len(t), len(d["car"])
    if n < 2 or not np.isfinite(t).all() or not np.all(np.diff(t) > 0):
        raise ValueError("Need a strictly increasing, finite clock in seconds")
    if d["wheel"].astype(str).tolist() != CORNERS:
        raise ValueError("Wheel order must be FL FR RL RR")
    if (demo and c != 1) or (not demo and sorted(map(int, d["car"])) != [14, 27, 31, 44]):
        raise ValueError("Use --demo only with the single-car cache, otherwise supply all four cars")
    for key, shape in (("width radius", (c, 4)), ("pos vel angvel", (n, c, 3)),
                       ("throttle brake brake_rear", (n, c)), ("wheel_pos wheel_dir", (n, c, 4, 3)),
                       ("wheel_quat", (n, c, 4, 4)), ("wheel_speed contact load", (n, c, 4))):
        for field in key.split():
            if d[field].shape != shape or not np.isfinite(d[field]).all():
                raise ValueError(f"Need finite {field}{shape}, saw {d[field].shape}")
    if d["width"].min() <= 0 or d["radius"].min() <= 0:
        raise ValueError("Invalid tread widths or loaded radii")
    d["loaded"] = d["contact"].astype(bool) & (d["load"] > LOAD_N)
    d["arm"] = d["wheel_pos"] - d["pos"][:, :, None, :]
    # Rigid-body point velocity at the hub, not just the COM speed in a turn.
    d["hub_vel"] = d["vel"][:, :, None, :] + np.cross(d["angvel"][:, :, None, :], d["arm"])
    d["axis"] = rotated_y(d["wheel_quat"])
    fallback = unit(np.cross(d["axis"], [0., 0., 1.]))
    d["forward"] = np.where((np.linalg.norm(d["wheel_dir"], axis=-1) < .5)[..., None],
                            fallback, unit(d["wheel_dir"]))
    return d


def road_data(path, d, demo):
    if demo:
        p = d["wheel_pos"].reshape(-1, 3)
        x0, y0 = np.min(p[:, :2], axis=0) - 60.
        x1, y1 = np.max(p[:, :2], axis=0) + 60.
        return (np.array([[x0, y0, 0], [x1, y0, 0], [x1, y1, 0], [x0, y1, 0]], np.float32),
                np.array([[0, 1, 2], [2, 3, 0]], np.int32), np.zeros(2, np.uint8))
    with np.load(path, allow_pickle=False) as road:
        points = np.ascontiguousarray(road["points"], np.float32)
        index = np.ascontiguousarray(road["indices"].reshape(-1, 3), np.int32)
        kind = np.asarray(road["kind"], np.uint8).reshape(-1)
    if (points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all()
            or len(index) != len(kind) or index.min() < 0 or index.max() >= len(points)):
        raise ValueError("Invalid road.npz mesh")
    return points, index, kind


def frame_clock(path, t, demo):
    if demo:
        frame = np.arange(int(np.ceil(FPS*t[0] - 1e-6)), int(np.floor(FPS*t[-1] + 1e-6))+1)
        sec = frame.astype(np.float64) / FPS
    else:
        with Path(path).open(newline="") as f:
            rows = list(csv.DictReader(f))
        frame = np.array([int(r["frame"]) for r in rows])
        sec = np.array([float(r["time"]) for r in rows])
        if not np.array_equal(frame, np.arange(1094)):
            raise ValueError("Expected the full 0..1093 Bahrain take")
    if (len(frame) < 2 or sec[0] < t[0] - 1e-6 or sec[-1] > t[-1] + 1e-6
            or not np.isfinite(sec).all() or np.min(np.diff(sec)) <= 0):
        raise ValueError("Output clock is not increasing within the simulation cache")
    return frame.astype(np.int32), sec


def probe_centres(d):
    # A centre ray alone misses a raised kerb under the edge of the tread.
    offsets = d["width"][None, :, :, None, None] * TREAD_PROBES[None, None, None, :, None]
    p = d["wheel_pos"][..., None, :] + d["axis"][..., None, :] * offsets
    r = np.broadcast_to(d["radius"][None, :, :, None], p.shape[:-1])
    return np.ascontiguousarray(p, np.float32), np.ascontiguousarray(r, np.float32)


def runs(mask, values, t):
    """All persistent runs, including one ending on the very last cache sample."""
    edges = np.flatnonzero(np.diff(np.r_[False, mask, False].astype(np.int8)))
    end_t = np.r_[t, t[-1] + t[-1]-t[-2]]
    result = []
    for a, b in edges.reshape(-1, 2):
        if end_t[b] - t[a] + 1e-8 < PERSIST_S:
            continue
        item = dict(first_s=float(t[a]), last_s=float(t[b-1]), ticks=int(b-a))
        if values is not None:
            item["peak_abs"] = float(np.max(np.abs(values[a:b])))
        result.append(item)
    return result


def stats(a):
    if not len(a):
        return {"count": 0}
    return dict(count=int(len(a)), min=float(np.min(a)), max=float(np.max(a)),
                median=float(np.median(a)), p95_abs=float(np.percentile(np.abs(a), 95)))


def assess(d, road_kind, face, point, normal, gap):
    """Use the support nearest the tyre over its three normal-distance probes."""
    valid = face >= 0
    surface = np.where(valid, road_kind[np.maximum(face, 0)], 255).astype(np.uint8)
    best = np.argmin(np.where(valid, gap, np.inf), axis=-1)
    available = valid.any(axis=-1)
    nearest = np.take_along_axis(gap, best[..., None], axis=-1)[..., 0]
    nrm = np.take_along_axis(normal, best[..., None, None], axis=-2)[..., 0, :]
    support = np.take_along_axis(point, best[..., None, None], axis=-2)[..., 0, :]
    nearest = np.where(available, nearest, np.nan)
    forward = unit(d["forward"] - dot(d["forward"], nrm)[..., None] * nrm)
    speed = dot(d["hub_vel"], forward)
    rolling = d["wheel_speed"] * d["radius"][None]
    ratio = (rolling-speed) / np.maximum(np.abs(speed), FREE_MPS)
    loaded = d["loaded"]
    contact = loaded & available
    # Front axle is undriven; only compare rears off throttle. Braking and
    # very slow manoeuvres are deliberately excluded from the slip gate.
    front = np.arange(4) < 2
    brake = np.where(front, d["brake"][..., None], d["brake_rear"][..., None])
    free = (contact & (np.abs(speed) >= FREE_MPS) & (brake < .03)
            & (front | (d["throttle"][..., None] < .03)))
    flags = {"missed_road": (loaded & ~available, None),
             "floating_m": (contact & (nearest > FLOAT_M), nearest),
             "penetration_m": (contact & (nearest < -SINK_M), nearest),
             "slip_fraction": (free & (np.abs(ratio) > SLIP_FRACTION), ratio)}
    t = d["time"]
    report = dict(samples=len(t), first_s=float(t[0]), last_s=float(t[-1]),
                  hz=float(1/np.median(np.diff(t))), wheels=int(loaded.shape[1] * 4),
                  dimensions_m=dict(loaded_radius=d["radius"].tolist(),
                                    tread_width=d["width"].tolist()),
                  thresholds=dict(minimum_load_N=LOAD_N, float_m=FLOAT_M,
                                  penetration_m=SINK_M, free_rolling_mps=FREE_MPS,
                                  slip_fraction=SLIP_FRACTION, contiguous_s=PERSIST_S),
                  ray_count=int(face.size), ray_hits=int(valid.sum()),
                  ray_hits_by_surface={name: int((surface == code).sum())
                                       for code, name in enumerate(("asphalt", "kerb", "apron"))},
                  loaded_samples=int(loaded.sum()), unloaded_samples=int((~loaded).sum()),
                  loaded_without_road=int((loaded & ~available).sum()),
                  loaded_gap_m=stats(nearest[contact]),
                  centre_gap_m=stats(gap[..., 1][loaded & valid[..., 1]]),
                  free_rolling_slip_fraction=stats(ratio[free]),
                  free_rolling_speed_error_mps=stats((rolling-speed)[free]),
                  per_wheel={}, persistent=[])
    for j, car in enumerate(d["car"]):
        for k, corner in enumerate(CORNERS):
            key = f"{int(car)}/{corner}"
            ix = (slice(None), j, k)
            report["per_wheel"][key] = dict(
                loaded_ticks=int(loaded[ix].sum()), unloaded_ticks=int((~loaded[ix]).sum()),
                loaded_gap_m=stats(nearest[ix][contact[ix]]),
                free_slip_fraction=stats(ratio[ix][free[ix]]),
                flagged_ticks={name: int(m[ix].sum()) for name, (m, _) in flags.items()})
            if not contact[ix].any():
                report["persistent"].append(dict(wheel=key, error="no_loaded_support"))
            for name, (mask, value) in flags.items():
                for run in runs(mask[ix], None if value is None else value[ix], t):
                    report["persistent"].append(dict(wheel=key, error=name, **run))
    if not free.any():
        report["persistent"].append(dict(error="no_free_rolling_samples"))
    report["status"] = "FAIL" if report["persistent"] else "PASS"
    series = dict(time=t, car=d["car"], wheel=d["wheel"], ray_face=face, ray_kind=surface,
                  ray_gap=np.where(valid, gap, np.nan), gap=nearest, normal=nrm, hit=support,
                  contact=d["contact"], loaded=loaded, load=d["load"], free=free,
                  longitudinal_mps=speed, rolling_mps=rolling, slip_fraction=ratio)
    return report, series
