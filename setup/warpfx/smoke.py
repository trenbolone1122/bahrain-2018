"""Seeded moving-emitter check: a NumPy oracle and the same Warp kernel on CPU and CUDA.

Run this file in a Warp environment, not in a Kit/RTX process. No automatic
device fallback. Distances in m, time in s, Z up, X forward.
"""

import argparse
import json
from pathlib import Path

import numpy as np

try:
    import warp as wp
except ModuleNotFoundError as e:
    if e.name != "warp":
        raise
    wp = None

HZ = 120
STEPS = 90
EMIT_STEPS = 60


def reference(noise):
    """Independent float64 integration; all random inputs are shared float32s."""
    u = noise.astype(np.float64)
    born = np.arange(len(u)) % EMIT_STEPS
    seconds = born / HZ
    p = np.column_stack((18 * seconds, .45 * seconds, np.full(len(u), .035)))
    v = np.column_stack((18 * (1 - .55 - .4*u[:, 0]), .45 + 6*(u[:, 1]-.5),
                         1 + 5*u[:, 2]))
    drag = .00045 / (.00065 + .0016*u[:, 3])
    impact = np.zeros(len(u), dtype=np.int32)
    for step in range(STEPS):
        idx = np.flatnonzero((born <= step) & (impact == 0))
        speed = np.linalg.norm(v[idx], axis=1)
        v[idx, 2] -= 9.81 / HZ
        v[idx] /= (1 + speed * drag[idx] / HZ)[:, None]
        q = p[idx] + v[idx] / HZ
        mask = q[:, 2] <= 0
        landing = idx[mask]
        a = p[landing, 2] / (p[landing, 2] - q[mask, 2])
        q[mask] = p[landing] + a[:, None] * (q[mask] - p[landing])
        q[mask, 2] = 0
        impact[landing] = step + 1
        v[landing] = 0
        p[idx] = q
    return p, v, impact


if wp is not None:
    @wp.func
    def step_velocity(v: wp.vec3, diameter: float, dt: float):
        # Sphere drag: (3/4) * C_d * rho_air / rho_water = 0.00045.
        # Treat speed as fixed during a substep and damp semi-implicitly.
        decay = 1.0 + dt * (0.00045 / diameter) * wp.length(v)
        return (v + dt * wp.vec3(0.0, 0.0, -9.81)) / decay


    @wp.kernel
    def moving_source(noise: wp.array(dtype=wp.vec4), dt: float,
                      emit_steps: int, steps: int,
                      position: wp.array(dtype=wp.vec3),
                      velocity: wp.array(dtype=wp.vec3),
                      impact: wp.array(dtype=int)):
        i = wp.tid()
        r = noise[i]
        born = i % emit_steps
        t = float(born) * dt
        # Moving contact at 18 m/s + a little sideslip. Eject backward
        # relative to the car; integrate and count crossings in world space.
        car = wp.vec3(18.0, 0.45, 0.0)
        p = car * t + wp.vec3(0.0, 0.0, 0.035)
        v = car + wp.vec3(-18.0*(0.55 + 0.4*r[0]), 6.0*(r[1]-0.5), 1.0+5.0*r[2])
        diameter = 0.00065 + 0.0016*r[3]
        tick = int(0)
        for j in range(born, steps):
            v = step_velocity(v, diameter, dt)
            q = p + v * dt
            if q[2] <= 0.0:
                a = p[2] / (p[2]-q[2])
                p = p + a*(q-p)
                p = wp.vec3(p[0], p[1], 0.0)
                v = wp.vec3(0.0, 0.0, 0.0)
                tick = j + 1
                break
            p = q
        position[i] = p
        velocity[i] = v
        impact[i] = tick


def run_batch(noise, device):
    n = len(noise)
    u = wp.array(noise, dtype=wp.vec4, device=device)
    outputs = [wp.empty(n, dtype=d, device=device) for d in (wp.vec3, wp.vec3, wp.int32)]
    wp.launch(moving_source, dim=n, inputs=[u, 1/HZ, EMIT_STEPS, STEPS],
              outputs=outputs, device=device)
    wp.synchronize_device(device)
    if not all(array.device == device for array in outputs):
        raise RuntimeError("Warp arrays not on requested device")
    return tuple(array.numpy().copy() for array in outputs)


def errors(result, expected):
    return dict(max_abs_position_m=float(np.max(np.abs(result[0] - expected[0]))),
                max_abs_velocity_mps=float(np.max(np.abs(result[1] - expected[1]))),
                impact_tick_mismatches=int(np.count_nonzero(result[2] != expected[2])))


def check_device(noise, name, oracle, cpu=None):
    device = wp.get_device(name)
    if name.startswith("cuda") and not device.is_cuda:
        raise RuntimeError("CUDA requested but not selected")
    result = run_batch(noise, device)
    again = run_batch(noise, device)
    p, v, hits = result
    checks = {"numpy_reference": errors(result, oracle)}
    if cpu is not None:
        checks["warp_cpu_reference"] = errors(result, cpu)
    repeat = all(np.array_equal(x, y) for x, y in zip(result, again))
    passed = (repeat and np.all(np.isfinite(p)) and np.all(np.isfinite(v))
              and np.min(p[:, 2]) >= 0 and 0 < np.count_nonzero(hits) < len(noise)
              and all(x["max_abs_position_m"] < 1e-4 and x["max_abs_velocity_mps"] < 1e-4
                      and x["impact_tick_mismatches"] == 0 for x in checks.values()))
    return result, dict(status="PASS" if passed else "FAIL", device=str(device),
                        device_name=str(device.name), is_cuda=bool(device.is_cuda),
                        count=len(hits), hit_count=int(np.count_nonzero(hits)),
                        repeat_bitwise=repeat, comparisons=checks,
                        sample_final_positions_m=p[:3].tolist())


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--device", default="cuda:0", help="cuda:0 (default), cuda:N, cpu or numpy")
    ap.add_argument("--seed", type=int, default=20180408)
    ap.add_argument("--count", type=int, default=1024)
    ap.add_argument("--out", type=Path)
    args = ap.parse_args()
    if args.count < 64 or args.seed < 0:
        ap.error("use --count >= 64 and a nonnegative seed")
    if args.device not in ("cpu", "numpy", "cuda") and not args.device.startswith("cuda:"):
        ap.error("unrecognized device")
    u = np.random.Generator(np.random.PCG64(args.seed)).random((args.count, 4), dtype=np.float32)
    oracle = reference(u)
    report = dict(requested_device=args.device, count=args.count, seed=args.seed, rng="PCG64",
                  hz=HZ, steps=STEPS, emit_steps=EMIT_STEPS,
                  numpy_version=np.__version__, numpy_hits=int(np.count_nonzero(oracle[2])),
                  warp_version=getattr(wp, "__version__", None),
                  cpu={"status": "NOT_RUN"}, cuda={"status": "NOT_RUN"},
                  tolerance="abs < 0.0001 m and m/s, identical impact ticks")
    try:
        if args.device == "numpy":
            report["status"] = "REFERENCE_ONLY"
        elif wp is None:
            report.update(status="BLOCKED", reason="Install warp-lang in this interpreter")
        else:
            wp.init()
            cpu, report["cpu"] = check_device(u, "cpu", oracle)
            report["status"] = report["cpu"]["status"]
            if args.device.startswith("cuda"):
                if not wp.is_cuda_available():
                    report.update(status="BLOCKED", cuda={"status": "BLOCKED", "reason": "no CUDA device"})
                else:
                    _, report["cuda"] = check_device(u, args.device, oracle, cpu)
                    if report["cuda"]["status"] != "PASS":
                        report["status"] = "FAIL"
    except Exception as exc:
        report.update(status="FAIL", error=f"{type(exc).__name__}: {exc}")
        raise
    finally:
        encoded = json.dumps(report, indent=2, sort_keys=True)
        if args.out:
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(encoded + "\n")
        print(encoded)
    if report["status"] not in ("PASS", "REFERENCE_ONLY"):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
