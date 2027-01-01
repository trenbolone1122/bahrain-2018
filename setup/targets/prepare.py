"""Check the dry fit, package its contact mesh, then publish the local files."""
import argparse
import csv
import importlib.util
import subprocess
import tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
CAM_FRAMES = 1094
CARS = (44, 14, 31, 27)


def plan():
    source = importlib.util.spec_from_file_location("dry_plan", HERE.parents[1] / "queue_plan.py")
    module = importlib.util.module_from_spec(source)
    source.loader.exec_module(module)
    shots = module.spec[:5]
    assert [r[:2] for r in shots] == [(0, 306), (306, 492), (492, 720), (720, 960), (960, CAM_FRAMES)]
    return shots


def read_mesh(data):
    n, m = map(int, np.frombuffer(data, np.uint32, 2))
    assert 0 < n < 100000 and m > n and len(data) == 8 + 12*n + 13*m
    p = np.frombuffer(data, np.float32, 3*n, 8).reshape(-1, 3)
    i = np.frombuffer(data, np.int32, 3*m, 8 + 12*n).reshape(-1, 3)
    kind = np.frombuffer(data, np.uint8, m, 8 + 12*n + 12*m)
    assert i.min() == 0 and i.max() < n and np.isfinite(p).all()
    assert set(kind) == {0, 1, 2}
    tri = p[i].astype(float)
    normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    assert (normal[:, 2] > 1e-9).all(), "road mesh has degenerate or reversed faces"
    print(f"Road: {n} points, {m} CCW triangles; road/kerb/apron={np.bincount(kind).tolist()}.")
    return p, i, kind


def support(p, i, kind, samples):
    # Independent CPU vertical rays, accelerated by 4 m XY bins. This only
    # checks spatial coverage of the target fit, not actual wheel dynamics.
    tri = p[i].astype(float)
    bins = {}
    low = np.floor(tri[:, :, :2].min(axis=1)/4).astype(int)
    high = np.floor(tri[:, :, :2].max(axis=1)/4).astype(int)
    for index, ((x0, y0), (x1, y1)) in enumerate(zip(low, high)):
        for x in range(x0, x1+1):
            for y in range(y0, y1+1):
                bins.setdefault((x, y), []).append(index)
    # Front contact midpoint, FL, FR, RL, RR. Nominal 2018 physics rig
    # dimensions, not a substitute for checking the actual simulated wheels.
    local = np.array([[0, 0], [0, .814], [0, -.814], [-3.725, .772], [-3.725, -.772]])
    fx = np.column_stack((np.cos(samples[:, 6]), np.sin(samples[:, 6])))
    fy = np.column_stack((-fx[:, 1], fx[:, 0]))
    xy = (samples[:, None, 3:5] + fx[:, None, :]*local[None, :, 0:1]
          + fy[:, None, :]*local[None, :, 1:2]).reshape(-1, 2)
    groups = {}
    for n, key in enumerate(np.floor(xy/4).astype(int)):
        groups.setdefault(tuple(key), []).append(n)
    height = np.full(len(xy), -np.inf)
    top = np.zeros(len(xy), np.uint8)
    for key, rows in groups.items():
        faces = bins.get(key)
        if not faces:
            continue
        a, b, c = tri[faces].transpose(1, 0, 2)
        u, v = b-a, c-a
        q = xy[rows, None] - a[:, :2]
        det = u[:, 0]*v[:, 1] - u[:, 1]*v[:, 0]
        r = (q[:, :, 0]*v[:, 1] - q[:, :, 1]*v[:, 0])/det
        s = (q[:, :, 1]*u[:, 0] - q[:, :, 0]*u[:, 1])/det
        ok = (r >= -1e-7) & (s >= -1e-7) & (r+s <= 1.0000001)
        h = np.where(ok, a[:, 2] + r*u[:, 2] + s*v[:, 2], -np.inf)
        height[rows] = h.max(axis=1)
        top[rows] = kind[faces][h.argmax(axis=1)]
    assert np.isfinite(height).all(), f"{(~np.isfinite(height)).sum()} missing support rays"
    mid = top[::5] == 0
    err = np.abs(height[::5][mid]-samples[mid, 5]).max()
    assert err < .002, f"front-axle surface mismatch: {err:.6f} m"
    wheel_kind = top.reshape(-1, 5)[:, 1:].ravel()
    print(f"CPU coverage: {len(wheel_kind)} nominal wheel rays; {np.count_nonzero(wheel_kind==1)} on kerb, "
          f"{np.count_nonzero(wheel_kind==2)} on apron. Max axle-centre asphalt error {1000*err:.4f} mm.")


def check(dst, hz, shots):
    a = np.loadtxt(dst / "chassis.csv", delimiter=",", skiprows=1)
    ticks = round(22.65*hz)+1
    assert a.shape == (ticks*4, 26) and np.isfinite(a).all()
    assert np.array_equal(a[:, 2], np.tile(CARS, ticks))
    assert np.array_equal(a[:, 0], np.repeat(np.arange(ticks), 4))
    assert np.max(np.abs(a[:, 1] + 4 - a[:, 0]/hz)) < 1e-9
    assert a[:, 9].min() > 0 and a[:, 9].max() < 115
    assert (np.diff(a[:, 22].reshape(-1, 4), axis=0) > 0).all()
    with (dst / "cameras.csv").open(newline="") as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == CAM_FRAMES
    for n, row in enumerate(rows):
        k = next(k for k, (start, end, _, _) in enumerate(shots) if start <= n < end)
        t = (n - (167.5 if n < 306 else 162))/50
        assert int(row["frame"]) == n and row["shot"] == f"S{k+1}"
        assert float(row["time"]) == t and float(row["shutter"]) == shots[k][2]
        assert abs(float(row["open_time"]) - t + shots[k][2]/2) < 1e-9
        assert abs(float(row["close_time"]) - t - shots[k][2]/2) < 1e-9
        assert float(row["focal_px"]) > 0 and float(row["focus"]) > 0
    with (dst / "crossings.csv").open(newline="") as f:
        order = [int(r["car_b"]) for r in csv.DictReader(f) if r["event"]=="axles_level" and r["car_a"]=="44"]
    assert order == [14, 31, 27], f"inspect level crossings: {order}"
    print(f"Checked {ticks} x 4 continuous {hz} Hz targets, {len(rows)} x 50 Hz camera samples; "
          f"axles crossed by 44: {order}.")
    return a


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("executable", type=Path)
    parser.add_argument("--out", type=Path, default=HERE)
    parser.add_argument("--hz", type=int, choices=(120, 240), default=120)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    shots = plan()
    args_cpp = [str(args.executable.resolve()), str(args.hz)] + [str(x) for row in shots for x in row[2:]]
    with tempfile.TemporaryDirectory(dir=args.out, prefix=".checking.") as path:
        dst = Path(path)
        p, i, kind = read_mesh(subprocess.check_output(args_cpp, cwd=dst))
        samples = check(dst, args.hz, shots)
        support(p, i, kind, samples)
        np.savez_compressed(dst / "road.npz", points=p, indices=i, kind=kind)
        for name in ("chassis.csv", "cameras.csv", "crossings.csv", "gaps.csv", "road.npz"):
            (dst/name).replace(args.out/name)


if __name__ == "__main__":
    main()
