"""Offline S4 camera alternatives. The default invocation is read-only."""
import argparse
import csv
import hashlib
import io
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
SOURCE = HERE.parent / "cameras.csv"
SOURCE_SHA = "d2182a3644f3bf4a2f771862029b920d8a8169f3bcd29a05bc0c03d590b46c71"
VARIANTS = ("point", "zoom")
PREFIXES = ("open_", "", "close_")

# Cardinal cubic B-spline controls, NOT per-frame offsets. Column order:
# frame, du, dv, focal gain (%), zoom variant's extra du (px).
# Use the same new aim for everything in the scene. With zoom, anchor dv
# at y=685 near the cars instead of letting magnification lower them.
CONTROLS = np.array([
    (730,   0,   0, 0,    0),
    (740,   0,   0, 0,    0),
    (750,   0,   0, 0,    0),
    (760,  12,  -8, 0,    0),
    (770,  39, -11, 0,    0),
    (780,  72, -13, 0,    0),
    (790,  91, -13, 0,    0),
    (800, 105, -12, 0,    0),
    (810, 114, -12, 0,    0),
    (820, 118, -11, 0,    0),
    (830, 111,  -7, 1,    1),
    (840,  79,   3, 4,    0),
    (850,  27,  15, 6.5, -6),
    (860,  31,  24, 7,  -12),
    (870,  37,  18, 7.5, -5),
    (880,  87,   1, 8,    2),
    (890, 119,  -6, 8,    5),
    (900, 126,   0, 5,    2),
    (910,  92,   8, 1,   -1),
    (920,  53,  17, 0,    0),
    (930,  42,  24, 0,    0),
    (940,  39,  27, 0,    0),
    (950,  29,  27, 0,    0),
    (960,  -5,  25, 0,    0),
    (970, -28,  23, 0,    0),
    (980, -48,  20, 0,    0),
], dtype=float)


def correction(tc, variant):
    """Return centre-ray shift (right, down), focal gain for an S4 sample."""
    if variant not in VARIANTS:
        raise ValueError(variant)
    k = (tc-CONTROLS[0, 0])/10
    i = int(np.floor(k))
    q = k-i
    w = np.array([(1-q)**3, 4-6*q*q+3*q**3, 1+3*q+3*q*q-3*q**3, q**3])/6
    du, dv, pct, extra = w @ CONTROLS[np.clip(np.arange(i-1, i+3), 0, len(CONTROLS)-1), 1:]
    if variant == "point":
        return du, dv, 1.
    return du+extra, dv-1.45*pct, 1+pct/100


def unit(a):
    return a / np.linalg.norm(a, axis=-1, keepdims=True)


def vec(rows, key):
    return np.array([[float(row[key+"_"+axis]) for axis in "xyz"] for row in rows])


def basis(rows, prefix=""):
    z = unit(vec(rows, prefix+"target")-vec(rows, prefix+"eye"))
    x = unit(np.cross(z, vec(rows, "up")))
    return x, np.cross(x, z), z


def aim(rows, prefix, shift, focal):
    """Tilt/pan about the original eye. Keep centre-frame horizon roll."""
    x, y, z = basis(rows, prefix)
    dz = (-shift[:, :1]*x + shift[:, 1:2]*y)/focal[:, None]
    new_z = unit(z+dz)
    eye = vec(rows, prefix+"eye")
    new_aim = eye + new_z*np.linalg.norm(vec(rows, prefix+"target")-eye, axis=1, keepdims=True)
    horizontal = lambda d: unit(np.cross(d, [0., 0., 1.]))
    right, right0 = horizontal(new_z), horizontal(z)
    sin = (y*right0).sum(1, keepdims=True)
    cos = (y*np.cross(right0, z)).sum(1, keepdims=True)
    new_up = sin*right + cos*np.cross(right, new_z)
    return new_aim, new_up


def source():
    data = SOURCE.read_bytes()
    if hashlib.sha256(data).hexdigest() != SOURCE_SHA:
        raise ValueError("unexpected camera input; use the original cameras.csv")
    return list(csv.DictReader(io.StringIO(data.decode("ascii"))))


def build(rows, variant):
    """Return a copy; do not mutate original rows, motion or any files."""
    out = [r.copy() for r in rows]
    shot = rows[720:960]
    n = np.arange(720, 960)
    half = np.array([float(r["shutter"])*25 for r in shot])
    shifts = np.array([[correction(t, variant) for t in tc] for tc in (n-half, n, n+half)])
    gain = shifts[1, :, 2]
    focal = gain*np.array([float(r["focal_px"]) for r in shot])
    fmt = lambda v: format(v, ".13g")
    for k, prefix in enumerate(PREFIXES):
        target, up = aim(shot, prefix, shifts[k], focal)
        for i, j in enumerate(n):
            if not np.any(shifts[k, i, :2]) and gain[i] == 1.:
                continue
            r = out[j]
            for axis, val in zip("xyz", target[i]):
                r[prefix+"target_"+axis] = fmt(val)
            if not prefix:
                for axis, val in zip("xyz", up[i]):
                    r["up_"+axis] = fmt(val)
                if gain[i] != 1.:
                    r["focal_px"] = fmt(focal[i])
                    r["vfov"] = fmt(2*np.arctan(540/focal[i]))
                    r["lens_radius"] = fmt(float(r["lens_radius"])*gain[i])
    return out


def as_bytes(rows):
    buf = io.StringIO(newline="")
    writer = csv.DictWriter(buf, fieldnames=list(rows[0]), lineterminator="\n")
    writer.writeheader()
    writer.writerows(rows)
    return buf.getvalue().encode("ascii")


def verify(rows, out, variant):
    assert as_bytes(rows) == SOURCE.read_bytes()
    assert np.all(np.diff(CONTROLS[:, 0]) == 10)
    assert len(rows) == len(out) == 1094
    assert rows[:720] == out[:720] and rows[960:] == out[960:]
    assert [i for i in range(1, 1094) if out[i-1]["shot"] != out[i]["shot"]] == [306, 492, 720, 960]
    mutable = {p+"target_"+k for p in PREFIXES for k in "xyz"} | {"up_"+k for k in "xyz"}
    if variant == "zoom":
        mutable |= {"vfov", "focal_px", "lens_radius"}
    for i, (r, s) in enumerate(zip(rows, out)):
        assert int(s["frame"]) == i and s.keys() == r.keys()
        assert all(s[k] == r[k] for k in s if k not in mutable)
    a, b = rows[720:960], out[720:960]
    focal = np.array([float(r["focal_px"]) for r in b])
    gain = focal/np.array([float(r["focal_px"]) for r in a])
    assert np.isfinite(gain).all() and gain.min() > .999999 and gain.max() <= 1.0800001
    c = np.array([correction(i, variant) for i in range(720, 960)])
    for prefix in PREFIXES:
        x0, y0, z0 = basis(a, prefix)
        x, y, z = basis(b, prefix)
        t = np.array([int(r["frame"])+25*float(r["shutter"])*(-1 if prefix=="open_" else
                      1 if prefix else 0) for r in a])
        expected = np.array([correction(tc, variant) for tc in t])
        est = focal[:, None]*np.stack([-(x0*z).sum(1), (y0*z).sum(1)], 1)/(z0*z).sum(1)[:, None]
        assert np.max(np.abs(est-expected[:, :2])) < 1e-5
        if prefix:
            continue
        assert np.max(np.abs(np.arctan2(x[:, 2], y[:, 2])-np.arctan2(x0[:, 2], y0[:, 2]))) < 1e-9
        tilt = np.degrees(np.arcsin(z[:, 2])-np.arcsin(z0[:, 2]))
        pan = np.degrees(np.arctan2(z[:, 1], z[:, 0])-np.arctan2(z0[:, 1], z0[:, 0]))
        angular = np.degrees(np.arccos(np.clip((z*z0).sum(1), -1., 1.)))
    step, accel = (np.max(np.abs(np.diff(c[:, :2], n=j, axis=0)), axis=0) for j in (1, 2))
    print(f"{variant}  sha256={hashlib.sha256(as_bytes(out)).hexdigest()}")
    print(f"  {sum(r != s for r,s in zip(rows,out))} changed rows; pan {pan.min():+.5f} to {pan.max():+.5f} deg;"
          f" tilt {tilt.min():+.5f} to {tilt.max():+.5f} deg; peak optical axis delta {angular.max():.5f} deg f{720+np.argmax(angular)}")
    print(f"  du {c[:,0].min():+.3f} to {c[:,0].max():+.3f}, dv {c[:,1].min():+.3f} to {c[:,1].max():+.3f} px;"
          f" gain {100*(gain.max()-1):.4f}% f{720+np.argmax(gain)}; max step {step.round(3)}, second diff {accel.round(3)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--variant", choices=VARIANTS, required=True)
    parser.add_argument("--output", metavar="NAME.csv", help="New basename here only. Never overwrite.")
    args = parser.parse_args()
    rows = source()
    out = build(rows, args.variant)
    verify(rows, out, args.variant)
    if args.output:
        name = Path(args.output)
        if name.name != args.output or name.suffix != ".csv":
            parser.error("use a basename ending in .csv; no directory")
        with (HERE/name).open("xb") as f:
            f.write(as_bytes(out))
        print("Wrote candidate", HERE/name)


if __name__ == "__main__":
    main()
