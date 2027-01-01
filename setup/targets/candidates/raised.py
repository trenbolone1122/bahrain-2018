"""S4-only fixed-station lens candidate. NumPy; no change to the production camera."""
import argparse
from hashlib import sha256
from pathlib import Path

import numpy as np

import candidate as c


START, STOP = 720, 960
STEP = 15
# Smooth tracking distance and approximate screen ordinate of the subjects.
# These are guides for a camera nodal-point change, NOT new focus metadata.
# A clamped, uniform cubic B-spline through the controls is used at each key.
GUIDE = np.array([
    (132,450), (128,450), (124,450), (119,460), (114,480), (109,520),
    (103,550), (97,580), (91,610), (84,630), (78,650), (71,650),
    (64,650), (58,650), (52,680), (46,690), (42,700), (39,700),
    (39,700), (41,700), (46,700), (52,700), (59,700), (68,700), (76,700),
], dtype=float)

# Offset in metres from the original fixed S4 eye. Controls are centre-ray
# du,dv in px and focal gain (%) relative to the previous zoom candidate.
OFFSET = np.array([.45, .65, .32])
CONTROLS = np.array([
    ( 29.358, -24.000,  1.524), ( 14.934, -24.000,  0.541),
    (  9.875, -24.000, -0.242), (  7.248, -22.768,  0.248),
    ( -1.752, -18.681,  2.137), ( -5.554, -14.478,  2.821),
    ( -2.875, -10.863,  1.905), (  3.852, -10.721,  0.410),
    ( 14.535, -13.972, -0.906), ( 11.752, -17.978,  0.506),
    ( -8.715, -20.665,  4.030), (-15.504, -18.074,  4.449),
    (-10.136, -10.836,  3.008), ( -5.163,  -6.066,  2.868),
    ( -3.659,  -5.102,  4.077), ( -5.393,  -5.205,  5.000),
    (-12.012,  -5.059,  5.000),
])


def weights(time, step, size):
    """Uniform cubic basis with clamped indices outside the shot."""
    t = (np.asarray(time) - START) / step
    x = np.abs(t[:, None] - np.arange(-2, size+2))
    w = np.where(x <= 1, 4-6*x*x+3*x**3, np.maximum(2-x, 0)**3) / 6
    w[:, 2] += w[:, :2].sum(axis=1)
    w[:, -3] += w[:, -2:].sum(axis=1)
    return w[:, 2:-2]


def correction(x, y, z, nominal, offset, guide, residual):
    """Aim at the old forward ray at a smoothly varying subject distance.

    First apply the mount's parallax at that distance, then the small
    calibrated pan and tilt. Compensate focal gain about guide ordinate.
    """
    gain = 1 + residual[:, 2]*.01
    focal = nominal * gain
    scale = focal / (guide[:, 0] - z @ offset)
    du = (x @ offset)*scale + residual[:, 0]
    dv = -(y @ offset)*scale + residual[:, 1] - (gain-1)*(guide[:, 1]-540)
    return np.stack([du, dv], axis=1), focal


def samples(zoom, offset, controls, prefix):
    n = np.arange(START, STOP)
    sign = {"open_":-1, "":0, "close_":1}[prefix]
    tc = n + sign*25*np.array([float(r["shutter"]) for r in zoom])
    guide = weights(tc, 10, len(GUIDE)) @ GUIDE
    residual = weights(tc, STEP, len(controls)) @ controls
    # Match the centre-focal, centre-up convention of camera_layer.write().
    residual[:, 2] = weights(n, STEP, len(controls)) @ controls[:, 2]
    return correction(*c.basis(zoom, prefix), np.array([float(r["focal_px"]) for r in zoom]),
                      offset, guide, residual)


def build(source, offset=OFFSET, controls=CONTROLS):
    """Return the full original clock with only the 240 S4 poses replaced."""
    out = [r.copy() for r in source]
    zoom = c.build(source, "zoom")[START:STOP]
    eye = c.vec(zoom, "eye")[0] + offset
    fmt = lambda v: format(v, ".13g")
    for prefix in c.PREFIXES:
        shift, focal = samples(zoom, offset, controls, prefix)
        target, up = c.aim(zoom, prefix, shift, focal)
        target += eye - c.vec(zoom, prefix+"eye")
        for i, row in enumerate(out[START:STOP]):
            for j, k in enumerate("xyz"):
                row[prefix+"eye_"+k] = fmt(eye[j])
                row[prefix+"target_"+k] = fmt(target[i, j])
                if not prefix:
                    row["up_"+k] = fmt(up[i, j])
            if not prefix:
                gain = focal[i] / float(row["focal_px"])
                row["focal_px"] = fmt(focal[i])
                row["vfov"] = fmt(2*np.arctan(540/focal[i]))
                row["lens_radius"] = fmt(float(row["lens_radius"])*gain)
    return out


def verify(source, out):
    zoom = c.build(source, "zoom")
    assert len(source) == len(out) == 1094
    assert c.as_bytes(source) == c.SOURCE.read_bytes()
    assert source[:START] == out[:START] and source[STOP:] == out[STOP:]
    assert [i for i in range(1,1094) if out[i]["shot"] != out[i-1]["shot"]] == [306,492,720,960]
    mutable = {p+k+"_"+d for p in c.PREFIXES for k in ("eye","target") for d in "xyz"}
    mutable |= {"up_"+d for d in "xyz"} | {"vfov", "focal_px", "lens_radius"}
    for i, (r, s) in enumerate(zip(source, out)):
        assert int(s["frame"]) == i and s.keys() == r.keys()
        assert all(s[k] == r[k] for k in s if k not in mutable)
    old, new = zoom[START:STOP], out[START:STOP]
    eye = c.vec(source[START:STOP],"eye")[0] + OFFSET
    f = np.array([float(r["focal_px"]) for r in new])
    assert np.max(abs(np.array([float(r["vfov"]) for r in new])-2*np.arctan(540/f))) < 1e-10
    for prefix in c.PREFIXES:
        assert np.max(np.abs(c.vec(new,prefix+"eye")-eye)) < 1e-9
        x0, y0, z0 = c.basis(old, prefix)
        x, y, z = c.basis(new, prefix)
        shifts, focal = samples(old, OFFSET, CONTROLS, prefix)
        est = f[:, None]*np.stack([-(x0*z).sum(1), (y0*z).sum(1)], 1)/(z0*z).sum(1)[:, None]
        assert np.max(abs(est-shifts)) < 1.e-5 and np.max(abs(focal-f)) < 1.e-6
        if not prefix:
            assert np.max(abs(np.arctan2(x[:,2],y[:,2])-np.arctan2(x0[:,2],y0[:,2]))) < 1.e-9
    print("raised camera sha256", sha256(c.as_bytes(out)).hexdigest())
    print("eye", eye, "offset", OFFSET)
    x,y,z = c.basis(new)
    for label, ref in (("original",source[START:STOP]), ("zoom",old)):
        _,_,z0 = c.basis(ref)
        yaw = lambda a: np.degrees(np.arctan2(a[:,1],a[:,0]))
        tilt = np.degrees(np.arcsin(z[:,2])-np.arcsin(z0[:,2]))
        pan = yaw(z)-yaw(z0)
        gain = 100*(f/np.array([float(r["focal_px"]) for r in ref])-1)
        print(f"vs {label}: pan {pan.min():+.5f} .. {pan.max():+.5f} deg;"
              f" tilt {tilt.min():+.5f} .. {tilt.max():+.5f} deg;"
              f" focal {gain.min():+.4f} .. {gain.max():+.4f}% peak f{START+gain.argmax()}")
        print(f"  max correction step (deg/frame) pan {abs(np.diff(pan)).max():.6f},"
              f" tilt {abs(np.diff(tilt)).max():.6f}; gain {abs(np.diff(gain)).max():.4f} pp/f;"
              f" peak pan rate {50*abs(np.diff(yaw(z))).max():.4f} deg/s")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--output", metavar="NAME.csv", help="New basename in candidates/ only")
    args = cli.parse_args()
    source = c.source()
    out = build(source)
    verify(source, out)
    if args.output:
        name = Path(args.output)
        if name.name != args.output or name.suffix != ".csv":
            cli.error("supply a new .csv basename")
        with (c.HERE/name).open("xb") as f:
            f.write(c.as_bytes(out))
