"""Project dry targets, or the four-car physics cache, onto reserved clip observations."""
import argparse
import csv
from itertools import combinations
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
WB = 3.725
# Front axle origin. Side views measure the visible outer face, not the wheel centre.
MARK = dict(axle=[0, 0, 0], capFR=[0, -.814-.305/2, .327410],
            capRR=[-WB, -.772-.405/2, .326835], nose=[1.05, 0, .25],
            tcam=[-1.95, 0, .98], wing=[1.20, 0, .07])
MARK.update(root=[0, 0, 0], rightward=[0, -1, 0], forward=[1, 0, 0], up=[0, 0, 1])
FIXED = dict(knee=[560 + (.449 + .579)/.0945, .449, 2.002],
             divider=[660.992, .449, 2.763], apex=[710.5, -12.03, 2.990])
FIXED["pzero"] = np.array([712.45, -152.75, 3.12333+.595]) - (
    2.4 * np.array([.99, .138, 0])/np.hypot(.99, .138))


def tyre(x, y, r, w):
    return np.array([[x+r*np.cos(t), y+s*w/2, r+r*np.sin(t)] for s in (-1, 1)
                     for t in np.linspace(0, 2*np.pi, 48, endpoint=False)])


# Approximate S4 silhouettes only. No visibility test or assertion that
# these are the delivered meshes. Tail and wing extents follow av_pass_qa.
TAIL = np.array([[x, -.505, z] for x in (-3.82, -4.43) for z in (.35, .88)])
SHAPE = {"FL":tyre(0., .814, .327410, .305), "RR":tyre(-WB, -.772, .326835, .405),
         "wingL":np.array([[.98, .99, .08], [.98, .99, .34]]),
         "tailR":TAIL, "tail":np.vstack([TAIL, TAIL*[1, -1, 1]])}
# Left object's screen-right limit versus right object's screen-left limit.
OUTLINES = {"C27W":("FL", "tailR"), "C27T":("wingL", "RR"),
            "C3127":("FL", "tailR"), "O1431":("FL", "RR"), "C1431":("FL", "tail")}


def unit(a):
    return a / np.linalg.norm(a, axis=-1, keepdims=True)


def mix(t, sample, a, quat=False):
    """Interpolate on race time, never on a rescaled frame interval across cuts."""
    if t[0] > sample[0] or t[-1] < sample[-1] or not (np.diff(t) > 0).all():
        raise ValueError("motion must cover all camera centres on a strictly increasing race clock")
    i = np.clip(t.searchsorted(sample)-1, 0, len(t)-2)
    w = ((sample-t[i])/(t[i+1]-t[i])).reshape((-1,)+(1,)*(a.ndim-1))
    x, y = np.asarray(a[i], float), np.asarray(a[i+1], float)
    if quat:
        y = np.where((x*y).sum(-1, keepdims=True)<0, -y, y)
    z = x + w*(y-x)
    if not np.isfinite(z).all():
        raise ValueError("non-finite motion sample")
    return unit(z) if quat else z


def orient(q, v):
    # Quaternion xyzw
    return v + 2*np.cross(q[..., :3], np.cross(q[..., :3], v)+q[..., 3:]*v)


def target_points(data, time):
    a = np.loadtxt(data/"chassis.csv", delimiter=",", skiprows=1).reshape(-1, 4, 26)
    ids = a[0, :, 2].astype(int)
    assert set(ids) == {44, 14, 31, 27} and (a[:, :, 2] == ids).all()
    v = mix(a[:, 0, 1], time, a)
    p = v[:, :, 3:6]
    cy, cp, cr = np.cos(v[:, :, 6:9]).transpose(2, 0, 1)
    sy, sp, sr = np.sin(v[:, :, 6:9]).transpose(2, 0, 1)
    nx, ny = v[:, :, 24:26].transpose(2, 0, 1)
    nz = np.sqrt(1-nx*nx-ny*ny)

    def point(feature):
        x, y, z = MARK[feature]
        if feature not in ("capFR", "capRR", "axle"):
            y, z = cr*y-sr*z, sr*y+cr*z
            x, z = cp*x-sp*z, sp*x+cp*z+v[:, :, 18]
        x, y = cy*x-sy*y, sy*x+cy*y
        # Shortest arc from vertical to the surface normal, as bh::onRoad.
        s = nx*x+ny*y
        q = z-s/(1+nz)
        return p + np.stack([x+nx*q, y+ny*q, nz*z-s], axis=-1)
    return ids, {name: point(name) for name in MARK}


def cache_points(path, time):
    with np.load(path, allow_pickle=False) as f:
        ids, t = f["car"].astype(int), f["time"]
        if len(ids)!=4 or set(ids)!={44, 14, 31, 27}:
            raise ValueError("supply the four-car race cache, not the one-car demo")
        p, q = mix(t, time, f["front_pos"]), mix(t, time, f["quat"], True)
        out = {name: p+orient(q, np.asarray(v)) for name, v in MARK.items()}
        if {"wheel_pos", "wheel_quat", "width"} <= set(f.files):
            assert list(f["wheel"].astype(str)) == ["FL", "FR", "RL", "RR"]
            wp = mix(t, time, f["wheel_pos"])
            wq = mix(t, time, f["wheel_quat"], True)
            axis = orient(wq, np.array([0., 1., 0.]))
            cap = wp - axis*f["width"][None, :, :, None]*.5
            out["capFR"], out["capRR"] = cap[:, :, 1], cap[:, :, 3]
    return ids, out


class View:
    def __init__(self, data, cache):
        with (data/"cameras.csv").open(newline="") as f:
            rows = list(csv.DictReader(f))
        assert [int(r["frame"]) for r in rows] == list(range(1094))
        vec = lambda key: np.array([[float(r[key+"_"+k]) for k in "xyz"] for r in rows])
        self.time = np.array([float(r["time"]) for r in rows])
        self.shot = [r["shot"] for r in rows]
        self.eye = vec("eye")
        self.f = np.array([float(r["focal_px"]) for r in rows])
        self.z = unit(vec("target")-self.eye)
        self.x = unit(np.cross(self.z, vec("up")))
        self.y = np.cross(self.x, self.z)
        ids, self.points = cache_points(cache, self.time) if cache else target_points(data, self.time)
        self.index = {car:j for j, car in enumerate(ids)}
        # First part of road.npz is a regular grid; find road paint inside
        # the projected asphalt/kerb boundary, not on the extra support apron.
        with np.load(data/"road.npz") as d:
            n = (d["kind"] == 0).sum()//20 + 1
            rows = d["points"][:13*n].astype(float).reshape(n, 13, 3)
        l, r = rows[:, 11], rows[:, 1]
        across = unit(l-r)
        paint = np.array([0., 0., .003])
        self.edge = dict(edgeL=l-.34*across+paint, edgeR=r+.34*across+paint)
        self.line = np.array([r[875], l[875]])+paint
        assert abs(self.line[:, 0].mean()-661)<.1

    def px(self, n, p):
        q = p-self.eye[n]
        depth = q@self.z[n]
        uv = np.stack([q@self.x[n], -q@self.y[n]], axis=-1)
        return np.array([960., 540.]) + uv*(self.f[n]/depth)[..., None]

    def mark(self, n, car, name, ref=None):
        if car:
            return self.px(n, self.points[name][n, self.index[car]])
        if name in FIXED:
            return self.px(n, FIXED[name])
        # For long paint lines only the normal component is observable.
        road = self.edge[name]
        lo, hi = {"S1":(160,442), "S2":(185,856), "S3":(759,975), "S4":(1020,1510)}[self.shot[n]]
        road = road[lo:hi]
        p = self.px(n, road[(road-self.eye[n])@self.z[n] > 1])
        a, b = p[:-1], np.diff(p, axis=0)
        t = np.clip(((ref-a)*b).sum(1)/(b*b).sum(1), 0., 1.)
        nearest = a+t[:, None]*b
        return nearest[np.argmin(np.linalg.norm(nearest-ref, axis=1))]

    def outline(self, n, car, shape):
        point = lambda name: self.points[name][n, self.index[car]]
        root = point("root")
        axes = np.array([point("forward")-root, root-point("rightward"), point("up")-root])
        return self.px(n, root + SHAPE[shape]@axes)[:, 0]


def observations(view, details):
    samples, pair = {}, {}
    writer = csv.writer(sys.stdout, lineterminator="\n")
    if details:
        writer.writerow("frame,shot,picture_s,race_s,car,feature,ref_u,ref_v,read_tol_px,fit_u,fit_v,du,dv,error_px".split(","))
    with (HERE/"withheld.csv").open(newline="") as f:
        for r in csv.DictReader(f):
            n, car = int(r["frame"]), int(r["car"])
            name, shot = r["feature"], view.shot[n]
            uv = np.array([int(r["u_px"]), int(r["v_px"])])
            pred = view.mark(n, car, name, uv)
            delta = pred-uv
            err = np.linalg.norm(delta)
            if not np.isfinite(err):
                raise ValueError(f"invalid projection: frame {n} {car} {name}")
            label = f"f{n} #{car} {name} ({delta[0]:+.1f},{delta[1]:+.1f})"
            kind = "cars" if car else ("paint" if name.startswith("edge") else "fixed")
            samples.setdefault((shot, kind), []).append((err, label))
            if car:
                pair.setdefault((shot, n, name), []).append((car, delta))
            if details:
                writer.writerow([n, shot, n/50, view.time[n], car, name, *uv, r["read_tol_px"],
                                 *[f"{v:.2f}" for v in (*pred, *delta, err)]])
    if details:
        return
    for (shot, n, name), pts in pair.items():
        for (a, x), (b, y) in combinations(pts, 2):
            samples.setdefault((shot, "pairs"), []).append((np.linalg.norm(x-y), f"f{n} #{a}-#{b} {name}"))
    for kind in ("cars", "fixed", "paint", "pairs"):
        samples["all", kind] = sum([v for (s, k), v in samples.items() if k==kind], [])
    print("1920x1080 picture:     N   med   p90   max (px), worst observation, signed error (right,down)")
    for (shot, kind), vals in sorted(samples.items()):
        err, label = max(vals)
        med, p90 = np.percentile([v for v, _ in vals], [50, 90])
        print(f"{shot:4} {kind:14} {len(vals):3} {med:5.1f} {p90:5.1f} {err:5.1f} {label}")


# Reused clip cues from av_pass_events.csv. These are not withheld readings.
# First pair: x-coordinate equality; braking: visible low wing vs top edge of
# s=661 stripe; exit: nose vs left end of P ZERO, not race-station equality.
EVENTS = [("nose", 44, 14, 272.5), ("tcam", 44, 31, 382.8),
          ("wing", 27, 0, 543.3), ("wing", 44, 0, 547.05),
          ("wing", 31, 0, 550.4), ("wing", 14, 0, 565.3),
          ("C27W", 27, 44, 821.3), ("C27T", 27, 44, 825.5),
          ("C3127", 31, 27, 833.2), ("O1431", 14, 31, 838.3), ("C1431", 31, 14, 868.0),
          ("pzero", 44, 0, 968.8), ("pzero", 27, 0, 990.3),
          ("pzero", 14, 0, 997.7), ("pzero", 31, 0, 1016.4)]


def timing(view):
    print("Reused timing cues:       clip    fit  delta (frames; positive = late)")
    for name, a, b, ref in EVENTS:
        roots = []
        prev = None
        for n in range(max(0, int(ref)-35), min(1094, int(ref)+37)):
            if view.shot[n] != view.shot[int(ref)]:
                continue
            if name in OUTLINES:
                left, right = OUTLINES[name]
                err = view.outline(n, b, right).min()-view.outline(n, a, left).max()
            elif name=="wing":
                u, v = view.mark(n, a, name)
                line = view.px(n, view.line)
                err = v-np.interp(u, line[:, 0], line[:, 1])
            else:
                err = view.mark(n, a, "nose" if name=="pzero" else name)[0] - view.mark(n, b, name)[0]
            if prev is not None and prev*err <= 0 and prev!=err:
                roots.append(n-1+prev/(prev-err))
            prev = err
        model = min(roots, key=lambda f: abs(f-ref), default=np.nan)
        print(f"{name:7} #{a} vs {b or 'track':5} {ref:8.2f} {model:7.2f} {model-ref:+6.2f}")


if __name__=="__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=HERE)
    parser.add_argument("--cache", type=Path, help="PhysX .npz instead of the reference chassis.csv")
    parser.add_argument("--details", action="store_true", help="per-observation CSV to stdout")
    args = parser.parse_args()
    view = View(args.data, args.cache)
    observations(view, args.details)
    if not args.details:
        timing(view)
