"""Local read-only A/B. Project two reopened meshes with identical cameras.

No fitting, framebuffer edits, renders or saved imagery. The nominal 1920
by 1080 white-edge score is the same nearest projected segment metric as
setup/targets/validate.py, but uses the actual 130 mm post-T1 paint.
"""
import argparse
from collections import defaultdict
from hashlib import sha256
from pathlib import Path
import sys

import numpy as np
from pxr import UsdGeom

if __package__:
    from . import author as au, shape as sh, sweep
else:
    import author as au
    import shape as sh
    import sweep

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT/"setup/targets/candidates"))
import assess
import candidate as cam
import raised
import fit_raised


require = sh.require
RAISED = "54695540b0fcc2645a5efc65ea16be1f662934dd6c7ae4475b45ac74f6c4d184"
ROAD = "31ad8c3e219486a1a3c9d5422a8bfcae3b73cbcc952cd313166e684087157b33"
FROZEN_SHAPE = "d0a598944514cce8368bba0628f243584e36862bff399c0eb73963d5f7641061"


def curves(src, dst):
    """Use true native layer points for both sides of all three strips."""
    pieces = defaultdict(list)
    untouched, drift = 0, 0.
    for mesh, finish in au.batches(src, au.PAINT, {"ROADPAINT", "RUNOFF"}):
        changed = UsdGeom.Mesh.Get(dst, mesh.GetPath())
        a, b = [np.asarray(m.GetPointsAttr().Get()) for m in (mesh, changed)]
        js = np.flatnonzero((a[:, 0] > 670.) & (a[:, 0] < 723.) &
                            (a[:, 1] > -94.) & (a[:, 1] < -28.))
        s, d, _ = sh.station(a[js, :2])
        keep = (s > 746.01) & (s < 821.99) & (d > -.14) & (d < 4.18)
        s, d, js = s[keep], d[keep], js[keep]
        if not len(s):
            continue
        h = a[js, 2]-sh.ground(a[js, :2])[0]
        moved_h = b[js, 2]-sh.ground(b[js, :2])[0]
        drift = max(drift, np.max(abs(h-moved_h)))
        if finish == "RUNOFF":
            kind, i = "mat", ((d > 2.2) & (s < 751.)) | (abs(d-sh.old_mat(s)) < .001)
            second, j = "mat_inner", abs(d-.45) < .001
        elif np.allclose(h, .003, rtol=0, atol=.00001):
            kind, i = "edge", abs(d+.13) < .001
            second, j = "edge_outer", abs(d) < .001
        else:
            # Top of the outside vertical wall, not the buried foot.
            kind, i = "block", abs(h-.046) < .00001
            second, j = "block_inner", abs(h-.004) < .00001
            fixed = js[(s >= sh.LIP) & (s <= sh.START) & (d > -.001) & (d < .314)]
            require(np.array_equal(a[fixed], b[fixed]), "Moved contact shelf")
            untouched += len(fixed)
        pieces[kind].append(np.c_[s[i], a[js[i]], b[js[i]]])
        pieces[second].append(np.c_[s[j], a[js[j]], b[js[j]]])
    require(untouched > 90 and drift < 1.e-6, "Missing or altered contact profile")
    print(f"{untouched} fixed inner kerb vertices; relief drift ≤ {drift*1e6:.3f} μm")
    out = {}
    for key, batches in pieces.items():
        p = np.vstack(batches)
        _, idx = np.unique(np.round(p[:, 0], 3), return_index=True)
        s = p[idx, 0]
        require(s.min() < 748. and s.max() > 819. and np.max(np.diff(s)) < .501,
                "Contour break: "+key)
        out[key] = (s, p[idx, 1:4], p[idx, 4:7])
    # Continue along the unchanged lane for the distant clicks. The prior
    # validator used 220 mm even after the painted taper ended at s716.
    require(sha256((cam.HERE.parent/"road.npz").read_bytes()).hexdigest() == ROAD, "Wrong road")
    view = assess.v.View(cam.HERE.parent, assess.CACHE)
    l, r = view.edge.values()
    st = np.array([k/2 for k in range(-760, 2401) if not
                   ((k < 1160 or k > 1960) and k % 2) and not (-388 <= k <= 600 and k % 4)])
    require(len(st) == len(l) and st[1020] > 716, "Unexpected native grid")
    p = l + .09*assess.v.unit(l-r)
    si, native, moved = out["edge"]
    idx = np.searchsorted(st, np.rint(2*si)/2)
    # The coarse grid interpolates Z linearly across a graded road. True
    # paint evaluates the local grade at each vertex: up to 0.91 mm apart.
    require(np.max(abs(p[idx, :2]-native[:, :2])) < .0001 and
            np.max(abs(p[idx, 2]-native[:, 2])) < .001,
            "Grid and true edge disagree")
    p[idx] = native
    q = p.copy()
    q[idx] = moved
    out["full"] = tuple(part[1020:1510] for part in (st, p, q))
    return out


def sections(paths):
    """Intersect the authored mesh polylines with transverse XY sections."""
    s = np.linspace(753., 813., 6001)
    p, left, half = sh.road(s)
    def sample(key, k):
        stations, path = paths[key][0], paths[key][k]
        i = np.searchsorted(stations, s)
        a, step = path[i-1], path[i]-path[i-1]
        u = sh.cross(p-a[:, :2], left)/sh.cross(step[:, :2], left)
        require(u.min() >= -.001 and u.max() <= 1.001, "Cross-section mismatch: "+key)
        at = a+step*u[:, None]
        d = ((at[:, :2]-p)*left).sum(1)/(left*left).sum(1)-half
        return d, at[:, 2]-sh.ground(at[:, :2])[0]
    for number, label in ((1, "native"), (2, "wider")):
        x = {key: sample(key, number) for key in paths if key != "full"}
        width = x["edge_outer"][0]-x["edge"][0]
        seam = x["block_inner"][0]-x["edge_outer"][0]
        lift = x["block_inner"][1]-x["edge_outer"][1]
        overlap = x["block"][0]-x["mat_inner"][0]
        clearance = x["mat_inner"][0]-x["edge_outer"][0]
        reveal = x["mat"][0]-x["block"][0]
        require(np.max(abs(width-.13)) < .0001 and np.max(abs(seam)) < .002 and
                np.max(abs(lift-.001)) < .0001 and np.min(overlap) > .119 and
                np.min(clearance) > .075 and np.min(reveal) > 1.6, "Bad strip alignment")
        def limits(a):
            return f"{a.min()*1000:.3f}..{a.max()*1000:.3f}"
        print(f"{label}, mm: paint {limits(width)}, seam {limits(seam)}, lift {limits(lift)},"
              f" underlap {limits(overlap)}, white/green {limits(clearance)},"
              f" green reveal {limits(reveal)}")


class Lens:
    def __init__(self, mode, prefix=""):
        self.mode = mode
        rows = (raised.build(cam.source()) if mode == "raised"
                else cam.build(cam.source(), "zoom"))
        expected = RAISED if mode == "raised" else assess.FROZEN["zoom"]
        require(sha256(cam.as_bytes(rows)).hexdigest() == expected, "Changed camera")
        self.eye = cam.vec(rows, prefix+"eye")
        self.x, self.y, self.z = cam.basis(rows, prefix)
        self.f = np.array([float(r["focal_px"]) for r in rows])

    def project(self, frame, points):
        p = points-self.eye[frame]
        depth = p @ self.z[frame]
        xy = np.stack((self.x[frame], -self.y[frame]), axis=1)
        visible = depth > 1.
        return np.array([960., 540.]) + (p[visible] @ xy)*(self.f[frame]/depth[visible])[:, None]

    def extent(self, corners):
        """Conservative hull/frustum test; this is not a visibility render."""
        flat = corners.reshape(-1, 3)
        hits = []
        for n in range(590, 1046):
            p = flat-self.eye[n]
            z = p @ self.z[n]
            a = (p @ self.x[n])*self.f[n]
            b = (p @ self.y[n])*self.f[n]
            inside = np.ones(len(corners), bool)
            for q in (z-.05, 960*z+a, 960*z-a, 540*z+b, 540*z-b):
                inside &= (q.reshape(-1, 6) >= 0.).any(1)
                if not inside.any():
                    break
            if inside.any():
                hits.append(n)
        return hits


def nearest(path, point):
    a, d = path[:-1], np.diff(path, axis=0)
    weight = np.clip(((point-a)*d).sum(1)/(d*d).sum(1), 0., 1.)
    return np.min(np.linalg.norm(a+weight[:, None]*d-point, axis=1))


def cross_at(path, scan, axis):
    x, y = path[:, axis], path[:, 1-axis]
    hits = np.flatnonzero((x[1:] > scan) != (x[:-1] > scan))
    require(len(hits) == 1, f"Scan {scan} has {len(hits)} hits in native crop")
    i = hits[0]
    return float(y[i]+(y[i+1]-y[i])*(scan-x[i])/(x[i+1]-x[i]))


def summary(label, errors):
    d = np.asarray(errors, float)
    fn = lambda q: "→".join(f"{t:.2f}" for t in q)
    print(f"{label}: n={len(d)}, median {fn(np.median(d, 0))}, "
          f"RMS {fn(np.sqrt(np.mean(d*d, 0)))}, p90 {fn(np.percentile(d,90,axis=0))}, "
          f"worst {fn(d.max(0))}, better/same/worse "
          f"{(d[:,1] < d[:,0]-1e-5).sum()}/"
          f"{(abs(d[:,1]-d[:,0]) <= 1e-5).sum()}/{(d[:,1] > d[:,0]+1e-5).sum()}")


def white(lens, paths, verbose):
    fresh = assess.read(cam.HERE/"raised-reserved.csv")
    old = assess.read(cam.HERE/"reserved.csv")
    fitted = assess.read(cam.HERE/"training.csv")+list(fit_raised.extra_paint())
    withheld = assess.read(cam.HERE.parent/"withheld.csv")
    require(not ({r[0] for r in fitted} & {r[0] for r in fresh+old}), "Split overlap")
    pooled = []
    for key, clicks in (("calibration", fitted), ("reserved", old),
                        ("withheld", withheld), ("fresh", fresh)):
        errors = []
        for n, _, name, point in clicks:
            if 720 <= n < 960 and name == "edgeL":
                distances = [nearest(lens.project(n, path), point) for path in paths["full"][1:]]
                errors.append(distances)
                if key != "calibration":
                    pooled.append(distances)
                if verbose:
                    print(key, n, point.tolist(), np.round(distances, 2))
        summary(key+" edgeL", errors)
    summary("all held edgeL", pooled)
    for key in ("edge", "block", "mat"):
        xy = [lens.project(820, p) for p in paths[key][1:]]
        print(f"f820 {key} u at v=511,540,578,636,674,703")
        for path in xy:
            print(np.round([cross_at(path, y, 1) for y in (511,540,578,636,674,703)], 1))


def frame_at(stream, n):
    import cv2
    current = int(stream.get(cv2.CAP_PROP_POS_FRAMES))
    require(current <= n, "Read frames in order")
    for _ in range(current, n):
        require(stream.grab(), "Truncated clip")
    ok, rgb = stream.read()
    require(ok and rgb.shape == (1080, 1920, 3)
            and int(stream.get(cv2.CAP_PROP_POS_FRAMES)) == n+1, "Wrong frame")
    return rgb.astype(np.int16).transpose(2, 0, 1)


def clip_readings(clip):
    """Fixed image-only gates. No mesh or projected coordinate as input."""
    import cv2
    cv2.setNumThreads(1)
    stream = cv2.VideoCapture(str(clip), cv2.CAP_FFMPEG, [cv2.CAP_PROP_N_THREADS, 1])
    require(stream.isOpened() and abs(stream.get(cv2.CAP_PROP_FPS)-50) < 1e-6 and
            stream.set(cv2.CAP_PROP_POS_FRAMES, 702), "Expected 50 fps reference")
    obs = []
    # S3 approach crop: clear alternating white/red band and green strip.
    for n, row in ((702, 483), (707, 453), (711, 431), (715, 411), (719, 396)):
        b, g, r = frame_at(stream, n)
        for x in (3, 40, 80, 120, 160, 200, 240):
            y = row+int(.31*x)
            span = r[y-12:y+39, x-2:x+3].mean(1)
            bright = np.flatnonzero(span > 134)+y-12
            require(len(bright) >= 12, "S3 bright-band read failed")
            green = (g-b > 10) & (g-r > 0)
            stripe = np.flatnonzero(green[y+10:y+105, x-1:x+2].sum(1) >= 2)+y+10
            require(len(stripe) >= 15, "S3 runoff read failed")
            for kind, v in (("edge", bright[0]), ("block", bright[-1]), ("mat", stripe[-1])):
                obs.append(("S3", n, kind, x, v))
    # Outer red shoulder tips. Image ROIs stop before occluders/other markings.
    # The first eight are post-freeze frames; no projection-error pruning.
    rois = [(732,1200,490,710), (767,1020,482,624), (782,1100,506,735),
            (803,1320,475,749), (823,1360,417,682), (841,1000,405,608),
            (852,730,412,618), (863,330,442,565),
            (800,1300,490,760), (820,1390,422,681), (838,1060,402,625)]
    for n, left, top, bottom in sorted(rois):
        b, g, r = frame_at(stream, n)
        red = (r > g+42) & (r > b+21) & (r > 108)
        green = (g-b > 15) & (g-r > 0)
        _, labels, boxes, _ = cv2.connectedComponentsWithStats(red.astype(np.uint8))
        subset = "S4 used" if n in (800, 820, 838) else "S4 fresh"
        for j, (x, y, w, h, area) in enumerate(boxes):
            if not (x >= left and top <= y <= bottom and 48 <= w <= 300 and
                    h <= 36 and area >= 100 and x+w < 1917):
                continue
            tip = x+w-2
            row = y+int(np.median(np.where(labels[y:y+h, tip:tip+2] == j)[0]))
            obs.append((subset, n, "block", tip, row))
            xx = np.flatnonzero(green[row-1:row+2, tip:].sum(0) > 1)+tip
            if len(xx) >= 25 and xx[-1] < 1915:
                obs.append((subset, n, "mat", xx[-1], row))
    stream.release()
    return obs


def image_score(lens, paths, obs):
    report = defaultdict(list)
    approach = defaultdict(dict)
    for group, n, kind, x, y in obs:
        axis = int(group != "S3")
        scan, ref = (y, x) if axis else (x, y)
        vals = [cross_at(lens.project(n, p), scan, axis) for p in paths[kind][1:]]
        report[group+" "+kind].append(abs(np.array(vals)-ref))
        if not axis:
            approach[n, x][kind] = np.array([ref, *vals])
    for key, marks in approach.items():
        if key == (719, 120):
            for part, y in marks.items():
                print(f"f719 {part} v at u=120, source/native/wider", np.round(y, 1))
        for name, a, b in (("band width", "edge", "block"), ("green width", "block", "mat")):
            width = marks[b]-marks[a]
            report["S3 "+name].append(abs(width[1:]-width[0]))
    for key in sorted(report):
        summary(key, report[key])


def surroundings(src, poly):
    from scipy.spatial import ConvexHull
    groups = defaultdict(list)
    for parent in (au.ROAD, au.PAINT):
        for m, finish in au.batches(src, parent, {"TURF", "RUNOFF", "ROADPAINT"}):
            if finish == "ROADPAINT" and not np.allclose(
                    np.asarray(m.GetDisplayColorAttr().Get())[0], [.175, .190, .215]):
                continue
            if finish == "RUNOFF" and parent == au.PAINT:
                continue
            p = np.asarray(m.GetPointsAttr().Get())[:, :2]
            if finish == "RUNOFF":
                _, d, _ = sh.station(p)
                # Circuit green is discontinuous across the whole lane.
                groups["left underlay"].append(p[d > -2])
                groups["right underlay"].append(p[d <= -2])
            else:
                groups["grey panels" if finish == "ROADPAINT" else "turf"].append(p)
    for title, points in groups.items():
        h = ConvexHull(np.vstack(points)).equations
        # Any separating plane certifies clearance from the entire convex hull.
        d = (poly[:, :, :2]@h[:, :2].T+h[:, 2]).min(1).max(1)
        require(np.min(d) > .20, "New overlap: "+title)
        print(f"{title} XY gap bound {d.min():.3f} m")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True, help="Local crop Native.usda")
    parser.add_argument("--out", type=Path, required=True, help="Reopened crop edit folder")
    parser.add_argument("--clip", type=Path, help="Optional ../bahrain/reference/clip.mp4")
    parser.add_argument("--verbose", action="store_true")
    args = parser.parse_args()
    src, dst = au.open_stage(args.source), au.open_stage(args.out/au.ENTRY)
    require(src.GetPrimAtPath(au.ROOT).GetAttribute("test:mode") and
            sha256(Path(sh.__file__).read_bytes()).hexdigest() == FROZEN_SHAPE,
            "Use the unchanged study shape and the local native crop fixture")
    pairs = curves(src, dst)
    sections(pairs)
    poly, _ = sweep.hulls(src, dst, 3)
    surroundings(src, poly)
    obs = clip_readings(args.clip) if args.clip else None
    for mode in ("zoom", "raised"):
        lens = Lens(mode)
        print("Fixed "+mode)
        white(lens, pairs, args.verbose)
        if obs:
            image_score(lens, pairs, obs)
        samples = [set(lens.extent(poly))]
        for prefix in ("open_", "close_"):
            samples.append(set(Lens(mode, prefix).extent(poly)))
        coverage = set.union(*samples)
        for a, b in ((590, 719), (720, 959), (960, 1045)):
            hit = sorted(coverage & set(range(a, b+1)))
            print(f"{a}:{b}, touched frustums {len(hit)}", (hit[0],hit[-1]) if hit else "-")


if __name__ == "__main__":
    main()
