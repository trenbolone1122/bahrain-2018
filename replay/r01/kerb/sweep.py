"""Conservative swept XY exclusion check for the stationary shoulder.

Each modified triangle is bounded by the convex hull of its before/after
corners. Compare that entire hull (including the unmodified vertices of a
partly changed face) with each successive pair of wheel frames. This bound is
stricter than just checking the simulated point of contact, or a frame centre.
"""
import argparse
import csv
from hashlib import sha256
import json
from pathlib import Path
import sys

import numpy as np
from pxr import UsdGeom

if __package__:
    from . import author as au, shape as sh
else:
    import author as au
    import shape as sh

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from replay.r01.traffic.source import FIELD, samples


CACHE = ROOT/"setup/records/physfit02"
CORNERS = ("FL", "FR", "RL", "RR")
# 675 mm wet diameter and nominal dry/wet section 372/456, plus 4 mm
# axial and 4.5 mm radial allowance (labels and moulding included).
R = .342
HALF = np.array([.190, .190, .232, .232])
CAP = .50
require = sh.require


def hulls(src, dst, dims=2):
    pieces, labels = [], []
    for old, finish in au.batches(src, au.PAINT, {"ROADPAINT", "RUNOFF"}):
        new = UsdGeom.Mesh.Get(dst, old.GetPath())
        a, b = [np.asarray(m.GetPointsAttr().Get()) for m in (old, new)]
        an, bn = [np.asarray(m.GetNormalsAttr().Get()) for m in (old, new)]
        changed = ((a != b) | (an != bn)).any(1)
        for key in ("st", "st1", "st2"):
            x, y = [np.asarray(au.uvs(m, key).Get()) for m in (old, new)]
            changed |= (x != y).any(1)
        if not changed.any():
            continue
        tri = au.faces(old)
        idx = tri[changed[tri].any(1)]
        pieces.append(np.concatenate((a[idx, :dims], b[idx, :dims]), axis=1))
        labels.extend([au.identified(a, finish)[0]]*len(idx))
    for m in dst.GetPrimAtPath(au.ROAD+"/Geometry").GetChildren():
        if m.GetName().startswith(au.PREFIX):
            mesh = UsdGeom.Mesh(m)
            xy = np.asarray(mesh.GetPointsAttr().Get())[au.faces(mesh), :dims]
            pieces.append(np.tile(xy, (1, 2, 1)))
            labels.extend(["support"]*len(xy))
    poly = np.vstack(pieces).astype(float)
    require(len(poly) == 192+1670+832+190, "Changed-triangle coverage mismatch")
    return poly, np.asarray(labels)


def rotate(q, v):
    u = 2*np.cross(q[..., :3], v)
    return v + q[..., 3:]*u + np.cross(q[..., :3], u)


def reach(car):
    """Bound every solved hub, not just one interpolated jounce estimate.

    Newton's two rigid wishbones pivot at the midpoints of the inboard
    pickups. In any pose, take 40:60 weighted means P of those pickups
    and B of the corresponding upper and lower outboard ball joints.
    |B-P| <= weighted sum of arm radii, and |hub-B| is constant on the
    rigid upright. A ball about P with the sum of both distances contains
    *every* hub pose. Check PhysX's simpler full Z-travel line as well.
    """
    weights = np.array([.4, .6])
    pivots, radii = [], []
    for corner in CORNERS:
        wheel = car["wheels"][corner]
        hub = np.array(wheel["center_m"])
        links = wheel["links"][:4]
        require([l["name"] for l in links] == [
            "UpperForward", "UpperAft", "LowerForward", "LowerAft"], "Link order")
        starts = np.array([l["in_m"] for l in links]).reshape(2, 2, 3).mean(1)
        ends = np.array([l["out_m"] for l in links])
        require(np.array_equal(ends[::2], ends[1::2]), "Not a rigid wishbone")
        ends = ends[::2]
        pivot = weights @ starts
        arm = weights @ np.linalg.norm(ends-starts, axis=1)
        radius = arm + np.linalg.norm(hub-weights@ends)
        for dz in car["limits"]["compression_m"]:
            require(np.linalg.norm(hub + [0., 0., dz]-pivot) < radius, "PhysX overreach")
        pivots.append(pivot)
        radii.append(radius)
    return np.stack(pivots), float(max(radii))


def principal(race=None, links=None):
    if race or links:
        require(race is not None and links is not None, "Supply both full caches or neither")
        with np.load(race, allow_pickle=False) as q, np.load(links, allow_pickle=False) as a:
            require(q["car"].tolist() == [44, 14, 31, 27] and a["corners_solved"].all()
                    and np.array_equal(q["time"], a["time"]) and np.array_equal(q["car"], a["car"])
                    and tuple(q["wheel"]) == tuple(a["wheel"]) == CORNERS, "Cache mismatch")
            for label, hubs in (("PhysX", q["wheel_pos"]), ("Newton", a["upright_pos_world"])):
                for j, number in enumerate(q["car"]):
                    yield int(number), q["time"], hubs[:, j], None, .010, label
        return
    # The compact local audit cache has 120 Hz chassis poses, no corner poses.
    # First use an all-joint bound independent of compression and steering.
    # Then report a 30 Hz suspension approximation, not exact data.
    for file, digest in (
        ("projection.npz", "d9f15c742ca14154bd25b501010a24aade60d166cef590b287a4ee8437e5cda2"),
        ("driver.npz", "0439db26ed8de82607ef21a91b936a8770458280e8a9d647cf7da80635eb8fba"),
    ):
        require(sha256((CACHE/file).read_bytes()).hexdigest() == digest, "Different audit cache")
    cars = {v["number"]: v for v in json.loads((ROOT/"cars/manifest.json").read_text()).values()}
    receipt = json.loads((CACHE.parent/"linksrace01/receipt.json").read_text())
    tol = receipt["audit_summary"]
    require(receipt["ok"] and tol["passed"] and tol["frames"] == 2719
            and tol["max_joint_error_mm"] < .5 and tol["max_length_error_mm"] < .5,
            "Unverified linkage solver tolerance")
    with np.load(CACHE/"projection.npz") as q, np.load(CACHE/"driver.npz") as drive:
        t = q["time"]
        require(q["car"].tolist() == tol["cars"] and list(CORNERS) == tol["corners_solved"],
                "Newton and PhysX identity mismatch")
        for j, number in enumerate(q["car"]):
            pivots, radius = reach(cars[number])
            attitude = sh.unit(q["quat"][:, j].astype(float))
            angle = 2*np.arccos(abs(dot(attitude[1:], attitude[:-1])).clip(0, 1))
            # Curvature allowance for the rotated inboard pivot between ticks.
            sag = np.linalg.norm(pivots, axis=1).max()*angle.max()**2/8
            require(sag < .001, "Large pivot rotation")
            world = q["asset_pos"][:, j, None]+rotate(attitude[:, None], pivots)
            # Includes both joint gaps, sub-tick curvature and CSV/FP error.
            yield int(number), t, world, None, radius+.010, "all-joint-reach"
            wheels = cars[number]["wheels"]
            loc = np.array([wheels[k]["center_m"] for k in CORNERS])
            body = np.repeat(loc[None], len(t), axis=0)
            for k in range(4):
                body[:, k, 2] += np.interp(t, drive["time"], drive["compression"][:, j, k])
            hubs = q["asset_pos"][:, j, None]+rotate(q["quat"][:, j, None], body)
            yield int(number), t, hubs, None, .040, "audit-proxy"


def native(t, executable):
    # Traffic authors bh::pose directly at the first and last shutter
    # boundaries too. Include all ten extra times and even the inactive cuts.
    with (ROOT/"setup/targets/cameras.csv").open(newline="") as f:
        rows = list(csv.DictReader(f))
    cuts = [0]+[i for i in range(1, len(rows))
                if rows[i-1]["shot"] != rows[i]["shot"]]+[len(rows)]
    bounds = [float(rows[i]["time"])+sign*.5*float(rows[i]["shutter"])
              for a, b in zip(cuts, cuts[1:]) for i, sign in ((a, -1), (b-1, 1))]
    t = np.unique(np.r_[t, bounds])
    require(len(t) == 2729, "Unexpected traffic clock")

    def arc(matrix):
        # Frobenius distance between two rotations is sqrt(8)*sin(angle/2).
        d = np.linalg.norm(np.diff(matrix, axis=0), axis=(-2, -1))
        return 2*np.arcsin(d/np.sqrt(8.)) + 1.e-5

    for number in FIELD:
        data = samples(number, t, executable)
        rot, pos = data["matrix"][:, :, :3], data["matrix"][:, None, :, 3]
        apply = lambda v: np.einsum("nij,nwj->nwi", rot, v)
        hubs = pos+apply(data["hub"])
        axis = sh.unit(apply(data["axes"][:, :, :, 1]))
        # Upright and parent orientations interpolate separately. Add the
        # two angular distances, even if they partly cancel in world space.
        body = arc(rot)[:, None]
        angular = body+arc(data["axes"])
        local = data["hub"] + [3.725, 0., 0.]
        radius = np.linalg.norm(local, axis=-1).max()
        chord = np.linalg.norm(np.diff(local, axis=0), axis=-1)
        require((radius*body**2/8 + body*chord/4).max() < .001 and angular.max() < .025,
                "Unbounded traffic interpolation")
        # Include inactive extrapolations as well. The real tangent correction
        # is <45 mm along the near-vertical ground normal. Subtract the entire
        # 45 mm in XY anyway, plus 5 mm for source and interpolation error.
        yield number, t, hubs, (axis, angular), .050, "native"


def dot(a, b):
    return (a*b).sum(axis=-1)


class Guard:
    def __init__(self, poly, labels):
        self.poly = poly
        self.labels = labels
        self.centres = poly.mean(1)
        self.radii = np.linalg.norm(poly-self.centres[:, None], axis=2).max(1)
        self.s, _, left = sh.station(self.centres)
        self.left = sh.unit(left)
        self.low = self.centres.min(0)-5.
        self.high = self.centres.max(0)+5.
        require(self.radii.max() < 2.75, "Increase broad-phase margin")

    def check(self, number, t, xyz, lateral, margin, source):
        require(len(t) == (2729 if source == "native" else 2719)
                and np.all(np.diff(t) > 0) and np.diff(t).max() < 1/120+1.e-7 and
                xyz.shape == (len(t), 4, 3) and np.isfinite(xyz).all(), "Unexpected wheel stream")
        p = xyz[:, :, :2]
        mid = (p[1:]+p[:-1])*.5
        step = np.linalg.norm(p[1:]-p[:-1], axis=-1)
        require(step.max() < .85, "Unexpected wheel step")
        require(self.radii.max()+np.hypot(R, HALF.max())+margin+CAP+step.max()/2 < 5.,
                "Broaden bounds before testing")
        row, wheel = np.where(((mid >= self.low) & (mid <= self.high)).all(2))
        result = dict(car=number, source=source, lower_m=CAP, compared_pairs=0)
        for start in range(0, len(row), 128):
            j, w = row[start:start+128], wheel[start:start+128]
            # Circular rejection only discards pairs independently certified
            # to be >= CAP apart even for the fastest hub and largest tyre.
            r = np.hypot(R, HALF[w]) + margin + CAP + step[j, w]/2
            diff = self.centres[None]-mid[j, w, None]
            chosen, f = np.where(dot(diff, diff) < (r[:, None]+self.radii[None])**2)
            if not len(f):
                continue
            result["compared_pairs"] += int(len(f))
            j, w = j[chosen], w[chosen]
            a, b = p[j, w], p[j+1, w]
            poly = self.poly[f]
            delta = self.centres[f]-mid[j, w]
            radial = delta/np.linalg.norm(delta, axis=1, keepdims=True).clip(1e-10)
            directions = np.stack((self.left[f], radial), axis=1)
            tiny = np.linalg.norm(directions[:, 1], axis=1) < .999
            directions[tiny, 1] = directions[tiny, 0]
            # Along either separating axis, all convex combinations have a
            # support value bounded by extrema at the six triangle vertices.
            low = np.einsum("nki,nfi->nkf", directions, poly).min(2)
            high = np.maximum(dot(a[:, None], directions), dot(b[:, None], directions))
            full = np.hypot(R, HALF[w])[:, None]
            if lateral is None:
                support = full  # all possible camber, steer and spin angles
            else:
                axes, travel = lateral
                u, v = axes[j, w], axes[j+1, w]
                def cylinder(axis):
                    z = np.clip(abs(dot(axis[:, None, :2], directions)), 0., 1.)
                    return HALF[w, None]*z+R*np.sqrt(1.-z*z)
                # A full section cylinder, including the sidewall. Enlarge for
                # all intermediate orientations along the short arc.
                extra = full*travel[j, w, None]
                support = np.minimum(full, np.maximum(cylinder(u), cylinder(v))+extra)
            bound = (low-high-support-margin).max(1)
            k = np.argmin(bound)
            if bound[k] < result["lower_m"]:
                result.update(lower_m=float(bound[k]), part=self.labels[f[k]].item(),
                              station_m=round(float(self.s[f[k]]), 3), corner=CORNERS[w[k]],
                              time_s=round(float(t[j[k]]), 5))
        require(result["lower_m"] > .010, "No guarded clearance: "+str(result))
        return result


def audit(source, out, race=None, links=None, pose=None):
    probe = Guard(*hulls(au.open_stage(source), au.open_stage(out/au.ENTRY)))
    records, times = [], None
    for info in principal(race, links):
        records.append(probe.check(*info))
        times = info[1]
    require(times is not None, "No principal streams")
    for info in native(times, pose):
        records.append(probe.check(*info))
    require(len(set(item["car"] for item in records)) == 14, "Incomplete field")
    return records


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--race", type=Path)
    parser.add_argument("--links", type=Path)
    parser.add_argument("--pose", type=Path)
    args = parser.parse_args()
    for row in audit(**vars(args)):
        print(json.dumps(row, sort_keys=True))
