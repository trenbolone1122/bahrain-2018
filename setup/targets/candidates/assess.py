"""Read-only CPU comparison. Use --usd for optional USD round trips in a private temporary directory."""
import argparse
from collections import defaultdict
from copy import copy
import csv
from hashlib import sha256
from itertools import combinations
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import numpy as np

import candidate as c

sys.path.insert(0, str(c.HERE.parent))
import validate as v

FROZEN = {
    "base": c.SOURCE_SHA,
    "point": "cb1ed5a3a7a59320995af2f07c40bf7f8cc0e4ed0544eb577e1e23c5901ff28a",
    "zoom": "27bae6e5479f0def1013922a6658cdf32fd970bba718d4ef346cc23b13cea432",
}
CACHE = c.HERE.parents[1]/"records"/"physfit02"/"projection.npz"
CACHE_SHA = "d9f15c742ca14154bd25b501010a24aade60d166cef590b287a4ee8437e5cda2"
RESERVED = {754,772,793,811,827,847,856,874,883,897,906,916,924,935,946,957}


def read(path):
    with path.open(newline="") as f:
        return [(int(r["frame"]), int(r["car"]), r["feature"],
                 np.array([int(r["u_px"]), int(r["v_px"])])) for r in csv.DictReader(f)]


def usd_test(data):
    import camera_layer
    from pxr import Usd, UsdGeom
    with TemporaryDirectory(dir=c.HERE) as d:
        csv_path = Path(d)/"alt.csv"
        with csv_path.open("xb") as f:
            f.write(data)
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.Xform.Define(stage, "/World")
        camera_layer.write(stage, csv_path)
        layer = str(Path(d)/"shot.usdc")
        assert stage.GetRootLayer().Export(layer)
        check = Usd.Stage.Open(layer)
        camera_layer.verify(check, csv_path)
        cam = check.GetPrimAtPath(camera_layer.PATH)
        shot = cam.GetAttribute("bh:shot")
        assert len(shot.GetTimeSamples()) == 1094*3+8
        for i, cut in enumerate((306, 492, 720, 960), start=1):
            assert shot.Get(cut-.500001) == "S"+str(i)
            assert shot.Get(cut-.5) == "S"+str(i+1)


def evaluate(views, obs):
    """Metric -> (label, [base, point, zoom]) rows. No model-dependent visibility pruning."""
    errors, paired, wheels = defaultdict(list), defaultdict(list), defaultdict(dict)
    for n, car, name, ref in obs:
        pred = np.array([view.mark(n, car, name, ref) for view in views])
        delta = pred - ref
        assert np.isfinite(delta).all()
        label = f"f{n} #{car} {name} ({ref[0]}, {ref[1]})"
        dist = np.linalg.norm(delta, axis=1)
        if car:
            errors["cars"].append((label, dist))
            paired[n, name].append((car, delta))
            if name in ("capFR", "capRR"):
                wheels[n, car][name] = (ref, pred)
        elif name.startswith("edge"):
            errors["paint"].append((label, dist))
            errors[name].append((label, dist))
    for (n, name), marks in paired.items():
        for (a, x), (b, y) in combinations(marks, 2):
            errors["pairs"].append((f"f{n} #{a} vs #{b} {name}", np.linalg.norm(x-y, axis=1)))
    for (n, car), pair in wheels.items():
        if len(pair) != 2:
            continue
        (a, x), (b, y) = pair["capFR"], pair["capRR"]
        e = np.linalg.norm(x-y, axis=1)/np.linalg.norm(a-b)-1
        errors["wb_pct"].append((f"f{n} #{car}", np.abs(e)*100))
    return errors


def boards(views):
    """Ancillary background stress only; historical artwork was itself camera-fitted."""
    with (c.HERE/"boards.csv").open(newline="") as f:
        for row in csv.DictReader(f):
            n = int(row["frame"])
            ref = np.array([float(row[k+"_px"]) for k in "uv"])
            world = np.array([float(row[k+"_m"]) for k in "xyz"])
            p = np.array([view.px(n, world) for view in views])
            label = f"f{n} {row['line']} index {row['word_index']}"
            yield label, np.linalg.norm(p-ref, axis=1)


def show(name, values, details=False):
    labels, data = zip(*values)
    data = np.array(data)
    cells = ["%5.1f %5.1f %5.1f" % tuple(np.percentile(x, [50,90,100])) for x in data.T]
    print(f" {name:9} {len(data):3}  " + "   ".join(cells))
    diff = data[:, 2]-data[:, 0]
    against = f"{labels[diff.argmax()]} ({diff.max():+.2f})" if diff.max() > 0 else "none"
    print(f"   zoom: {sum(diff < 0)}/{len(diff)} better, {sum(diff>0)} worse; largest regression: "
          f"{against}; worst remaining: {labels[data[:,2].argmax()]}")
    if details:
        for label, (base, point, zoom) in values:
            print(f"   {label:40} {base:8.2f} {point:8.2f} {zoom:8.2f}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cache", type=Path, default=CACHE, help="Path to the unaltered physfit02 projection cache")
    parser.add_argument("--details", action="store_true")
    parser.add_argument("--timing", action="store_true")
    parser.add_argument("--usd", action="store_true")
    args = parser.parse_args()
    if sha256(args.cache.read_bytes()).hexdigest() != CACHE_SHA:
        raise ValueError("expected original physfit02 projection.npz")
    rows = c.source()
    views = [v.View(c.HERE.parent, args.cache)]
    for variant in c.VARIANTS:
        out = c.build(rows, variant)
        c.verify(rows, out, variant)
        data = c.as_bytes(out)
        if sha256(data).hexdigest() != FROZEN[variant]:
            raise ValueError("camera controls differ from frozen result")
        if args.usd:
            usd_test(data)
        view = copy(views[0])
        # Same eye, world points, clocks, surface, and car poses. Only new optics.
        view.x, view.y, view.z = c.basis(out)
        view.f = np.array([float(r["focal_px"]) for r in out])
        views.append(view)
    legacy = read(c.HERE.parent/"withheld.csv")
    train, reserve = (read(c.HERE/x) for x in ("training.csv","reserved.csv"))
    assert not {x[0] for x in train+legacy} & RESERVED
    assert {x[0] for x in reserve} == RESERVED
    for label, obs in (("training S4", train), ("legacy all", legacy),
                       ("legacy S4", [x for x in legacy if 720<=x[0]<960]),
                       ("reserved S4", reserve),
                       ("reserved f847+", [x for x in reserve if x[0]>=847])):
        print(f"\n{label}: {len(obs)} readings. Median, p90, maximum in px (wb_pct in %)")
        print("                N     base               point               zoom")
        for kind, values in evaluate(views, obs).items():
            show(kind, values, args.details and label in ("legacy S4","reserved S4"))
    print("\nAncillary: approximate sponsor centres (px). Not part of the reserved metric.")
    show("boards", list(boards(views)), args.details)
    if args.timing:
        for name, view in zip(FROZEN, views):
            print("\n", name)
            v.timing(view)


if __name__ == "__main__":
    main()
