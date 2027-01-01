"""S5 read-only grade, stripe and contact check. No USD or render dependencies."""
import argparse
import csv
import importlib.util
import os
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np

HERE = Path(__file__).resolve().parent
B = HERE.parents[2]
sys.path.insert(0, str(B / "setup/targets"))
from validate import View, HERE as TARGETS

MARKS = (960, 985, 1017, 1045, 1070, 1093)
FIRST, WIPE, END = 960, 1071, 1094


def road_and_paths(binary):
    def measure(prog):
        data = np.frombuffer(subprocess.check_output([prog]), dtype=np.float64)
        n = (1360-900)*8+1
        return data[:n*20].reshape(n, 20), data[n*20:].reshape(-1, 8)
    if binary:
        return measure(binary.resolve())
    a = B / "apex"
    with tempfile.TemporaryDirectory(dir=HERE) as temp:
        exe = Path(temp) / "measure"
        subprocess.run([os.environ.get("CXX", "c++"), "-std=c++17", "-O2", "-pipe",
                        "-ffp-contract=off", "-I"+str(a), HERE / "measure.cpp",
                        a / "bh_motion.cpp", a / "bh_camera.cpp", "-o", exe],
                       env=dict(os.environ, TMPDIR=temp), check=True)
        return measure(exe)


def frames(path):
    cmd = ["ffmpeg", "-v", "error", "-threads", "1", "-ss", "19.2", "-i", str(path),
           "-an", "-frames:v", str(END-FIRST), "-f", "rawvideo", "-pix_fmt", "rgb24",
           "-threads", "1", "-"]
    with subprocess.Popen(cmd, stdout=subprocess.PIPE) as stream:
        for n in range(FIRST, END):
            block = stream.stdout.read(1920*1080*3)
            if len(block) != 1920*1080*3:
                raise ValueError("clip ending or wrong dimensions at frame %d" % n)
            yield n, np.frombuffer(block, dtype=np.uint8).reshape(1080, 1920, 3)
        assert not stream.stdout.read(1) and stream.wait() == 0


def lap_gradients(path):
    """Rise per feed X, not road distance. Restrict feed Y to exclude a return leg."""
    with path.open() as inp:
        rows = [r for r in csv.DictReader(inp) if r["raw_position_sample"] == "1"]
    x, y, z = np.array([[float(r[k+"_m"]) for k in "xyz"] for r in rows]).T
    laps = np.array([r["session"]+"-"+r["driver"]+r["lap"] for r in rows])
    print("Raw FP2/Q samples", len(rows), "laps", len(np.unique(laps)))
    for lo, hi in [(130, 190), (190, 270), (230, 315), (315, 535)]:
        slopes = []
        for lap in np.unique(laps):
            use = (lap == laps) & (x >= lo) & (x < hi) & (y > 720) & (y < 850)
            if use.sum() >= 3:
                slopes.append(100*np.polyfit(x[use], z[use], 1)[0])
        print("  feed X", lo, hi, "laps", len(slopes),
              "slope % P05/50/95", np.round(np.percentile(slopes, [5, 50, 95]), 2))


def crest(grid, eye):
    # z is a function of y only here. Find maximum elevation angle along any
    # fixed azimuth. This is *not* the minimum raster row on a slanted line.
    y, z = grid[:, 2:4].T
    use = (y < -298) & (y > -322)
    f = (z-eye[2])/(y-eye[1])
    k = np.where(use)[0][np.argmax(f[use])]
    assert 298.5 < -y[k] < 321.5
    return k, f[k]


def compare_grid(grid, climb_path):
    """Check collision vertices and optionally the real overlay authoring profile."""
    with np.load(TARGETS/"road.npz") as road:
        count = (road["kind"] == 0).sum()//20+1
        points = road["points"][:13*count].reshape(count, 13, 3)
        p = points[(points[:, 6, 1] < -255), 1:12].reshape(-1, 3)
        err = abs(p[:, 2]-np.interp(-p[:, 1], -grid[:, 2], grid[:, 3]))
        print("Collision vertices vs authored height: count", len(p),
              "max mm", round(1000*err.max(), 4))
        assert err.max() < .0001
    if not climb_path:
        return None
    spec = importlib.util.spec_from_file_location("climb", climb_path.resolve())
    climb = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(climb)
    revised = grid.copy()
    m = grid[:, 0] >= 1000
    s = grid[m, 0]
    p, left, wl, wr = climb.road(s)
    delta = np.c_[p, climb.ground(p)[0], left, wr, wl]-grid[m, 1:8]
    assert np.abs(delta).max() < .0001
    print("Overlay vs bh::road max profile XYZ mm", round(1000*abs(delta[:, :3]).max(), 4))
    for j, side in enumerate([-1, 1]):
        for i, offset in enumerate(climb.stripe(s, side)):
            xy = p + left*((wr if j == 0 else wl)+offset)[:, None]*side
            col = 8+6*j+3*i
            # exit_finish.py::sheet uses 3.93 mm on the new paint.
            revised[m, col:col+3] = np.c_[xy, climb.ground(xy)[0]+.00393]
    return revised


def layout(view, grid, n, k, j):
    # j=0 screen left (driver's right); j=1 screen right (driver's left).
    col = 8+6*j
    t = grid[:, col:col+6].reshape(-1, 2, 3)
    c = t.mean(axis=1)
    st = np.interp(-grid[k, 2], -c[:, 1], grid[:, 0])
    i = np.argmin(abs(grid[:, 0]-st))
    xy = view.px(n, t[i:])
    centers = xy.mean(axis=1)
    # Avoid the 0-slope silhouette when interpolating x(v) along the near side.
    good = np.flatnonzero(centers[:, 1] > centers[0, 1]+.25)
    idx = np.r_[0, good]
    assert np.all(np.diff(centers[idx, 1]) > 0)
    return (st, c[i], centers[0], centers[idx],
            np.abs(xy[idx, 0, 0]-xy[idx, 1, 0]), grid[i+idx, 0])


def stripe(im, profile, side):
    _, _, (x0, y0), uv, widths, s = profile
    rows = np.arange(round(y0)-32, min(1079, round(y0)+460))
    mid = np.interp(rows, uv[:, 1], uv[:, 0])
    ok = (mid > 6) & (mid < 1914)
    rows, mid = rows[ok], mid[ok]
    cols = np.rint(mid).astype(int)[:, None]+np.arange(-80, 81)
    r, g, b = im[rows[:, None], np.clip(cols, 0, 1919)].astype(np.int16).transpose(2, 0, 1)
    white = ((cols >= 0) & (cols < 1920) & (b >= 141) & (g >= 141) &
             (r >= 133) & (b-r >= -9) & (b-g >= -12) & (np.abs(g-r) < 17))
    # Bridge a single dark pixel from 4:2:0 chroma boundaries. Keep longest
    # continuous run; reject partial stripes touching a crop or raster edge.
    white[:, 1:-1] |= white[:, :-2] & white[:, 2:]
    change = np.diff(np.pad(white.astype(np.int8), ((0, 0), (1, 1))), axis=1)
    rr, aa = np.where(change > 0)
    bb = np.where(change < 0)[1]
    best = np.zeros(len(mid))
    pos = np.full(len(mid), np.nan)
    for i, a, b in zip(rr, aa, bb):
        if (6 <= b-a <= 53 and b-a > best[i] and a > 0 and b < 161 and
                cols[i, a] > 0 and cols[i, b-1] < 1919):
            best[i], pos[i] = b-a, cols[i, a]+(b-a-1)/2
    # Require a persistent run near the transition, not a helmet highlight.
    links = np.isfinite(pos[:-1]) & (np.abs(np.diff(pos)) < 9)
    spans = np.convolve(links.astype(int), np.ones(6), "valid")
    starts = np.flatnonzero((spans >= 5) & np.isfinite(pos[:len(spans)]) &
                            (np.abs(pos[:len(spans)]-x0) <= 48))
    top = np.array([np.nan, np.nan])
    if len(starts):
        i = starts[0]
        top = np.array([pos[i], rows[i]])
    model = np.interp(rows, uv[:, 1], widths)
    station = np.interp(rows, uv[:, 1], s)
    scale = (.22 if side == 0 else .13) / model
    out = (pos-mid)*scale*(-1 if side == 0 else 1)
    keep = (rows > y0+12) & np.isfinite(pos) & (abs(out) < .5)
    return top, np.c_[station, rows, pos, best, mid, model, out, best*scale][keep]


def footprint(im, u, v, threshold):
    """Approximate #10 silhouette base only. This does not track an axle in video."""
    x, y = int(u), int(v)
    crop = im[y-100:y+30, x-100:x+100]
    dark = (crop.astype(np.float32) @ [.2126, .7152, .0722]) < threshold
    valid = dark.sum(axis=0) > 16
    if valid.sum() < 60:
        return np.nan
    return np.median(y+29-np.argmax(dark[::-1, valid], axis=0))


def sample_luma(im, n, label, u, v):
    # Fixed, visibly clear patches in the 1920 x 1080 source and raw dry JPG.
    if isinstance(im, Path):
        from PIL import Image
        im = np.asarray(Image.open(im).convert("RGB"))
        print("  Foreground dark silhouette base (Y'<20)", label, footprint(im, u, v, 20))
    assert im.shape == (1080, 1920, 3)
    crops = [(360, 842, 1220, 902), (1650, 820, 1904, 878), (6, 749, 106, 792),
             (1430, 808, 1570, 813)] if n == 985 else [
             (200, 776, 1060, 836), (1490, 754, 1744, 812), (5, 668, 27, 686),
             (1220, 742, 1410, 747)]
    values = []
    for i, (l, t, r, b) in enumerate(crops):
        y = im[t:b, l:r].astype(np.float32) @ [.2126, .7152, .0722]
        values.append(round(np.percentile(y, 98 if i == 3 else 50)))
    print("  Y' road/sand-R/sand-L P50, paint-R P98", label, *values)


def contacts(view, grid, cars, k, tangent):
    print("Apparent crest s, XYZ", grid[k, :4].round(3),
          "sight slope %", round(-100*tangent, 3))
    for n in (985, 1045):
        print("Projected fitted contact; geometric occlusion *above* ground, behind tangent", n)
        for row in cars[(cars[:, 0] == n) & (cars[:, 3] > 910)]:
            _, t, car, s, d, x, y, z = row
            assert abs(t-view.time[n]) < 1e-5
            threshold = grid[k, 3]+tangent*(y-grid[k, 2])
            hidden = max(0, threshold-z) if y > grid[k, 2] else 0.
            print(" ", int(car), "s,d", round(s, 2), round(d, 2),
                  "UV", view.px(n, row[5:]).round(1), "hidden mm", round(1000*hidden))
    for car, j in view.index.items():
        p = view.points["axle"][FIRST:, j]
        station = np.interp(-p[:, 1], -grid[:, 2], grid[:, 0])
        near = (station > 1028) & (station < 1056)
        ii = np.abs(station[near, None]-grid[:, 0]).argmin(1)
        d = ((p[near, :2]-grid[ii, 1:3])*grid[ii, 4:6]).sum(1)
        # Counterfactual 1.8% across lane, pivot at driver's right. NOT applied.
        mm = .018*1000*(d[:, None]+grid[ii, 6, None]+[-.814, .814])
        print(" ", car, "f", np.flatnonzero(near)[[0, -1]]+FIRST,
              "d", np.round([d.min(), d.max()], 2), "extra mm at front tyre proxies",
              np.round([mm.min(), mm.max()]).astype(int))


def run(args):
    grid, cars = road_and_paths(args.binary)
    view = View(TARGETS, args.cache)
    # Stationary S5 eye to sub-mm float precision in the CSV.
    assert np.ptp(view.eye[FIRST:], axis=0).max() < .0001
    k, tangent = crest(grid, view.eye[985])
    revised = compare_grid(grid, args.climb)
    contacts(view, grid, cars, k, tangent)
    if args.laps:
        lap_gradients(args.laps)
    tips, samples = [[], []], [[], []]
    count = 0
    for n, im in frames(args.clip):
        count += 1
        if n in MARKS and n < WIPE:
            front = cars[(cars[:, 0] == n) & (cars[:, 2] == 10)][0]
            u, v = view.px(n, front[5:])
            print(n, "#10 station", round(front[3], 2), "projected front contact vs",
                  "reference silhouette base row (Y'<82)", round(v, 1), footprint(im, u, v, 82))
        for j in (0, 1):
            profile = layout(view, grid, n, k, j)
            st, xyz, uv = profile[:3]
            if n < WIPE:
                top, lines = stripe(im, profile, j)
                tips[j].append(top-uv)
                if revised is not None:
                    new = layout(view, revised, n, k, j)
                    x = np.interp(lines[:, 1], new[3][:, 1], new[3][:, 0])
                    width = np.interp(lines[:, 1], new[3][:, 1], new[4])
                    lines = np.c_[lines, x, width]
                    if n == 985:
                        print("  f985", "LR"[j], "stripe |dx| P50 stock / overlay",
                              np.median(abs(lines[:, [2]]-lines[:, [4, 8]]), axis=0).round(2))
                samples[j].append(lines)
            if n in MARKS:
                print(n, "LR"[j], "stripe-centre s", round(st, 2), "XYZ", xyz.round(3),
                      "pred", uv.round(1), "observed", top if n < WIPE else "wipe")
        if n in (985, 1045):
            sample_luma(im, n, "reference", u, v)
            for directory in args.dry:
                path = directory / f"{n:06d}.jpg"
                if path.exists():
                    sample_luma(path, n, directory.name, u, v)
        if n in MARKS:
            s, xx, yy, zz = grid[k:, :4].T
            p = view.px(n, np.c_[xx, yy, zz])
            print("  centreline at row 1079: station", round(np.interp(1079, p[:, 1], s), 2))
    assert count == END-FIRST
    print("Frames decoded", count, "scored", WIPE-FIRST, "wipe excluded", END-WIPE)
    for j in (0, 1):
        pts = np.array(tips[j])
        print("LR"[j], "tip detects", np.isfinite(pts[:, 0]).sum(),
              "observed − predicted x,y P10/50/90",
              np.nanpercentile(pts, [10, 50, 90], axis=0).round(1))
        lines = np.vstack(samples[j])
        if revised is not None:
            residual = abs(lines[:, [2, 3, 2, 3]] - lines[:, [4, 5, 8, 9]])
            print("  Eligible rows", len(lines),
                  "stock/overlay |dx,dw| px P50/90",
                  np.percentile(residual, [50, 90], axis=0).round(2))
        for a, b in [(1060, 1080), (1080, 1100), (1100, 1140), (1140, 1180),
                     (1180, 1220), (1220, 1260), (1260, 1300)]:
            q = lines[(lines[:, 0] >= a) & (lines[:, 0] < b)]
            if len(q) < 30:
                continue
            print("  s", a, b, "rows", len(q),
                  "centre delta px / measured px / model px / outward m / apparent width m",
                  np.median(np.c_[q[:, 2]-q[:, 4], q[:, 3], q[:, 5:8]], axis=0).round(3))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--binary", type=Path)
    parser.add_argument("--clip", type=Path, default=B.parent / "bahrain/reference/clip.mp4")
    parser.add_argument("--cache", type=Path)
    parser.add_argument("--climb", type=Path, help="Optional local track/climb.py to project")
    parser.add_argument("--laps", type=Path)
    parser.add_argument("--dry", action="append", type=Path, default=[])
    run(parser.parse_args())
