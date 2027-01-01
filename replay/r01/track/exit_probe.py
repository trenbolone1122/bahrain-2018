"""Read-only station-space diagnostics for the unobstructed climb at 19.70 s.

Reads returned pilot JPGs and prints scalar diagnostics. This is never loaded
by the builder. It is intentionally not a pixel comparison or a shadow fit.
"""
import argparse
import json
from pathlib import Path
import sys

import cv2
import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT/"setup/targets"))
sys.path.insert(0, str(HERE.parent))
from validate import View
from road_qa import measure, refs
from response import respond
if __package__:
    from . import climb
else:
    import climb


FRAME = 985


def projection(wear=0., frame=FRAME):
    assert 0. <= wear <= 1. and 960 <= frame <= 1070
    view = View(ROOT/"setup/targets", None)
    s = np.arange(1060., 1269., .5)
    d = np.arange(-6., 9.5, .025)
    centre, left, wl, wr = climb.road(s)
    xy = centre[:, None, :] + left[:, None, :]*d[None, :, None]
    inner, outer = climb.worn_edge(s, 1, wear)
    delta = d[None, :]-wl[:, None]
    centreline = np.abs(delta-.5*(inner+outer)[:, None]) < .042
    lift = np.where(delta < inner[:, None], .00144, np.where(delta < outer[:, None], .00393, .00044))
    xyz = np.dstack((xy, climb.ground(xy)[0]+lift))
    q = view.px(frame, xyz.reshape(-1, 3)).reshape(xyz.shape[:2]+(2,))
    x, y = np.moveaxis(np.rint(q).astype(int), -1, 0)
    visible = (x >= 0) & (y >= 0) & (x < 1920) & (y < 1080)
    # Keep the TV graphic out of comparisons of road materials.
    visible &= ~((x < 315) & (y > 927) & (y < 1038))
    tone = climb.asphalt(s[:, None], d[None, :], wl[:, None], wr[:, None], wear)
    return s, d, x, y, visible, tone, centreline, frame


def analyse(image, chart):
    s, d, x, y, visible, tone, paint, frame = chart
    assert image.shape == (1080, 1920, 3)
    luma = cv2.cvtColor(image, cv2.COLOR_RGB2GRAY).astype(float)
    sample = np.where(visible, luma[y.clip(0, 1079), x.clip(0, 1919)], np.nan)
    # The leading car starts to enter the upper-right corner of the patch
    # later in S5. Use only foreground asphalt for binder statistics then.
    begin = 1130 if frame <= 1020 else 1195
    region = np.ix_((s >= begin) & (s <= 1255), (d > -3.5) & (d < 5))
    keep = visible[region]
    def blur(v):
        return cv2.GaussianBlur(v, (0, 0), sigmaX=15., sigmaY=10.)
    weights = blur(keep.astype(float))[keep]
    def residual(a):
        v = a[region]
        return v[keep]-blur(np.where(keep, v, 0.))[keep]/weights
    a, b = residual(tone), residual(sample)
    out = measure(image, frame)
    out.update(local_start_m=begin, local_std=round(float(b.std()), 3),
               tone_r=round(float(np.corrcoef(a, b)[0, 1]), 3),
               codes_per_10pct=round(float(.1*(a@b)/(a@a)), 3))
    along = s[:, None]+1.85*d[None, :]
    central = (d[None, :] > -5.) & (d[None, :] < (5. if frame <= 1020 else 1.))
    def at(t, v, mask, width=.62):
        return float(np.nanmedian(sample[(np.abs(t-v)<width) & mask]))
    # Compare near and far samples on the same measured oblique transect.
    out["crossing_Y"] = [at(along, k, central) for k in (1106., 1111.5, 1117.5, 1124.5, 1131.)]
    out["paint_crossing_Y"] = [at(along, k, paint) for k in (1108., 1114., 1119., 1124.5, 1131.)]
    shoulder = (d[None, :] >= 7.7) & (d[None, :] <= 9.1)
    out["sand_crossing_Y"] = [at(along, k, shoulder)
                              for k in (1110., 1115.5, 1120., 1124.5, 1129.)]
    main = s[:, None]+1.35*d[None, :]
    out["broad_band_Y"] = [at(main, k, (d[None, :] >= 0.) & (d[None, :] < 6.), 2.)
                           for k in (1209., 1227., 1245.)]
    out["paint_band_Y"] = [at(main, k, paint, 2.) for k in (1209., 1227., 1245.)]
    out["sand_band_Y"] = [at(main, k, shoulder, 2.) for k in (1209., 1227., 1245.)]
    # Y' medians of three paver widths, in the clear foreground.
    start = max(1140, begin)
    out["paver_Y"] = [float(np.nanmedian(sample[(s >= start) & (s <= start+60)][:, (d>a)&(d<b)]))
                      for a, b in ((-6., -2.4), (-2., 2.), (2.4, 6.))]
    return out


def pilot(path, frame=FRAME):
    assert json.loads((path/"receipt.json").read_text())["ok"], path
    log = [json.loads(row) for row in (path/"render.jsonl").read_text().splitlines()]
    settings = next(row for row in log if row["event"] == "open")
    record = next(row for row in log if row["event"] == "frame" and row["frame"] == frame)
    assert log[-1]["event"] == "finished" and all(s["converged"] for s in record["samples"])
    assert settings["size"] == [1920, 1080] and settings["mode"] == "PathTracing"
    with Image.open(path/record["file"]) as source:
        return settings["stage"], np.asarray(source.convert("RGB"))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("pilots", type=Path, nargs="+")
    p.add_argument("--config", type=Path, default=HERE.parent/"response-relit.json")
    p.add_argument("--frame", type=int, default=FRAME, help="clear S5 frame, 960-1070")
    p.add_argument("--wear", type=float, default=0., help="binder model of this pilot, 0 to 1")
    p.add_argument("--no-reference", action="store_true")
    args = p.parse_args()
    cv2.setNumThreads(1)
    chart = projection(args.wear, args.frame)
    config = json.loads(args.config.read_text())
    if not args.no_reference:
        print(json.dumps(dict(frame=args.frame, wear=args.wear,
                              reference=analyse(next(refs([args.frame])), chart)), allow_nan=False))
    for path in args.pilots:
        weather, image = pilot(path, args.frame)
        print(json.dumps(dict(pilot=path.name, weather=weather, wear=args.wear, frame=args.frame,
                              raw=analyse(image, chart),
                              graded=analyse(respond(image, args.frame, config), chart)), allow_nan=False))


if __name__ == "__main__":
    main()
