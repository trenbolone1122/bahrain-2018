"""Measure paired visible panels in the supplied 1080p shot and dry previews.

From the project root:
    python cars/compare_look.py --pilot first=setup/records/lightpilot01-0 \
        --zoom fill=out/match/relit --csv look.csv

The samples are display-referred, not measurements of paint reflectance.
Regions are hand-placed independently in the source and rendered image. They
are only valid for the indicated camera and blocking. No reference pixels
are used in any generated image, USD layer, texture or shader.
"""
import argparse
import colorsys
import contextlib
import csv
from pathlib import Path
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw


PROJECT = Path(__file__).resolve().parents[1]
SOURCE = PROJECT.parent / "Hamilton-Triple-Overtake-Bahrain-2018.mp4"
ORIGIN = {333:(464,397), 526:(190,120), 640:(108,250), 844:(120,445)}

# All coordinates in pixels relative to ORIGIN. Each sample lists native,
# original pilot and (if different) parity zoom. A single rectangle is a
# shared area of bare road. Four numbers denote a half-open box, otherwise
# use polygon vertices. #44 nose hidden at 333; #44 out of view at 844.
REGIONS = {
    333: {
        31: dict(nose=((141,124,165,135),(149,110,175,117)),
                 halo=((141,87,160,93),(144,79,173,82)),
                 tire=((55,114,77,144),(65,106,88,136)), road=((294,169,353,197),)),
        27: dict(nose=((479,130,502,158),(472,114,493,129)),
                 tire=((390,128,413,157),(388,106,412,135)), road=((607,145,652,181),)),
        14: dict(nose=((752,101,778,135),(722,77,741,100)),
                 tire=((668,96,690,139),(639,65,661,99)), road=((793,169,867,205),)),
    },
    526: {
        44: dict(nose=([(175,467),(197,466),(201,516),(186,517)],
                       [(186,465),(204,464),(209,509),(193,511)]),
                 tire=((86,470,110,502),(91,465,116,499)), road=((339,429,418,517),)),
        31: dict(nose=([(681,406),(704,405),(708,420),(686,421)],
                       [(642,413),(671,412),(673,422),(645,423)]),
                 halo=((653,349,684,354),(631,365,662,369)),
                 flap=((598,308,645,325),(567,316,614,332)),
                 tire=((590,408,614,442),(552,416,578,449)), road=((530,505,609,545),)),
        27: dict(nose=([(919,476),(949,475),(954,535),(932,536)],
                       [(923,498),(951,498),(958,543),(936,543)]),
                 tire=((831,497,854,534),(835,498,858,535)), road=((1101,428,1173,485),)),
        14: dict(nose=([(1260,150),(1288,149),(1291,186),(1267,187)],
                       [(1268,165),(1293,164),(1296,199),(1277,199)]),
                 blue=((1208,69,1246,78),(1213,84,1248,89)),
                 tire=((1178,149,1197,179),(1186,159,1208,193)), road=((1050,77,1123,133),)),
    },
    640: {
        44: dict(nose=([(148,384),(190,355),(216,343),(227,347),(191,365),(156,389)],
                       [(133,372),(179,338),(211,325),(222,330),(177,347),(143,376)]),
                 cover=([(314,316),(351,297),(382,299),(338,322)],
                        [(300,293),(351,274),(377,280),(320,301)]),
                 tire=((130,347,151,367),(122,333,136,348)), road=((250,421,345,445),)),
        31: dict(nose=([(1287,312),(1302,312),(1294,327),(1279,326)],
                       [(1288,309),(1309,309),(1301,318),(1281,318)]),
                 flap=([(1357,206),(1417,208),(1412,222),(1353,219)],
                       [(1362,202),(1425,206),(1420,218),(1357,214)]),
                 tire=((1222,307,1235,331),(1219,304,1232,334)), road=((1118,305,1189,349),)),
        27: dict(nose=([(502,414),(547,370),(570,359),(585,356),(552,377),(511,418)],
                       [(503,399),(542,363),(580,347),(593,349),(546,375),(512,404)]),
                 tire=((488,370,500,391),(481,357,493,384)), road=((669,411,770,456),)),
        14: dict(nose=([(1145,155),(1159,155),(1146,190),(1129,190)],
                       [(1145,154),(1160,154),(1143,186),(1131,186)]),
                 blue=((1209,67,1256,74),(1212,65,1266,71)),
                 tire=((1086,153,1099,174),(1086,146,1100,173)), road=((929,126,1002,165),)),
    },
    844: {
        31: dict(nose=((513,102,535,114),(408,99,429,106),(442,101,462,108)),
                 flap=((424,37,468,52),(348,53,381,63),(376,51,408,61)),
                 tire=((608,99,627,131),(495,98,509,123),(534,101,549,128)),
                 road=((653,105,737,151),)),
        27: dict(nose=([(1278,201),(1307,204),(1397,274),(1375,277),(1323,234)],
                       [(1173,175),(1216,183),(1300,223),(1285,227),(1217,199)],
                       [(1253,182),(1288,186),(1381,230),(1367,235),(1301,214)]),
                 tire=((1209,227,1231,267),(1144,193,1162,231),(1210,201,1230,237)),
                 road=((919,300,1002,327),)),
        14: dict(nose=([(373,133),(402,134),(437,181),(409,184)],
                       [(345,131),(374,134),(419,171),(405,173)],
                       [(376,132),(403,136),(453,176),(440,177)]),
                 blue=((198,71,243,83),(147,92,191,98),(169,94,216,100)),
                 tire=((286,130,307,164),(282,134,301,166),(307,134,326,167)),
                 road=((242,249,346,290),)),
    },
}


def native(clip, frame):
    # Frame zero is the first decoded image, at PTS 0, constant 50 fps.
    rgb = subprocess.check_output([
        "ffmpeg", "-v", "error", "-threads", "1", "-ss", str(frame / 50), "-i", str(clip),
        "-vf", "scale=in_color_matrix=bt709:in_range=tv:out_range=pc",
        "-pix_fmt", "rgb24", "-f", "rawvideo", "-frames:v", "1", "-threads", "1", "-"])
    return np.frombuffer(rgb, dtype=np.uint8).reshape(1080, 1920, 3)


def preview(folders, frame):
    paths = [folder / f"{frame:06d}.{ext}" for folder in folders for ext in ("jpg", "png")]
    found = [path for path in paths if path.is_file()]
    if len(found) != 1:
        raise FileNotFoundError(f"Need one frame {frame} under {folders}; found {found}")
    with Image.open(found[0]) as image:
        if image.size != (1920, 1080):
            raise ValueError(f"Expected a native 1080p preview, got {image.size}")
        return np.asarray(image.convert("RGB"))


def sample(image, origin, points):
    x, y = origin
    if isinstance(points[0], int):
        left, top, right, bottom = points
        rgb = image[y+top:y+bottom, x+left:x+right].reshape(-1, 3)
    else:
        left, top = np.min(points, axis=0)
        right, bottom = np.max(points, axis=0) + 1
        mask = Image.new("L", (right-left, bottom-top))
        ImageDraw.Draw(mask).polygon([(i-left,j-top) for i,j in points], fill=1)
        rgb = image[y+top:y+bottom, x+left:x+right][np.asarray(mask, dtype=bool)]
    if len(rgb) < 40:
        raise ValueError(f"Too few pixels at {points}")
    luma = rgb @ np.array([.2126, .7152, .0722])
    sat = 1 - rgb.min(axis=1) / np.maximum(1, rgb.max(axis=1))
    sat[rgb.max(axis=1) == 0] = 0
    r, g, b = np.median(rgb, axis=0)
    y10, y50, y90 = np.percentile(luma, (10, 50, 90))
    hue, saturation, _ = colorsys.rgb_to_hsv(r/255, g/255, b/255)
    return dict(pixels=len(rgb), r50=r, g50=g, b50=b, y10=round(y10, 2), y50=round(y50, 2),
                y90=round(y90, 2), s50_pct=round(np.median(sat)*100, 1),
                hue_deg=round(hue*360, 1) if saturation > .15 else "")


def rows(frame, label, camera, image):
    for car, regions in REGIONS[frame].items():
        stats = {key:sample(image, ORIGIN[frame], pair[min(camera,len(pair)-1)])
                 for key, pair in regions.items()}
        black, road = stats["tire"]["y50"], stats["road"]["y50"]
        for key, result in stats.items():
            norm = "" if road - black <= 5 else round((result["y50"] - black) / (road - black), 3)
            yield dict(frame=frame, source=label, car=car, region=key, **result, relative_y=norm)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--reference", type=Path, default=SOURCE)
    p.add_argument("--frames", type=int, nargs="+", choices=REGIONS, default=list(REGIONS))
    p.add_argument("--pilot", action="append", default=[], metavar="LABEL=DIR[,DIR]")
    p.add_argument("--zoom", action="append", default=[], metavar="LABEL=DIR[,DIR]")
    p.add_argument("--csv", type=Path, help="New CSV file; prints to stdout by default")
    args = p.parse_args()
    if not args.pilot and not args.zoom:
        args.pilot.append("first=" + str(PROJECT/"setup/records/lightpilot01-0"))
    sources = {}
    for camera, candidates in enumerate((args.pilot, args.zoom), start=1):
        for spec in candidates:
            name, sep, paths = spec.partition("=")
            if not sep or not name or name == "native" or name in sources:
                p.error(f"Expected unique LABEL=DIR[,DIR]; got {spec}")
            sources[name] = camera, [Path(d) for d in paths.split(",")]
    output = []
    for frame in args.frames:
        output.extend(rows(frame, "native", 0, native(args.reference, frame)))
        for label, (camera, folders) in sources.items():
            output.extend(rows(frame, label, camera, preview(folders, frame)))
    with (args.csv.open("x", newline="") if args.csv else contextlib.nullcontext(sys.stdout)) as file:
        writer = csv.DictWriter(file, fieldnames=output[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows(output)


if __name__ == "__main__":
    main()
