"""Assemble six-view diagnostics from existing OVRTX frames. Requires only Pillow."""
from __future__ import annotations

import argparse
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont


CARS = {"W09_44": "#44   Mercedes W09", "MCL33_14": "#14   McLaren MCL33",
        "VJM11_31": "#31   Force India VJM11", "RS18_27": "#27   Renault R.S.18"}
VIEWS = ("Front", "Rear", "Left", "Right", "Top", "Underside")
INK, SUBTLE, PAPER = "#15212b", "#416169", "#f1f3f2"


def font(size, bold=False):
    name = "DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"
    try:
        return ImageFont.truetype(name, size=size)
    except OSError:
        return ImageFont.load_default(size=size)  # Pillow 11, as pinned in setup/roots.txt


def frames(root, pattern, ids, width):
    tiles, expected = {}, None
    for asset in ids:
        for i, view in enumerate(VIEWS):
            base = root / pattern.format(id=asset, index=list(CARS).index(asset), frame=i+55)
            files = [p for p in (base.with_suffix(ext) for ext in (".png", ".jpg", ".jpeg"))
                     if p.is_file()]
            if len(files) != 1:
                raise ValueError(f"Expected a single PNG/JPEG at {base} for {asset} {view}")
            with Image.open(files[0]) as im:
                if expected is None:
                    expected = im.size
                if im.size != expected or im.width*9 != im.height*16 or im.width < width:
                    raise ValueError(f"Match 16:9 source sizes and do not upscale: {files[0]}")
                tiles[asset, i] = im.convert("RGB").resize((width, width*9//16),
                                                         Image.Resampling.LANCZOS)
    return tiles


def sheet(tiles, asset=None):
    width, height = next(iter(tiles.values())).size
    gap = width // 32
    columns, rows = (2, 3) if asset else (4, 6)
    tab = 0 if asset else 7*gap
    caption = 2*gap if asset else 0
    w = 3*gap + tab + columns*(width+gap)
    h = 13*gap + rows*(height+caption+gap)
    page = Image.new("RGB", (w, h), PAPER)
    draw = ImageDraw.Draw(page)
    label = font(round(gap*1.15), True)
    small = font(gap)
    title = font(round(2.1*gap), True)
    draw.text((2*gap, 2*gap), "BAHRAIN 2018    /    ORTHOGRAPHIC REVIEW", SUBTLE, small, anchor="lt")
    draw.text((2*gap, 4*gap), CARS[asset] if asset else "Four-car geometry comparison",
              INK, title, anchor="lt")
    # WIDTH_M in studio.py is 6.4 m in all six views. All panels have the same pixel scale.
    right, y = w - 2*gap, 5*gap
    left = right-round(width/6.4)
    draw.text((left-gap, y), "1 m", INK, label, anchor="rm")
    draw.line([(left, y-gap//3), (left, y), (right, y), (right, y-gap//3)],
              fill=INK, width=max(2, gap//6))
    draw.line((2*gap, 8*gap, right, 8*gap), fill=SUBTLE, width=max(1, gap//12))
    if not asset:
        for c, item in enumerate(CARS):
            x = 2*gap + tab + c*(width+gap)
            draw.text((x, 10*gap), CARS[item], INK, label, anchor="lm")
    for i, name in enumerate(VIEWS):
        if asset:
            x = 2*gap + (i%2)*(width+gap)
            y = 10*gap + (i//2)*(height+caption+gap)
            draw.text((x, y), name, INK, label, anchor="lm")
            page.paste(tiles[asset, i], (x, y+caption-gap//2))
        else:
            y = 12*gap + i*(height+gap)
            draw.text((2*gap, y+height//2), name, INK, small, anchor="lm")
            for c, item in enumerate(CARS):
                page.paste(tiles[item, i], (2*gap+tab+c*(width+gap), y))
    return page


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("root", type=Path)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--pattern", default="{id}/gray/{frame:06d}",
                   help="Extension-free path template under root; index is 0..3 in manifest order")
    p.add_argument("--width", type=int, default=640, help="Single tile width, multiple of 32")
    p.add_argument("--asset", choices=CARS, help="Only one car; omit for all five sheets")
    p.add_argument("--overwrite", action="store_true")
    args = p.parse_args()
    if args.width < 320 or args.width % 32:
        p.error("Use a multiple of 32 at least 320 pixels wide")
    ids = [args.asset] if args.asset else list(CARS)
    jobs = {args.out/(k+"-orthographic.png"): k for k in ids}
    if not args.asset:
        jobs[args.out/"comparison-orthographic.png"] = None
    for path in jobs:
        if path.exists() and not args.overwrite:
            p.error(f"Already exists: {path}. Choose another output directory or use --overwrite.")
    tiles = frames(args.root, args.pattern, ids, args.width)
    args.out.mkdir(exist_ok=True, parents=True)
    for path, key in jobs.items():
        page = sheet(tiles, key)
        page.save(path)
        print(path, page.size)


if __name__ == "__main__":
    main()
