#!/usr/bin/env python3
"""The race car is composed, not flattened. Expensive work stays cacheable.

One static all-detail model, two sets of separately referenced wheels and a
small control layer. No sub-process from the legacy renderer is ever invoked.
"""
from __future__ import annotations

import argparse
from collections import Counter
import csv
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

from spec import HERE, IDS, ORDER, PROJECT, make_manifest, read_manifest

BUILD = PROJECT / "build" / "cars"
EMIT = BUILD / "emit"
PAINT = BUILD / "textures"
sys.path.insert(0, str(PROJECT / "setup" / "bridge"))


def paint(rebake=False):
    from PIL import Image

    assets = PAINT / "assets"
    assets.mkdir(exist_ok=True, parents=True)
    maps = ("bh_monocoque_v1", "bh_cover_v1", "body_airbox_v3")
    if rebake or not all((assets / (s+".ppm")).exists() and
                         (assets / (s+".ppm")).stat().st_size == 3*4096*4096+17
                         for s in maps):
        subprocess.run([EMIT, "--paint"], cwd=PAINT, check=True)
    inp, out = PROJECT / "art" / "gloves.png", assets / "pilot_gloves.ppm"
    if rebake or not out.is_file() or out.stat().st_mtime_ns < inp.stat().st_mtime_ns:
        with Image.open(inp) as glove:
            glove.convert("RGB").save(out, format="PPM")
    os.environ["BRIDGE_TEXTURE_ROOT"] = str(PAINT)


def new_stage(file, root):
    from pxr import Usd, UsdGeom
    stage = Usd.Stage.CreateNew(str(file))
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, root).GetPrim())
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    stage.SetFramesPerSecond(50)
    stage.SetTimeCodesPerSecond(50)
    return stage


def hierarchy(stage, path):
    """Unambiguously transformable components down to each named mesh group."""
    from pxr import Sdf, UsdGeom
    for prefix in Sdf.Path(path).GetPrefixes():
        if not stage.GetPrimAtPath(prefix):
            UsdGeom.Xform.Define(stage, prefix)


def library(directory, indexed, rows, layer):
    from bridge import import_scene
    root = "/Car" if layer == "model" else "/Tires"
    file = directory / (layer+".usdc")
    scratch = directory / (layer+f".building-{os.getpid()}.usdc")
    stage = new_stage(scratch, root)
    total, parts = Counter(), {}
    for source, name, piece, triangles in rows:
        if source != layer:
            continue
        if name in parts or Path(piece).name != piece:
            raise RuntimeError(f"Duplicate or invalid component: {layer}, {name}, {piece}")
        path = root + "/" + name
        hierarchy(stage, path)
        looks = root + "/Looks" if layer == "model" else root + "/" + name.split("/")[0] + "/Looks"
        count = import_scene(stage, path, indexed / piece, directory / "textures",
                             wet=(layer == "wet"), looks_path=looks)
        if int(triangles) != count["triangles"] or not count["meshes"]:
            raise RuntimeError(f"Face loss under {path}: {count} vs {triangles}")
        if count["lights"] or count["emitter_proxy_triangles"]:
            raise RuntimeError(f"Unexpected light fixture under {path}")
        total.update(count)
        parts[name] = count["triangles"]
    if not total["triangles"]:
        raise RuntimeError(f"No meshes under {directory}/{layer}")
    stage.GetRootLayer().Save()
    del stage
    os.replace(scratch, file)
    print(file.name, dict(total))
    del total["materials"]  # material count is not additive across components
    return dict(**total, bytes=file.stat().st_size, parts=parts)


def model(asset_id, info):
    start = time.monotonic()
    directory = HERE / asset_id
    print("Authoring", asset_id)
    with tempfile.TemporaryDirectory(prefix=asset_id+"-",dir=BUILD) as tmp:
        indexed = Path(tmp)
        subprocess.run([EMIT, str(info["number"]), info["tires"]["dry"]["compound"], indexed],
                       cwd=PAINT, check=True)
        with (indexed / "parts.tsv").open() as file:
            rows = list(csv.reader(file, delimiter="\t"))
        with (indexed / "sleeves.tsv").open() as file:
            sleeves = {name: [list(map(float, v[:3])),list(map(float, v[3:]))]
                       for name,*v in csv.reader(file, delimiter="\t")}
        if sorted(sleeves) != ["SleeveL", "SleeveR"]:
            raise RuntimeError("Sleeve anchors were not recorded")
        layers = {key: library(directory, indexed, rows, key) for key in ("model","dry","wet")}
    stats = dict(asset_id=asset_id, compiler="apex C++17 + setup/bridge", layers=layers,
                 sleeves=sleeves, seconds=round(time.monotonic()-start, 3))
    (directory / "geometry.json").write_text(json.dumps(stats, indent=2)+"\n",encoding="utf-8")
    print("Completed", asset_id, "static layers in", stats["seconds"], "s")


def compose(directory, info, geometry):
    from pxr import Kind, Sdf, Usd, UsdGeom
    from rig import prepare

    scratch = directory / f"car.building-{os.getpid()}.usda"
    stage = new_stage(scratch, "/Car")
    car = stage.GetDefaultPrim()
    Usd.ModelAPI(car).SetKind(Kind.Tokens.component)
    car.GetReferences().AddReference("./model.usdc", "/Car")
    variants = car.GetVariantSets().AddVariantSet("tires")
    for variant in ("dry", "wet"):
        variants.AddVariant(variant)
        variants.SetVariantSelection(variant)
        with variants.GetVariantEditContext():
            for corner in ORDER:
                path = "/Car/" + info["wheels"][corner]["tire"]
                tire = UsdGeom.Xform.Define(stage,path).GetPrim()
                tire.GetReferences().AddReference(f"./{variant}.usdc", Sdf.Path("/Tires/"+corner))
    variants.SetVariantSelection("dry")
    prepare(stage, "/Car", geometry["asset_id"], info, geometry["sleeves"])
    errors = stage.GetCompositionErrors()
    if errors:
        raise RuntimeError("; ".join(map(str, errors)))
    stage.GetRootLayer().Save()
    del stage
    os.replace(scratch,directory / "car.usd")  # inspectable text .usd; heavy meshes stay crates


def main():
    p = argparse.ArgumentParser(description=__doc__)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--model-only", action="store_true", help="Only bake paint + indexed meshes and USD crates")
    mode.add_argument("--rig-only", action="store_true", help="Recompose control and studio layers; keep meshes")
    mode.add_argument("--studio-only", action="store_true", help="Only rebuild inspection layers")
    mode.add_argument("--paint-only", action="store_true", help="Only bake missing texture maps")
    p.add_argument("--rebake", action="store_true", help="Update cached pre-conversion paint")
    p.add_argument("--directory", type=Path, default=HERE, help="Existing archive for --rig-only and --studio-only")
    p.add_argument("--no-studio", action="store_true", help="Compose the rig but skip inspection stages")
    p.add_argument("ids", nargs="*", metavar="ASSET_ID", help="Defaults to all four")
    args = p.parse_args()
    base = args.directory.resolve()
    if base != HERE and not (args.rig_only or args.studio_only):
        p.error("--directory is for updating an existing archive")
    selected = args.ids or IDS
    if set(selected).difference(IDS):
        p.error(f"Expected ids from {IDS}")
    manifest = json.loads((base / "manifest.json").read_text(encoding="utf-8"))
    if args.rig_only or args.studio_only:
        if manifest != read_manifest():
            raise RuntimeError("The rig source and the archive use different manifests")
    elif manifest != make_manifest():
        raise RuntimeError("Manifest stale. Review changes, regenerate with python cars/spec.py")
    if not args.rig_only and not args.studio_only:
        paint(args.rebake)
    if args.paint_only:
        return
    for asset_id in selected:
        info = manifest[asset_id]
        directory = base / asset_id
        if not args.rig_only and not args.studio_only:
            model(asset_id, info)
        if args.model_only:
            continue
        if not args.studio_only:
            geometry = json.loads((directory / "geometry.json").read_text(encoding="utf-8"))
            if geometry["asset_id"] != asset_id:
                raise RuntimeError(f"Unexpected geometry: {directory}")
            compose(directory, info, geometry)
        if not args.no_studio:
            from review.studio import studio
            studio(directory,asset_id)
        print("Control and studio layers", asset_id)


if __name__ == "__main__":
    main()
