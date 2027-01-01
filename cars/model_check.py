#!/usr/bin/env python3
"""Reopen the individual geometry crates before composing a rig on them."""
from __future__ import annotations

from collections import Counter
import json
from pathlib import Path
import sys

import numpy as np
from pxr import Usd, UsdGeom, UsdShade


def check_library(path, expected):
    stage = Usd.Stage.Open(str(path))
    if not stage or stage.GetCompositionErrors() or not stage.GetDefaultPrim():
        raise ValueError(f"Invalid layer {path}")
    counts = Counter()
    images = set()
    for prim in stage.Traverse():
        if prim.IsA(UsdShade.Material):
            counts["materials"] += 1
        if prim.IsA(UsdShade.Shader) and prim.HasAttribute("inputs:file"):
            asset = prim.GetAttribute("inputs:file").Get()
            if Path(asset.path).is_absolute() or not asset.resolvedPath or not Path(asset.resolvedPath).is_file():
                raise FileNotFoundError(str(asset.path))
            images.add(asset.path)
        if not prim.IsA(UsdGeom.Mesh):
            continue
        mesh = UsdGeom.Mesh(prim)
        binding = UsdShade.MaterialBindingAPI(prim).GetDirectBinding().GetMaterial()
        if not binding:
            raise ValueError(f"No material in {path} at {prim.GetPath()}")
        points = np.asarray(mesh.GetPointsAttr().Get())
        normals = np.asarray(mesh.GetNormalsAttr().Get())
        uv = np.asarray(prim.GetAttribute("primvars:st").Get())
        indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get())
        if (not len(points) or points.shape != normals.shape or uv.shape != (len(points),2)
                or not all(np.isfinite(a).all() for a in (points, normals, uv))
                or not indices.size or indices.min() < 0 or indices.max() >= len(points)
                or indices.size % 3):
            raise ValueError(f"Bad mesh at {prim.GetPath()}")
        counts["meshes"] += 1
        counts["vertices"] += len(points)
        counts["triangles"] += indices.size // 3
    for k in ("triangles", "vertices", "meshes"):
        if counts[k] != expected[k]:
            raise ValueError(f"{path}: expected {expected[k]} {k}, reopened {counts[k]}")
    return dict(**counts, images=sorted(images), bytes=path.stat().st_size)


def inspect(directory):
    manifest = json.loads((directory / "geometry.json").read_text())
    layers = {key: check_library(directory / f"{key}.usdc", layer)
              for key, layer in manifest["layers"].items()}
    return dict(layers=layers, parts=sum(len(q["parts"]) for q in manifest["layers"].values()))


if __name__ == "__main__":
    for item in sys.argv[1:]:
        path = Path(item).resolve()
        result = inspect(path)
        (path / "layers-check.json").write_text(json.dumps(result, indent=2)+"\n")
        print(path.name, "reopened and checked", result["parts"], "assemblies")
