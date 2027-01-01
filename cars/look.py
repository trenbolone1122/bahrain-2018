"""Optional shot-level car materials. Use a fresh layer for each comparison.

    python cars/look.py matched-dry.usdc dry-paint.usda --silver-metal .78
    python cars/look.py matched-wet.usdc wet-paint.usda --silver 0
    python cars/look.py dry.usda dry-relit.usda --profile relit --silver-metal .76 --strict

The CLI writes a new, thin layer and never saves a source. In Python, call
apply(stage, ...) on a new shot after references and tire selections. The
caller owns the edit target and saving. No image, transform, light or lens edits.
"""
import argparse
from collections import Counter
import json
import os
from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade


# sRGB palette keys from apex/rival.cpp; the editable target swatches are
# hypotheses, not sampled albedos. Compare against the same exposure and lens.
PAINT = {
    "VJM11_31": [("pink", "E88FC8", "DF77B7")],  # includes pink halo facings
    "MCL33_14": [("papaya", "FF8000", "FF9108"),
                 ("blue", "14289B", "23336D"), ("blue", "4FA6E6", "6299BE")],
    "RS18_27": [("yellow", "F2D200", "EED90A")],
    "W09_44": [],
}
# Keep the paintstudy02 targets as the default. The optional relit profile
# accounts for the bounce light and highlight roll-off of response-relit.
# Only two matching PAINT swatches change. These are fixed diffuse pigments,
# not camera-space color corrections; no shader varies from shot to shot.
PROFILES = {
    "study": {},
    "relit": {"papaya": "C45C00", "yellow": "9D8900"},
}
SHELL = {"VJM11_31": "D598BA", "MCL33_14": "839AC0", "RS18_27": "D7BD72",
         "W09_44": "77B5B8"}
MAPS = {"bh_monocoque_v1.png", "bh_cover_v1.png", "body_airbox_v3.png"}
DIALS = ("silver", "pink", "hype", "papaya", "blue", "yellow", "rubber", "helmet")
FLAKE_ROUGHNESS = (.25 ** 4 + .0100 * .92 ** 2) ** .25  # apex/shading.cuh PAINT_, vis=0


def _linear(code):
    def linear(c):
        return c / 12.92 if c <= .04045 else ((c + .055) / 1.055) ** 2.4
    return Gf.Vec3f(*(linear(b / 255.) for b in bytes.fromhex(code)))


def _same(a, b):
    return max(abs(x - y) for x, y in zip(a, b)) < 2e-5


def _mix(shader, weight, **values):
    for key, target in values.items():
        attr = shader.GetAttribute("inputs:" + key)
        if not attr or attr.HasAuthoredConnections() or attr.GetNumTimeSamples():
            raise ValueError(f"Not a constant PreviewSurface parameter: {shader.GetPath()}.{key}")
        start = attr.Get()
        if not attr.Set(start + (target - start) * weight):
            raise ValueError(f"Cannot override {attr.GetPath()}")


def _materials(root, group, finish):
    folder = root.GetPrimAtPath(group + "/Looks" if group else "Looks")
    if not folder:
        return
    # The optional flap backing adds a sibling while the caller iterates.
    for material in list(folder.GetChildren()):
        if not material.IsA(UsdShade.Material) or material.GetCustomDataByKey("bridge:finish") != finish:
            continue
        shader = material.GetChild("Surface")
        if shader and shader.GetAttribute("info:id").Get() == "UsdPreviewSurface":
            yield material, shader


def _bound(root, component, material):
    geo = root.GetPrimAtPath(component + "/Geometry")
    if not geo:
        return []
    return [mesh for mesh in geo.GetChildren() if mesh.IsA(UsdGeom.Mesh)
            and mesh.GetRelationship("material:binding").GetTargets() == [material.GetPath()]]


def _flap(root, white, weight):
    # The white on #31 is shared with nose, sidepods and other graphics.
    # Derive only the DRS backing and leave the dark wordmark untouched.
    meshes = _bound(root, "Aero/Rear/Flap", white)
    if not meshes:
        return 0
    stage = root.GetStage()
    path = white.GetPath().GetParentPath().AppendChild("FlapBacking_" + white.GetName())
    if stage.GetPrimAtPath(path):
        raise ValueError(f"Already present: {path}; start from the clean source")
    film = UsdShade.Material.Define(stage, path)
    film.GetPrim().GetReferences().AddInternalReference(white.GetPath())
    _mix(film.GetPrim().GetChild("Surface"), weight,
         diffuseColor=_linear("C7C7C9"), roughness=.36, clearcoatRoughness=.12)
    for mesh in meshes:
        UsdShade.MaterialBindingAPI(mesh).Bind(film)
    return len(meshes)


def _car(root, asset, w, silver_metal, targets):
    count, maps = Counter(), set()
    for material, shader in _materials(root, "", "PAINT"):
        diffuse = shader.GetAttribute("inputs:diffuseColor")
        if diffuse.HasAuthoredConnections():
            if asset == "W09_44" and w["silver"]:
                tex = material.GetChild("Albedo")
                value = tex.GetAttribute("inputs:file").Get() if tex else None
                if value and Path(value.path).name in MAPS:
                    _mix(shader, w["silver"], roughness=FLAKE_ROUGHNESS, metallic=silver_metal)
                    count["silver"] += 1
                    maps.add(Path(value.path).name)
            continue
        c = diffuse.Get()
        if c is None:
            continue
        if (w["helmet"] and _same(c, (.46, .48, .50))
                and _bound(root, "Cockpit/Helmet/Shell", material)):
            _mix(shader, w["helmet"], diffuseColor=_linear(SHELL[asset]))
            count["helmet"] += 1
        elif asset == "VJM11_31" and w["hype"] and _same(c, _linear("ECECEE")):
            count["hype"] += _flap(root, material, w["hype"])
        else:
            for key, original, target in PAINT[asset]:
                if w[key] and _same(c, _linear(original)):
                    _mix(shader, w[key], diffuseColor=_linear(targets.get(key, target)))
                    count[key] += 1
                    break
    if w["rubber"]:
        # Only the active variant's dark, neutral tire elastomer. No printed
        # compounds, mould letters, dirt, rim, gaiter, cockpit or channel ink.
        for corner in ("FL", "FR", "RL", "RR"):
            group = f"Corners/{corner}/Upright/Axle/Spin/Tire"
            for _, shader in _materials(root, group, "RUBBER"):
                diffuse = shader.GetAttribute("inputs:diffuseColor")
                c = diffuse.Get()
                if (c is None or diffuse.HasAuthoredConnections() or min(c) < .004
                        or max(c) > .021 or max(c) - min(c) > .0021):
                    continue
                luma = .2126 * c[0] + .7152 * c[1] + .0722 * c[2]
                warm = Gf.Vec3f(1.075, .988, .899) * luma
                _mix(shader, w["rubber"], diffuseColor=warm)
                count["rubber"] += 1
    expected = {"helmet", "rubber"} | {item[0] for item in PAINT[asset]}
    expected.update({"VJM11_31": ["hype"], "W09_44": ["silver"]}.get(asset, []))
    missed = sorted(key for key in expected if w[key] and not count[key])
    if asset == "W09_44" and w["silver"]:
        missed.extend(sorted(MAPS - maps))
    return dict(asset=asset, tires=root.GetVariantSet("tires").GetVariantSelection(),
                updated=dict(count), missed=missed)


def apply(stage, strength=1., *, silver_metal=.92, profile="study", roots=None, strict=False, **dials):
    """Apply once to a clean shot. `roots` may list arbitrary referenced car paths.

    All strengths multiply the global strength and default to 1. Silver keeps
    source metallic unless explicitly specified. profile="relit" replaces only
    the papaya and yellow targets; their zero settings retain the original
    source colors under either profile. Returns per-car diagnostics.
    """
    if profile not in PROFILES:
        raise ValueError(f"Unknown paint profile {profile!r}; choose from {tuple(PROFILES)}")
    if set(dials) - set(DIALS):
        raise ValueError(f"Unknown controls: {set(dials) - set(DIALS)}")
    for key, value in dict(dials, strength=strength, silver_metal=silver_metal).items():
        if not 0 <= value <= 1:
            raise ValueError(f"{key} must be in [0, 1]")
    w = {key: strength * dials.get(key, 1.) for key in DIALS}
    layer = stage.GetEditTarget().GetLayer()
    if roots is None:
        cars = stage.GetPrimAtPath("/World/Cars")
        roots = [c.GetPath() for c in cars.GetChildren()] if cars else []
        roots.extend(["/Car", "/Studio/Car"])
    report = {}
    for path in roots:
        root = stage.GetPrimAtPath(path)
        asset = root.GetAttribute("rig:assetId").Get() if root else None
        if asset not in PAINT:
            continue
        if root.IsInstance() or layer.GetPropertyAtPath(root.GetPath().AppendProperty("rig:assetId")):
            raise ValueError(f"{path}: use a non-instanceable reference on a new shot layer")
        result = _car(root, asset, w, silver_metal, PROFILES[profile])
        if strict and result["missed"]:
            raise ValueError(f"{path}: missing targets {result['missed']}")
        report[str(path)] = result
    if not report:
        raise ValueError("No prepared car references; supply roots or use /World/Cars/*, /Car or /Studio/Car")
    return report


def jacket(source, output, **settings):
    src = Path(source).resolve(strict=True)
    dest = Path(output).absolute()
    if os.path.lexists(dest):
        raise FileExistsError(f"Refusing to replace {dest}")
    # Resolve both sides of the same mounted volume. Resolving only the input
    # bakes the remote worker's private mount alias into an otherwise relative path.
    dest = dest.parent.resolve(strict=True) / dest.name
    if dest.suffix not in {".usd", ".usda", ".usdc"}:
        raise ValueError("Expected a .usd, .usda or .usdc output")
    base = Sdf.Layer.FindOrOpen(str(src))
    if not base:
        raise ValueError(f"Cannot read {src}")
    rel = os.path.relpath(src, dest.parent).replace(os.sep, "/")
    stage = Usd.Stage.CreateNew(str(dest))
    try:
        layer = stage.GetRootLayer()
        for key in ("defaultPrim", "framesPerSecond", "timeCodesPerSecond", "startTimeCode",
                    "endTimeCode", "upAxis", "metersPerUnit", "kilogramsPerUnit", "renderSettingsPrimPath"):
            if base.pseudoRoot.HasInfo(key):
                layer.pseudoRoot.SetInfo(key, base.pseudoRoot.GetInfo(key))
        layer.subLayerPaths = [rel if rel.startswith("../") else "./" + rel]
        report = apply(stage, **settings)
        if stage.GetCompositionErrors():
            raise ValueError(stage.GetCompositionErrors())
        if not layer.Save():
            raise OSError(f"Could not save {dest}")
    except Exception:
        dest.unlink(missing_ok=True)
        raise
    return report


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("source", type=Path)
    p.add_argument("output", type=Path)
    p.add_argument("--root", action="append", dest="roots", help="Explicit car prim path; repeatable")
    p.add_argument("--strict", action="store_true", help="Fail if any enabled target group is absent")
    p.add_argument("--profile", choices=tuple(PROFILES), default="study",
                   help="study: original A/B; relit: orange/yellow compensation for matched fill")
    p.add_argument("--silver-metal", type=float, default=.92, help="Silver metallic target, .92 keeps original")
    for key in ("strength", *DIALS):
        p.add_argument("--" + key, type=float, default=1., help="Linear mix, 0 (off) to 1 (full)")
    print(json.dumps(jacket(**vars(p.parse_args())), indent=2))


if __name__ == "__main__":
    main()
