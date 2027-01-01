#!/usr/bin/env python3
"""Reopen the real four-car lineup, including both tires and the motion strip.

This is an OpenUSD structural/kinematic check, not an image quality verdict.
The moving fixture uses geometric closure, not the race's Newton simulation.
"""
from __future__ import annotations

import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
import time
import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdShade, UsdPhysics

from build import new_stage
from rig import CarRig, studio_drive
from spec import HERE, IDS, ORDER, COLUMN, DRS, JACK, EYE, FLAP_OPEN_RAD


def check(ok, message):
    if not ok:
        raise RuntimeError(message)


def prim(stage, path):
    p = stage.GetPrimAtPath(path)
    check(bool(p),f"Missing assembly {path}")
    return p


def vec(a):
    return Gf.Vec3d(*map(float,a))


def diff(a,b):
    return float(np.linalg.norm(np.asarray(a)-np.asarray(b)))


def contents(stage, path, info, variant, expected):
    root = prim(stage,path)
    active = root.GetVariantSet("tires").GetVariantSelection()
    check(active == variant, f"Expected {variant} on {path}, got {active}")
    check(not stage.GetCompositionErrors(),f"{path}: {stage.GetCompositionErrors()}")
    counts = Counter()
    bindings, files = set(), set()
    ink = np.asarray(info["tires"][variant]["ink_linear_rgb"])
    cache = UsdGeom.XformCache(Usd.TimeCode(0))
    inverse = cache.GetLocalToWorldTransform(root).GetInverse()
    ground = {k:math.inf for k in ORDER}
    ink_error = {k:math.inf for k in ORDER}
    block, groove = {k:0. for k in ORDER}, {k:math.inf for k in ORDER}
    visor = []
    for p in Usd.PrimRange(root):
        name = str(p.GetPath())[len(path)+1:]
        if p.IsA(UsdShade.Shader) and p.HasAttribute("inputs:file"):
            fn = p.GetAttribute("inputs:file").Get()
            check(fn and fn.resolvedPath and not Path(fn.path).is_absolute() and
                  Path(fn.resolvedPath).is_file(), f"Missing or absolute {name}: {fn}")
            files.add(fn.path)
        if not p.IsA(UsdGeom.Mesh):
            continue
        if UsdGeom.Imageable(p).GetPurposeAttr().Get() == UsdGeom.Tokens.guide:
            continue
        mesh = UsdGeom.Mesh(p)
        material = UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()[0]
        check(material and str(material.GetPath()).startswith(path+"/"),
              f"Binding outside reference scope under {p.GetPath()}")
        bindings.add(str(material.GetPath()))
        counts["meshes"] += 1
        counts["triangles"] += len(mesh.GetFaceVertexCountsAttr().Get())
        if name.startswith("Cockpit/Helmet/Visor/"):
            s = material.ComputeSurfaceSource()[0]
            visor.append(float(s.GetInput("opacity").Get()))
        if "/Spin/Tire/" not in name:
            continue
        k = name.split("/")[1]
        mat = np.asarray(cache.GetLocalToWorldTransform(p) * inverse)
        points = np.asarray(mesh.GetPointsAttr().Get())
        ground[k] = min(ground[k],float((points @ mat[:3,2]).min()+mat[3,2]))
        if "/Lettering/" in name:
            color = mesh.GetDisplayColorAttr().Get()[0]
            ink_error[k] = min(ink_error[k],diff(color,ink))
        if variant == "wet":
            # A section through the central groove should actually be deeper
            # than the rubber blocks, independent of the two material colors.
            band = points[np.abs(points[:,1]) < .014]
            if not len(band):
                continue
            radii = np.hypot(band[:,0],band[:,2])
            if "/WaterChannels/" in name:
                groove[k] = min(groove[k],float(radii.min()))
            elif "/DirectionalBlocks/" in name:
                block[k] = max(block[k],float(radii.max()))
    check(visor and min(visor) >= .9999, f"{path} missing or transmissive visor")
    check(files,f"{path}: missing material textures")
    for key in ("meshes","triangles"):
        total = expected["model"][key]+expected[variant][key]
        check(total == counts[key],f"{path} {variant} composed {key}: {counts[key]} != {total}")
    check(max(map(abs,ground.values()))<.0008, f"{path} {variant} ground error: {ground}")
    check(max(ink_error.values())<1.e-5, f"{path} {variant} sidewall color: {ink_error}")
    channels = None
    if variant == "wet":
        channels = {k:round((block[k]-groove[k])*1000,4) for k in ORDER}
        check(all(3.7 < v < 5.3 for v in channels.values()),
              f"{path}: could not resolve central grooves: {channels}")
    return dict(**counts, bound_materials=len(bindings), textures=sorted(files),
                sidewall_rgb=ink.tolist(), max_ink_error=max(ink_error.values()),
                apex_clearance_mm={k:round(v*1000,5) for k,v in ground.items()},
                central_groove_mm=channels, visor_opacity=min(visor))


def motion(stage,path,info):
    """Endpoint tests on the transforms after they have been serialized."""
    peaks = Counter()
    count = 0
    nodes = {}
    def get(name):
        if name not in nodes:
            nodes[name] = prim(stage,path+"/"+name)
        return nodes[name]
    def high(k,value):
        peaks[k] = max(peaks[k],float(value))
    def pose(name):
        return cache.GetLocalToWorldTransform(get(name))*inverse
    def follow(name, reference, center):
        p = get(name)
        a,b = (p.GetAttribute("rig:"+k).Get() for k in ("inboard","outboard"))
        high("max_flex_tip_error_m", diff(pose(name).Transform(b-a),
                                         reference.Transform(b-vec(center))))
    for frame in range(51):
        cache = UsdGeom.XformCache(Usd.TimeCode(frame))
        inverse = cache.GetLocalToWorldTransform(prim(stage,path)).GetInverse()
        for k in ORDER:
            w = info["wheels"][k]
            upright,axle,spin = (pose(w[key]) for key in ("upright","axle","spin"))
            for part in ("duct","caliper"):
                high("max_stationary_brake_error",diff(pose(w[part]),axle))
            for part in ("rim","hub","tire","disc"):
                high("max_spin_group_error",diff(pose(w[part]),spin))
            high("spin_vs_axle_change",diff(spin,axle))
            high("peak_jounce_m",upright.ExtractTranslation()[2]-w["center_m"][2])
            x = upright.TransformDir(Gf.Vec3d(1.,0.,0.))
            if w["steered"]:
                high("peak_heading_rad",abs(math.atan2(x[1],x[0])))
            for part in w["links"]:
                a,b = vec(part["in_m"]),vec(part["out_m"])
                rod = pose(part["path"])
                distal = rod.Transform(b-a)
                joint = upright.Transform(b-vec(w["center_m"]))
                high("max_outboard_gap_m",diff(distal,joint))
                high("max_length_error_m",abs(diff(distal,rod.ExtractTranslation())-part["length_m"]))
                if part["inboard_joint"] == "fixed_ball":
                    high("max_anchor_drift_m",diff(rod.ExtractTranslation(),a))
                high("max_rod_scale_error",abs(rod.GetDeterminant()-1.))
                count += 1
            for part in w["services"]:
                follow(part["path"],upright,w["center_m"])
        flap = pose(info["drs"]["path"])
        piston = pose(info["drs"]["actuator"])
        high("max_actuator_gap_m",diff(flap.Transform(vec(EYE)-vec(DRS)),
                                      piston.Transform(vec(EYE)-vec(JACK))))
        high("max_hinge_drift_m",diff(flap.ExtractTranslation(),DRS))
        high("flap_open_rad",abs(math.atan2(flap[2][0],flap[2][2])))
        column = pose(info["cockpit"]["path"])
        high("column_rotation",diff(column.TransformDir(Gf.Vec3d(0.,0.,1.)),[0.,0.,1.]))
        for side in ("L","R"):
            follow("Cockpit/Sleeve"+side,column,COLUMN)
    for name,value in peaks.items():
        if name.startswith("max_"):
            check(value < 2.e-6,f"{path}: {name} {value}")
    check(abs(peaks["flap_open_rad"]+FLAP_OPEN_RAD)<1e-6,
          f"{path}: DRS did not fully open")
    check(peaks["column_rotation"]>.9 and peaks["peak_heading_rad"]>.19 and
          peaks["spin_vs_axle_change"]>2. and peaks["peak_jounce_m"]>.017,
          f"{path}: motion too small: {peaks}")
    return dict(samples=51,structural_rod_samples=count,**peaks)


def verify(directory,output):
    start = time.monotonic()
    manifest = json.loads((directory / "manifest.json").read_text())
    check(set(manifest) == set(IDS),"Incomplete or unsupported manifest")
    report = dict(ok=False,usd=list(Usd.GetVersion()),car_count=len(manifest),
                  scope="OpenUSD. Geometric test poses only, not a Newton solve or renderer check.",
                  animation="rig_test.usdc",checks={})
    temp = directory / f"rig_test.building-{os.getpid()}.usdc"
    stage = new_stage(temp,"/Garage")
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(50)
    stage.SetFramesPerSecond(50)
    stage.SetTimeCodesPerSecond(50)
    for i, (asset, info) in enumerate(manifest.items()):
        file = directory / info["usd"]
        check(not Path(info["usd"]).is_absolute(), f"Non-portable manifest reference {file}")
        source = Usd.Stage.Open(str(file))
        check(source and source.GetDefaultPrim() and str(source.GetDefaultPrim().GetPath())=="/Car"
              and UsdGeom.GetStageMetersPerUnit(source)==1.0
              and UsdGeom.GetStageUpAxis(source)==UsdGeom.Tokens.z, f"{asset} prim, scale or axes")
        for layer in source.GetUsedLayers():
            for ref in layer.GetExternalReferences():
                check(not Path(ref).is_absolute(),f"{asset} absolute reference {ref}")
        check(not source.GetCompositionErrors(),f"{asset} {source.GetCompositionErrors()}")
        check(UsdPhysics.CollisionAPI(prim(source,"/Car/"+info["chassis_proxy"])).GetCollisionEnabledAttr().Get(),
              f"{asset} collision proxy missing")
        for w in info["wheels"].values():
            p = prim(source,"/Car/"+w["wheel_query"])
            check(p.GetAttribute("rig:queryOnly").Get(),f"{asset} query proxy missing")
        path = "/Garage/"+asset
        model = UsdGeom.Xform.Define(stage,path)
        model.GetPrim().GetReferences().AddReference("./"+info["usd"])
        model.AddTranslateOp().Set(Gf.Vec3d(0.,(1.5-i)*2.7,0.))
        studio_drive(CarRig(stage,path,asset))
        del source
    check(not stage.GetCompositionErrors(),str(stage.GetCompositionErrors()))
    stage.GetRootLayer().Save()
    del stage
    test = directory / "rig_test.usdc"
    os.replace(temp,test)
    stage = Usd.Stage.Open(str(test))
    check(stage and not stage.GetCompositionErrors(),"Failed to reopen the combined sample cache")
    stage.SetEditTarget(stage.GetSessionLayer())
    for asset,info in manifest.items():
        path = "/Garage/"+asset
        print("Reopened",asset,flush=True)
        record = {}
        geometry = json.loads((directory / asset / "geometry.json").read_text())["layers"]
        rig = CarRig(stage,path,asset)
        record["motion"] = motion(stage,path,info)
        b = UsdGeom.BBoxCache(Usd.TimeCode(0),[UsdGeom.Tokens.default_])
        box = b.ComputeUntransformedBound(rig.root).ComputeAlignedRange()
        record["bounds_m"] = [list(box.GetMin()),list(box.GetMax())]
        dims = box.GetSize()
        check(5.1<dims[0]<6.0 and 1.8<dims[1]<2.25 and .9<dims[2]<1.5,
              f"{asset} dimensions unexpected: {dims}")
        for variant in ("dry","wet"):
            rig.tires(variant)
            record[variant] = contents(stage,path,info,variant,geometry)
        rig.tires("dry")
        report["checks"][asset] = record
        print(asset, "dry",record["dry"]["triangles"],"wet",record["wet"]["triangles"],
              "max rod gap",record["motion"]["max_outboard_gap_m"],flush=True)
    report["rod_samples"] = sum(row["motion"]["structural_rod_samples"] for row in report["checks"].values())
    report["seconds"] = round(time.monotonic()-start,3)
    report["ok"] = True
    output.write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
    print("PASS",test,"and",output,"| structural rod samples:", report["rod_samples"])
    return report


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--directory",type=Path,default=HERE)
    p.add_argument("--out",type=Path)
    args=p.parse_args()
    verify(args.directory.resolve(),args.out or args.directory/"verification.json")
