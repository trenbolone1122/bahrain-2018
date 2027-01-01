#!/usr/bin/env python3
"""Independent transform check: actual PhysX + Newton NPZ -> rig -> USD world.

This never runs a solver. With --control-only, use the downloaded real rig
layer and its saved inventory in place of unneeded heavy geometry streams.
No animation files or meshes are returned from the managed volume.
"""
from __future__ import annotations

import argparse
from collections import Counter
import json
import math
from pathlib import Path
import shutil
import sys
import tempfile

import numpy as np
from pxr import Gf, Usd, UsdGeom

from build import hierarchy, new_stage
from rig import CarRig, unit
from spec import PROJECT, HERE, IDS, ORDER, read_manifest
from verify import check, diff, vec

sys.path.insert(0,str(PROJECT/"setup"))
from newton_link.api import LinkageCache
from newton_link.geometry import quat_to_matrix


def control_file(asset,tmp,records):
    """Reconstruct only the static node names in temporary reference layers."""
    folder = tmp/asset
    folder.mkdir()
    streams = json.loads((records/"carmodel01"/(asset+"-geometry.json")).read_text())["layers"]
    for name,layer in streams.items():
        root = "/Car" if name == "model" else "/Tires"
        stage = new_stage(folder/(name+".usdc"),root)
        for path in layer["parts"]:
            hierarchy(stage,root+"/"+path)
        stage.GetRootLayer().Save()
    path = folder/"car.usd"
    shutil.copyfile(records/"carrig01"/(asset+"-rig.usd"),path)
    return path


def run(args):
    links = LinkageCache(args.links)
    with np.load(args.physics,allow_pickle=False) as source:
        data = {k:source[k] for k in ("time","asset_pos","quat","spin","wheel_steer","compression","car","wheel")}
    check(args.step>=1, "Sample step must be positive")
    check(tuple(data["wheel"])==ORDER==tuple(links.wheel), "Inconsistent corner order")
    check(np.all(links.corners_solved), "Requires a four-corner solve for each car")
    check(len(set(links.asset_id))==links.num_cars>0, "Expected unique linkage assets")
    check(np.all(np.diff(data["time"])>0), "Physics timestamps are out of order")
    info = read_manifest()
    report = dict(physics=args.physics.name,links=args.links.name,
                  check="control layers with empty static component trees" if args.control_only
                  else "full car references",tires=args.tires,step=args.step,usd=list(Usd.GetVersion()),samples={})
    with tempfile.TemporaryDirectory(prefix="link-controls-") as tmp:
        for c,name in enumerate(links.asset_id):
            name = str(name)
            check(name in IDS, f"Unexpected cache car: {name}")
            idx = np.flatnonzero(data["car"]==info[name]["number"])
            check(len(idx)==1,f"Missing or duplicated physics entry {name}")
            j = int(idx[0])
            check(data["car"][j]==links.car[c],f"Physics and linkage entry numbers differ for {name}")
            parts = [info[name]["wheels"][wheel]["links"] for wheel in ORDER]
            check(np.array_equal(links.link_name,[[r["name"] for r in row] for row in parts]),
                  f"Link ordering mismatch for {name}")
            check(np.allclose(links.nominal_length[c],[[r["length_m"] for r in row] for row in parts],
                              atol=1.e-8,rtol=0.),f"Rest length mismatch for {name}")
            file = (control_file(name,Path(tmp),args.records) if args.control_only else
                    (args.directory/info[name]["usd"]).resolve())
            stage = Usd.Stage.CreateInMemory()
            UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
            UsdGeom.SetStageMetersPerUnit(stage,1.)
            model = UsdGeom.Xform.Define(stage,"/Check/Vehicle")
            model.GetPrim().GetReferences().AddReference(str(file))
            check(not stage.GetCompositionErrors(),str(stage.GetCompositionErrors()))
            pos = model.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
            attitude = model.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
            rig = CarRig(stage,"/Check/Vehicle",name)
            rig.tires(args.tires)
            samples = sorted(set(range(0,len(links.time),args.step)) | {len(links.time)-1})
            marks = []
            for f in samples:
                t = float(links.time[f])
                i = int(np.argmin(abs(data["time"]-t)))
                check(abs(float(data["time"][i])-t)<1e-6,f"Unmatched physics timestamp {t}")
                pos.Set(vec(data["asset_pos"][i,j]),f)
                x,y,z,w = map(float,unit(np.asarray(data["quat"][i,j],dtype=np.float64)))
                attitude.Set(Gf.Quatd(w,x,y,z),f)
                rig.drive(f,data["spin"][i,j],data["wheel_steer"][i,j],data["compression"][i,j],
                          links=links.sample(t,car=name))
                marks.append((i,f))
            nodes = {p:stage.GetPrimAtPath("/Check/Vehicle/"+p) for p in
                     [q for wheel in info[name]["wheels"].values()
                      for q in ([wheel["upright"],wheel["spin"]] + [r["path"] for r in wheel["links"]])]}
            peaks = Counter()
            for i,f in marks:
                cache = UsdGeom.XformCache(Usd.TimeCode(f))
                def world(path):
                    return cache.GetLocalToWorldTransform(nodes[path])
                def high(key, value):
                    check(math.isfinite(value),f"{name}: non-finite {key} at {f}")
                    peaks[key] = max(peaks[key],float(value))
                chassis = quat_to_matrix(data["quat"][i,j].astype(float))
                for k,key in enumerate(ORDER):
                    wheel = info[name]["wheels"][key]
                    upright = world(wheel["upright"])
                    high("hub_m",diff(upright.ExtractTranslation(),links.upright_pos_world[f,c,k]))
                    high("upright_rotation",diff(np.asarray(upright)[:3,:3].T,
                                                  chassis @ quat_to_matrix(links.upright_quat[f,c,k])))
                    degrees = nodes[wheel["spin"]].GetAttribute("xformOp:rotateY").Get(f)
                    high("spin_rad",abs(math.radians(degrees)-data["spin"][i,j,k]))
                    for l,arm in enumerate(wheel["links"]):
                        matrix = world(arm["path"])
                        tip = matrix.Transform(vec(arm["out_m"])-vec(arm["in_m"]))
                        inboard = matrix.ExtractTranslation()
                        high("inboard_m",diff(inboard,links.link_in_world[f,c,k,l]))
                        high("outboard_m",diff(tip,links.link_out_world[f,c,k,l]))
                        high("rigid_length_m",abs(diff(inboard,tip)-arm["length_m"]))
                        high("tip_to_upright_m",diff(tip,upright.Transform(vec(arm["out_m"])-vec(wheel["center_m"]))))
            check(peaks["hub_m"]<.0001 and peaks["inboard_m"]<.0001 and peaks["spin_rad"]<1.e-6
                  and peaks["upright_rotation"]<1.e-6
                  and peaks["rigid_length_m"]<2.e-7 and peaks["outboard_m"]<.001
                  and peaks["tip_to_upright_m"]<.001, f"{name}: transform mismatch {peaks}")
            report["samples"][name]=dict(frames=len(marks),rods=len(marks)*sum(map(len,parts)),peak=dict(peaks))
    report["ok"]=True
    return report


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--links",type=Path,required=True)
    p.add_argument("--physics",type=Path,required=True)
    p.add_argument("--control-only",action="store_true")
    p.add_argument("--records",type=Path,default=PROJECT/"setup"/"records")
    p.add_argument("--directory",type=Path,default=HERE)
    p.add_argument("--tires",choices=["dry","wet"],default="dry")
    p.add_argument("--step",type=int,default=1)
    p.add_argument("--out",type=Path)
    args=p.parse_args()
    data=json.dumps(run(args),indent=2,allow_nan=False)
    if args.out:
        args.out.write_text(data+"\n",encoding="utf-8")
    print(data,flush=True)
