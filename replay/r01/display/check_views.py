#!/usr/bin/env python3
"""Project the actual animated art through the accepted lens and board pose.

Default: build a tiny C++ fixture and apply track/boards.py in the session
layer. With --entry .../SakhirBoards.usda, only inspect a composed track.
No camera position, layer, image or material is modified in either check.
"""
import argparse
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import numpy as np
from pxr import Usd, UsdGeom

import author
from author import require
sys.path.insert(0,str(author.HERE.parent/"track"))
sys.path.insert(0,str(author.ROOT/"setup/targets/candidates"))
import boards
import edition_check as measured


def drawing(stage,panel,frame):
    path = author.DISPLAY+"/"+panel
    parent = stage.GetPrimAtPath(path)
    names = [c.GetName() for c in parent.GetChildren()
             if UsdGeom.Imageable(c).ComputeVisibility(frame)==UsdGeom.Tokens.inherited]
    want = author.state_name(panel,author.expected(frame)[panel=="Edition"])
    require(names==[want],f"f{frame}: visible {names}, expected {want}")
    prim = stage.GetPrimAtPath(path+"/"+want)
    matrix = np.asarray(UsdGeom.XformCache(Usd.TimeCode(frame)).GetLocalToWorldTransform(prim))
    return want,matrix,author.read_picture(stage,str(prim.GetPath()))


def anchors(picture,title):
    """Recover hub centres at their real relief and title ends at half height."""
    meshes,xyz,_ = picture
    require(len(title[0])==1 and title[0][0] in meshes,"Static title differs between states")
    local = (title[1]-boards.OLD) @ boards.SOURCE.T
    lo,hi = local.min(0),local.max(0)
    ends = np.stack((lo,hi))
    ends[:,1:] = .5*(lo[1:]+hi[1:])
    ends = boards.OLD + ends @ boards.SOURCE
    # bh_sign.cpp builds every complete hub as a triangle fan.
    hubs = []
    for x in (-8.24,-5.22,-2.19):
        aim = boards.OLD + np.array([x,.08,.0076]) @ boards.SOURCE
        error = np.linalg.norm(xyz-aim,axis=1)
        if meshes==title[0]:
            require(error.min()>1.,"A hub remained visible after the title cut")
            hubs.append(np.full(3,np.nan))
        else:
            require(error.min()<.00015,"Missing hub in lit tyre")
            hubs.append(xyz[error.argmin()])
    return np.vstack((hubs,ends))


def audit(entry,session_pose):
    stage = Usd.Stage.OpenMasked(str(entry),author.MASK)
    require(stage and not stage.GetCompositionErrors(),"Broken display assembly")
    proposed,_ = boards.pose(boards.CENTER,boards.YAW,boards.SIZE)
    if session_pose:
        with Usd.EditContext(stage,stage.GetSessionLayer()):
            boards.artwork(stage,proposed)
    lens = measured.Lens(original=False)
    name,m,(_,pit,_) = drawing(stage,"Pit",60)
    require(name=="Pirelli" and np.array_equal(m,np.eye(4)),"Pit changed placement or clock")
    # Extract the corners from the actual lit substrate, not the later DHL picture.
    corners = np.array([pit[np.argmax(pit[:,1]*y+pit[:,2]*z)]
                        for y,z in [(-1,1),(1,1),(1,-1),(-1,-1)]])
    uv = lens.px(60,corners)
    err = np.linalg.norm(uv-measured.PIT60,axis=1).max()
    require(err<3.5,"Pit f60 corner discrepancy")
    print(f"Pit f60 {name}: {uv.round(1).tolist()}, max observed corner error {err:.2f} px")
    title = drawing(stage,"Edition",846)[2]
    print("Frame state    title left old -> corrected (target)       art RMS old -> corrected")
    scores = {"S4":[],"S5":[]}
    for n,ref in sorted((measured.FIT|measured.CHECK).items()):
        state,m,picture = drawing(stage,"Edition",n)
        require(np.allclose(m,proposed,rtol=0,atol=1e-8),"Unexpected or moving Edition pose")
        points = anchors(picture,title)
        chosen = [i for i,x in enumerate(ref[:5]) if x is not None]
        xyz = points[chosen]
        observed = np.array([ref[i] for i in chosen])
        old,new = lens.px(n,xyz),lens.px(n,xyz @ m[:3,:3]+m[3,:3])
        k = chosen.index(3)
        residual = np.stack((old-observed,new-observed),axis=1)
        scores["S4" if n<960 else "S5"].extend(residual)
        rms = np.sqrt(np.mean((residual**2).sum(axis=-1),axis=0))
        print(f"{n:4d} {state} {old[k].round(1)} -> {new[k].round(1)} ({ref[3]})"
              f"  {rms[0]:.1f} -> {rms[1]:.1f}")
    for shot,values in scores.items():
        a = np.asarray(values)
        rms = np.sqrt(np.mean((a*a).sum(axis=-1),axis=0))
        print(f"{shot} {len(a)} lit anchor clicks: RMS {rms[0]:.2f} -> {rms[1]:.2f} px,"
              f" corrected mean signed delta (x,y) {a[:,1,:].mean(0).round(2)} px")
    print("Projection only: 1920x1080, unoccluded. No lighting, motion blur or render.")


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--entry",type=Path)
    args=cli.parse_args()
    if args.entry:
        audit(args.entry,False)
        return
    with TemporaryDirectory(prefix="sakhir-views-") as d:
        tmp = Path(d)
        track,out = tmp/"SakhirPilot.usdc",tmp/"output"
        rows = author.read_clock(author.ROOT/"setup/targets/cameras.csv")
        exe = author.compile_source(tmp)
        author.original_fixture(exe,track)
        author.build(exe,track,out,rows)
        audit(out/author.ENTRY,True)


if __name__=="__main__":
    main()
