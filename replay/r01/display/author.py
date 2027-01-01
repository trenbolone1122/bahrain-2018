#!/usr/bin/env python3
"""Editable, physically placed pit and Turn 1 LED sequences, not an image overlay.

python -B replay/r01/display/author.py --fixtures
python -B replay/r01/display/author.py --track PATH/track/look01/SakhirPilot.usda --out PATH/display
python -B replay/r01/display/author.py --verify-only --out PATH/display

Use SakhirDisplay.usda in place of SakhirPilot.usda. Only the frozen pair
of pictures is hidden; their housings and all other track art stay in place.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
BRIDGE = ROOT/"setup/bridge"
APEX = ROOT/"apex"
sys.path.insert(0,str(BRIDGE))
from bridge import import_scene

FPS, FRAMES = 50, 1094
TRACK = "/World/Track"
DISPLAY = TRACK+"/Display"
FROZEN = DISPLAY+"/Geometry"
LOOKS = DISPLAY+"/PanelLooks"
ENTRY = "SakhirDisplay.usda"
PANELS = "Panels.usdc"
PIT = ("Pirelli","White","DHL")
EDITION = (0,*range(4,22),*range(45,61))
MASK = Usd.StagePopulationMask([DISPLAY])
LED_SCALE = 1./1024  # look01, checked against the original display after composition
VIEWS = (60,74,75,204,205,720,742,746,750,757,787,844,846,985,1000,1045,1049,1053,1060,1093)
TOKENS = UsdGeom.Tokens


def require(value, message):
    if not value:
        raise ValueError(message)


def relative(source, folder):
    path = Path(os.path.relpath(source,folder)).as_posix()
    return path if path.startswith("../") else "./"+path


def compile_source(work):
    exe = work/"display"
    subprocess.run([os.environ.get("CXX","g++"), "-std=c++17", "-O2", "-pipe", "-ffp-contract=off",
                    "-ffunction-sections", "-fdata-sections", "-Wl,--gc-sections",
                    "-I"+str(APEX), "-I"+str(BRIDGE), HERE/"capture.cpp",
                    APEX/"scene.cpp", APEX/"bh_barrier.cpp", APEX/"bh_sign.cpp",
                    "-o", exe], check=True)
    return exe


def expected(n):
    """Independent integer-frame check on the original C++ live clock.

    The 154-frame loop restarts at 846 and 1000. Only the pass crossing
    S3/S4 starts five frames later than a regular loop, at 697 not 692.
    """
    pit = int(n>=75)+int(n>=205)
    k = n-697 if 692 <= n <= 845 else (n-1000)%154
    if n < 306 or k < 0:
        edition = 60
    elif k < 4:
        edition = 0
    elif k < 45:
        edition = min(k,21)
    else:
        edition = min(k,60)
    return pit,edition


def read_clock(file):
    with file.open(newline="") as src:
        rows = list(csv.DictReader(src))
    require(len(rows) == FRAMES, "Require the 1094-frame live broadcast clock")
    for i,r in enumerate(rows):
        require(int(r["frame"]) == i and float(r["time"]) == (i-(167.5 if i<306 else 162))/FPS
                and 0. < float(r["shutter"]) < 1/FPS, f"Bad race clock at {i}")
    return rows


def program(exe, rows):
    raw = subprocess.check_output([exe,"keys"], text=True,
                                  input="\n".join(r["time"] for r in rows)+"\n")
    values = [int(s) for s in raw.split()]
    states = [(v%3,v//3) for v in values]
    require(states == [expected(i) for i in range(FRAMES)], "C++ and independently checked clocks disagree")
    require(sorted(set(x[1] for x in states)) == list(EDITION), "Incomplete Edition program")
    return states


def new_stage(path):
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageMetersPerUnit(stage,1.)
    UsdGeom.SetStageUpAxis(stage,TOKENS.z)
    stage.SetFramesPerSecond(FPS)
    stage.SetTimeCodesPerSecond(FPS)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(FRAMES-1)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage,"/World").GetPrim())
    return stage


def state_name(panel, value):
    return PIT[value] if panel == "Pit" else f"Step_{value:03d}"


def author_picture(stage, exe, panel, seconds, key, path, looks):
    source = exe.parent/"picture.bhs"
    actual,pit,edition = map(int,subprocess.check_output(
        [exe,panel,str(seconds),source],text=True).split())
    require(actual == key, f"Unexpected C++ drawing at {seconds}")
    count = {"Pit":pit,"Edition":edition,"Both":pit+edition}[panel]

    def emission(mesh,material,chunk):
        # Use the unscaled input each time: an identical material can occur
        # in many drawings and must see the look01 correction exactly once.
        require(max(chunk.material.emit)>0, f"Unlit LED material at {mesh.GetPath()}")
        surface = UsdShade.Shader(material.GetPrim().GetChild("Surface"))
        surface.GetInput("emissiveColor").Set(Gf.Vec3f(*chunk.material.emit)*LED_SCALE)

    stat = import_scene(stage,path,source,exe.parent,looks_path=looks,mesh_hook=emission)
    source.unlink()
    require(stat["triangles"] == count and not stat["lights"] and not stat["quantized_materials"]
            and not stat["emitter_proxy_triangles"], f"Lossy or unexpected drawing at {path}")
    return stat


def original_fixture(exe, path):
    """The actual C++ frozen snapshot in a tiny track shell, for the local test only."""
    stage = new_stage(path)
    track = UsdGeom.Xform.Define(stage,TRACK).GetPrim()
    weather = track.GetVariantSets().AddVariantSet("weather")
    for mode in ("dry","wet"):
        weather.AddVariant(mode)
    weather.SetVariantSelection("dry")
    stat = author_picture(stage,exe,"Both",8.9,182,DISPLAY,DISPLAY+"/Looks")
    require((stat["triangles"],stat["meshes"],stat["vertices"]) == (6014,26,6458),
            "Frozen C++ fixture no longer matches the Sakhir capture")
    stage.GetRootLayer().Save()


def draw(stage, exe, rows, panel, values):
    path = DISPLAY+"/"+panel
    container = UsdGeom.Xform.Define(stage,path).GetPrim()
    # No transform here. The T1 housing and Edition art can receive the same
    # stronger placement opinion; never move the pit panel with the T1 board.
    label = container.CreateAttribute("display:drawing",Sdf.ValueTypeNames.Token)
    label.Set(state_name(panel,values[0]))
    switches = [i for i,x in enumerate(values) if i==0 or x!=values[i-1]]
    for i in switches:
        label.Set(state_name(panel,values[i]),i-.5)
    stats = {}
    for key in sorted(set(values)):
        frame = values.index(key)
        name = state_name(panel,key)
        group = path+"/"+name
        p,e = expected(frame)
        stat = author_picture(stage,exe,panel,rows[frame]["time"],p+3*e,group,LOOKS)
        imageable = UsdGeom.Imageable(stage.GetPrimAtPath(group))
        vis = imageable.CreateVisibilityAttr()
        def visibility(i):
            return TOKENS.inherited if values[i]==key else TOKENS.invisible
        vis.Set(visibility(0))
        # Tokens are held, never blended. The source director changes the
        # drawn picture once per exposure, not at each motion-blur sample.
        for i in switches:
            if not i or key in (values[i-1],values[i]):
                vis.Set(visibility(i),i-.5)
        stats[name] = dict(first_frame=frame, triangles=stat["triangles"], meshes=stat["meshes"])
    return dict(states=stats, changes=len(switches)-1)


def build(exe,track,out,rows):
    require(track.is_file(),f"Missing look01 source: {track}")
    files = (PANELS,ENTRY,"display.json","verify.json")
    require(not any((out/f).exists() for f in files),f"Will not overwrite existing display in {out}")
    states = program(exe,rows)
    stage = new_stage(exe.parent/PANELS)
    UsdGeom.Xform.Define(stage,TRACK)
    display = UsdGeom.Xform.Define(stage,DISPLAY).GetPrim()
    display.SetDocumentation("Original bh::display drawings. Race-time clock; one held state per physical panel.")
    info = dict(entry=ENTRY,source=relative(track,out),fps=FPS,frames=FRAMES,
                led_scale=LED_SCALE,source_clock="bh::displayKey(camera CSV race seconds)",
                loop_frames=154,late_start_frame=697)
    for k,panel in enumerate(("Pit","Edition")):
        info[panel] = draw(stage,exe,rows,panel,[s[k] for s in states])
    info["materials"] = len(stage.GetPrimAtPath(LOOKS).GetChildren())
    stage.GetRootLayer().Save()
    del display,stage
    # Construct the light wrapper without opening the rest of the track.
    entry = new_stage(exe.parent/ENTRY)
    frozen = entry.OverridePrim(FROZEN)
    frozen.CreateAttribute("visibility",Sdf.ValueTypeNames.Token,custom=False).Set(TOKENS.invisible)
    entry.GetRootLayer().Save()
    del entry
    layer = Sdf.Layer.FindOrOpen(str(exe.parent/ENTRY))
    layer.subLayerPaths = ["./"+PANELS,info["source"]]
    layer.Save()
    del layer
    out.mkdir(parents=True,exist_ok=True)
    for file in (PANELS,ENTRY):
        shutil.copyfile(exe.parent/file,out/file)
    info["panel_bytes"] = (out/PANELS).stat().st_size
    (out/"display.json").write_text(json.dumps(info,indent=2,allow_nan=False)+"\n")
    print(f"Display: {len(PIT)} pit ads + {len(EDITION)} T1 drawings, {info['panel_bytes']} bytes",flush=True)


def read_picture(stage,path):
    """Digest actual world-placed triangles, normals, UVs and emission, independent of mesh names."""
    geo = stage.GetPrimAtPath(path+"/Geometry")
    require(geo and geo.GetChildren(),f"No geometry at {path}")
    signatures,vertices,count = [],[],0
    for prim in geo.GetChildren():
        mesh = UsdGeom.Mesh(prim)
        require(mesh and mesh.GetSubdivisionSchemeAttr().Get()==TOKENS.none,f"Unexpected mesh {prim}")
        xyz = np.asarray(mesh.GetPointsAttr().Get())
        uv = UsdGeom.PrimvarsAPI(mesh).GetPrimvar("st")
        faces = np.asarray(mesh.GetFaceVertexCountsAttr().Get())
        require(len(xyz)>0 and np.isfinite(xyz).all() and np.all(faces==3),f"Invalid panel geometry {prim}")
        count += len(faces)
        mat = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()[0]
        shader = mat.ComputeSurfaceSource()[0] if mat else None
        require(shader and shader.GetIdAttr().Get()=="UsdPreviewSurface",f"Lost LED surface at {prim}")
        emit = shader.GetInput("emissiveColor").Get()
        require(0. < max(emit) < 2.*LED_SCALE, f"Invalid look01 emission at {prim}")
        h = hashlib.sha256()
        for array in (xyz,mesh.GetNormalsAttr().Get(),uv.Get(),mesh.GetFaceVertexIndicesAttr().Get(),
                      np.asarray(emit,dtype=np.float32)):
            h.update(np.asarray(array).tobytes())
        signatures.append(h.hexdigest())
        vertices.append(xyz)
    return signatures,np.vstack(vertices),count


def project(row,xyz,matrix):
    """Non-occlusion projection of actual lit vertices; no camera or pixel edits."""
    def vec(name):
        return np.array([float(row[name+"_"+k]) for k in "xyz"])
    def unit(v):
        return v / np.linalg.norm(v)
    eye = vec("eye")
    forward = unit(vec("target")-eye)
    right = unit(np.cross(forward,vec("up")))
    up = np.cross(right,forward)
    m = np.asarray(matrix)
    world = xyz @ m[:3,:3]+m[3,:3]
    delta = world-eye
    depth = delta @ forward
    require(np.min(depth) > 0., f"Near-plane crossing at f{row['frame']}")
    pixels = [960.,540.]+(delta @ np.stack((right,-up),axis=1))*float(row["focal_px"])/depth[:,None]
    return np.round(np.r_[pixels.min(axis=0),pixels.max(axis=0)],2).tolist()


def verify(out,rows,entry=None):
    info = json.loads((out/"display.json").read_text())
    path = entry or out/ENTRY
    stage = Usd.Stage.OpenMasked(str(path),MASK)
    require(stage and not stage.GetCompositionErrors(),f"Broken display composition: {path}")
    require(UsdGeom.GetStageMetersPerUnit(stage)==1. and UsdGeom.GetStageUpAxis(stage)==TOKENS.z
            and stage.GetTimeCodesPerSecond()==FPS and stage.GetFramesPerSecond()==FPS
            and stage.GetDefaultPrim().GetPath()==Sdf.Path("/World"),"Unexpected display units or clock")
    if entry is None:
        require(list(stage.GetRootLayer().subLayerPaths)==["./"+PANELS,info["source"]]
                and not Path(info["source"]).is_absolute(),"Non-relative track assembly")
    old = UsdGeom.Imageable(stage.GetPrimAtPath(FROZEN))
    require(old and old.ComputeVisibility()==TOKENS.invisible,"Frozen display is still visible")
    snapshot,_,frozen_count = read_picture(stage,DISPLAY)
    require((len(snapshot),frozen_count)==(26,6014),"Unexpected source snapshot")
    report = dict(usd=list(Usd.GetVersion()),entry=path.name,frames=len(rows),led_scale=LED_SCALE,
                  projected_emissive_xyxy_1080p={},states={},weather=[],frozen_triangles_hidden=frozen_count)
    data,groups = {},{}
    for panel,keys in (("Pit",range(3)),("Edition",EDITION)):
        base = DISPLAY+"/"+panel
        container = UsdGeom.Xform.Get(stage,base)
        require(container and (entry is not None or not container.GetOrderedXformOps()),
                f"Missing or unexpectedly moved {base}")
        groups[panel] = {}
        report["states"][panel] = len(keys)
        for key in keys:
            name = state_name(panel,key)
            group = base+"/"+name
            prim = stage.GetPrimAtPath(group)
            groups[panel][key] = UsdGeom.Imageable(prim)
            item = read_picture(stage,group)
            detail = info[panel]["states"][name]
            require(len(item[0])==detail["meshes"] and item[2]==detail["triangles"],
                    f"Geometry count changed at {group}")
            data[panel,key] = item
    combined = data["Pit",2][0] + data["Edition",60][0]
    require(sorted(combined)==sorted(snapshot),"Final drawing differs from look01 at 8.9 s")
    report["frozen_geometry_uv_normal_emission_match"] = True
    frames = set(VIEWS)
    for n in frames:
        p,e = expected(n)
        panel,key = ("Pit",p) if n < 306 else ("Edition",e)
        world = UsdGeom.XformCache(Usd.TimeCode(n)).GetLocalToWorldTransform(groups[panel][key].GetPrim())
        box = project(rows[n],data[panel,key][1],world)
        report["projected_emissive_xyxy_1080p"][str(n)] = dict(panel=panel,state=state_name(panel,key),xyxy=box)
    # A single visible drawing per panel for every open, centre and close
    # across both weather choices; no renderer or image comparison involved.
    weather = stage.GetPrimAtPath(TRACK).GetVariantSet("weather")
    with Usd.EditContext(stage,stage.GetSessionLayer()):
        for mode in ("dry","wet"):
            require(mode in weather.GetVariantNames() and weather.SetVariantSelection(mode),f"No {mode} variant")
            report["weather"].append(mode)
            attrs = {p:{k:v.GetVisibilityAttr() for k,v in group.items()} for p,group in groups.items()}
            for i,row in enumerate(rows):
                half = float(row["shutter"])*FPS*.5
                for t in (i-half,float(i),i+half):
                    require(old.ComputeVisibility(t)==TOKENS.invisible,"Frozen panel reappeared")
                    for panel,want in zip(("Pit","Edition"),expected(i)):
                        visible = [k for k,a in attrs[panel].items() if a.Get(t)==TOKENS.inherited]
                        require(visible==[want] and groups[panel][want].ComputeVisibility(t)==TOKENS.inherited,
                                f"{mode} {panel}@{t}: {visible} instead of {want}")
    report.update(ok=True,checks=len(rows)*3*2*2)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--track",type=Path,default=HERE.parent/"track/look01/SakhirPilot.usda")
    parser.add_argument("--cameras",type=Path,default=ROOT/"setup/targets/cameras.csv")
    parser.add_argument("--out",type=Path,default=HERE)
    parser.add_argument("--entry",type=Path,help="Optional corrected wrapper; read-only projection and verification")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--verify-only",action="store_true",help="Reopen and check the committed files")
    mode.add_argument("--fixtures",action="store_true",help="Self-contained original-C++ regression")
    args = parser.parse_args()
    if args.entry and not args.verify_only:
        parser.error("--entry requires --verify-only")
    rows = read_clock(args.cameras)
    with TemporaryDirectory(prefix="sakhir-display-") as scratch:
        work = Path(scratch)
        track = args.track.absolute()
        out = args.out.absolute()
        if not args.verify_only:
            exe = compile_source(work)
            if args.fixtures:
                track,out = work/"SakhirPilot.usdc",work/"output"
                original_fixture(exe,track)
            build(exe,track,out,rows)
        report = verify(out,rows,args.entry)
        if args.fixtures:
            report["fixture_bytes"] = sum(p.stat().st_size for p in work.rglob("*") if p.is_file())
        elif not args.entry and not args.verify_only:
            (out/"verify.json").write_text(json.dumps(report,indent=2,allow_nan=False)+"\n")
        print(json.dumps(report,allow_nan=False),flush=True)


if __name__ == "__main__":
    main()
