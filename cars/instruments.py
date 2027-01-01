"""OG #44 live instruments over a *new* dry cabinfit03 layer. CPU only.

    python cars/instruments.py /work/jobs/cabinfit03/onboard.usdc NEW/onboard.usdc \
        --clock /work/jobs/cabinfit03/return/onboard.csv \
        --report NEW/instruments.json --readings NEW/readings.csv
    python cars/instruments.py --self-test

The C++ helper calls wheelLive(bh::pose(44, bh::raceTime(1114+i, true))).
These are fitted replay readings, NOT vehicle telemetry. Retain the actual
recessed backing, bezel, controls and lamp housings. The original characters
are real triangles riding the steering pivot; no flat card, image or overlay.
"""
from __future__ import annotations

import argparse
from collections import defaultdict
import csv
from dataclasses import dataclass
import json
import os
from pathlib import Path
import subprocess as sp
import tempfile
import zipfile

import numpy as np
from pxr import Usd, UsdGeom, UsdShade, Sdf, Vt, Gf


HERE = Path(__file__).resolve().parent
ROOT = "/World/Cars/W09_44"
STEER = ROOT + "/Cockpit/Steering"
CONTROLS = STEER + "/Controls"
LIVE = CONTROLS + "/LiveInstruments"
N, FIRST = 439, 1114
ROLE = "Panel Navy Grid White Dim Pale Cyan Green Mint Purple Dull LampOff LampRed LampBlue".split()
BASE, OFF, HIDDEN = 0, 11, 255
PAGE = {0: "panel", 1: "straight", 2: "corner", 3: "blocks"}
ENERGY = 1/1024  # same unit conversion as replay/r01/display/author.py, NOT the exposure
NOTE = "OG wheelLive. Fitted replay clock and driving model, not recorded vehicle telemetry."
SOURCES = ("scene.h", "scene.cpp", "cockpit.cpp", "cockpit_parts.h", "livery_art.h",
           "wheel_mount.h", "optix_api.h", "bh_camera.h", "bh_track.h", "bh_motion.h", "bh_motion.cpp")


def need(ok, why):
    if not ok:
        raise ValueError(why)


@dataclass
class Original:
    prefix: int
    materials: np.ndarray
    readings: np.ndarray
    bind: np.ndarray
    frozen: np.ndarray
    first: np.ndarray
    states: np.ndarray
    edits: np.ndarray


def compile_solver(temp, apex=None):
    src = apex or HERE.parent / "apex"
    if not all((src/name).is_file() for name in SOURCES):
        # The existing BH_CLOUD=1 mount supplies the motion/road sources;
        # the isolated cabin source bundle supplies the rest, unchanged.
        copy = temp / "source"
        copy.mkdir()
        with zipfile.ZipFile(HERE / "cabin_sources.zip") as bundle:
            for name in SOURCES:
                path = src/name
                need(path.is_file() or name in bundle.namelist(), f"Missing apex/{name}")
                (copy/name).write_bytes(path.read_bytes() if path.is_file() else bundle.read(name))
        src = copy
    exe = temp/"instruments"
    sp.run(["g++", "-std=c++17", "-O2", "-ffp-contract=off", "-pipe", "-pthread",
            "-ffunction-sections", "-fdata-sections", "-Wl,--gc-sections", "-I", str(src),
            str(HERE/"instruments.cpp"), str(src/"scene.cpp"), str(src/"bh_motion.cpp"),
            "-o", str(exe)], check=True)
    return exe


def original(exe, clock):
    # WHEEL_Z=0 only for the original *bind audit*. All points are returned
    # wheel-local. The output inherits the cabinfit03 pivot and animation.
    buf = sp.check_output([str(exe)], env=dict(os.environ, WHEEL_Z="0", LC_ALL="C"))
    offset = 0

    def take(dtype, *shape):
        nonlocal offset
        data = np.frombuffer(buf, dtype=dtype, count=int(np.prod(shape)), offset=offset).reshape(shape)
        offset += data.nbytes
        return data

    version, frames, slot_count, prefix, faces, ne = map(int, take("<u4", 6))
    need((version,frames,slot_count,prefix,faces) == (1,N,len(ROLE),1310,17144),
         "This is not the W09 display revision captured in carmodel01")
    model = Original(prefix, take("<f4", slot_count, 9), take("<f8", N, 11),
                     take("u1", prefix+faces), take("<f4", prefix+faces, 3, 8),
                     take("<f4", faces, 3, 3), take("u1", faces, N),
                     take([("frame","<u4"),("face","<u4"),("points","<f4",(3,3))], ne))
    need(offset == len(buf), "Unexpected source stream")
    with Path(clock).open(newline="") as f:
        rows = list(csv.DictReader(f))
    need(len(rows) == N and all(int(r["frame"]) == i and r["shot"] == "ONBOARD"
        and abs(float(r["time"])-model.readings[i,0]) < 1.e-8
        and 0 <= float(r["shutter"]) <= .02 for i,r in enumerate(rows)), "Replay clock mismatch")
    need(np.array_equal((model.states != HIDDEN).sum(axis=0), model.readings[:,10]),
         "Lost live display faces")
    changes = np.flatnonzero(np.diff(model.readings[:,6]))+1
    need(changes.tolist() == [218,233,246,256,268,288] and
         np.array_equal(model.readings[:,7], np.r_[[1]*186, 3, 0, 0, [2]*250]),
         "Unexpected OG page or gear transition")
    return model


def material(stage, path, values, energy):
    # Preserve the raw OG linear pigment, roughness, metal and clearcoat
    # exactly as bridge.py does for PLAIN. Only outgoing emission is converted.
    mat = UsdShade.Material.Define(stage, path)
    shader = UsdShade.Shader.Define(stage, path+"/Surface")
    shader.CreateIdAttr("UsdPreviewSurface")
    types = Sdf.ValueTypeNames
    shader.CreateInput("diffuseColor", types.Color3f).Set(Gf.Vec3f(*values[:3].tolist()))
    shader.CreateInput("emissiveColor", types.Color3f).Set(Gf.Vec3f(*(values[3:6]*energy).tolist()))
    for name, x in zip(("roughness","metallic","clearcoat","clearcoatRoughness","opacity"),
                       (*values[6:9], .12, 1.)):
        shader.CreateInput(name, types.Float).Set(float(x))
    mat.CreateSurfaceOutput().ConnectToSource(shader.CreateOutput("surface", types.Token))
    return mat


def swatch(stage, prim):
    targets = prim.GetRelationship("material:binding").GetTargets()
    if len(targets) != 1:
        return None
    shader = stage.GetPrimAtPath(targets[0].AppendChild("Surface"))
    if not shader or shader.GetAttribute("info:id").Get() != "UsdPreviewSurface":
        return None
    attrs = [shader.GetAttribute("inputs:"+name) for name in
             ("diffuseColor","emissiveColor","roughness","metallic","clearcoat")]
    if any(not a or a.HasAuthoredConnections() or a.GetNumTimeSamples() for a in attrs):
        return None
    d,e,r,m,c = (a.Get() for a in attrs)
    return np.array([*d,*e,r,m,c])


def check_original(stage, model):
    """Require a one-to-one match with the frozen car capture before any edit."""
    need(stage.GetEndTimeCode() == N-1 and stage.GetStartTimeCode() == 0 and
         stage.GetFramesPerSecond() == stage.GetTimeCodesPerSecond() == 50,
         "Expected a 439-frame, 50 fps stage")
    car, wheel = stage.GetPrimAtPath(ROOT), stage.GetPrimAtPath(STEER)
    need(car and not car.IsInstance() and car.GetAttribute("rig:assetId").Get() == "W09_44"
         and car.GetVariantSet("tires").GetVariantSelection() == "dry"
         and UsdGeom.Camera.Get(stage, ROOT+"/ReplayCam") and stage.GetPrimAtPath(ROOT+"/Cockpit/Halo")
         and not stage.GetPrimAtPath(LIVE), "Need the original cabinfit03 dry replay")
    need(wheel and all(np.max(abs(np.asarray(wheel.GetAttribute("xformOp:translate").Get(t))-
                [2.67,0,.557])) < 1.e-6 for t in (0.,166.,340.,438.)), "Wrong steering mount")
    found = {}
    for prim in stage.GetPrimAtPath(CONTROLS+"/Geometry").GetChildren():
        if not prim.IsA(UsdGeom.Mesh):
            continue
        v = swatch(stage, prim)
        if v is None:
            continue
        match = np.flatnonzero(abs(model.materials-v).max(axis=1) < 1.e-6)
        if not len(match):
            continue
        r = int(match[0])
        need(len(match) == 1 and r not in found, f"Ambiguous frozen {ROLE[r]}")
        mesh = UsdGeom.Mesh(prim)
        idx = np.asarray(mesh.GetFaceVertexIndicesAttr().Get())
        raw = model.frozen[model.bind == r].reshape(-1,8)
        need(len(idx) == len(raw), f"Unexpected frozen {ROLE[r]} triangle count")
        for attr, expected in (("points",raw[:,:3]),("normals",raw[:,3:6]),("primvars:st",raw[:,6:])):
            actual = np.asarray(prim.GetAttribute(attr).Get())[idx]
            need(abs(actual-expected).max() < 2.e-5, f"Not the OG {ROLE[r]} {attr}")
        found[r] = mesh
    need(set(found) == set(map(int,np.unique(model.bind))), "Missing frozen display material")
    return found


def groups(model):
    """Group only actual source faces sharing material and exposure schedule."""
    changing = set(map(int,model.edits["face"]))
    bins = defaultdict(list)
    original_roles = model.bind[model.prefix:]
    for r in range(1,len(ROLE)):
        ids = np.flatnonzero(original_roles == r if r < OFF else original_roles >= OFF)
        visible = model.states[ids] == r
        for slot, bitset in zip(ids, np.packbits(visible, axis=1)):
            if bitset.any():
                bins[(r,bitset.tobytes(),int(slot) in changing)].append(int(slot))
    for i,((r,bits,moving),ids) in enumerate(bins.items()):
        mask = np.unpackbits(np.frombuffer(bits,"u1"),count=N).astype(bool)
        name = f"{LIVE}/Drawings/{ROLE[r]}_{i:03d}"
        yield name,r,np.array(ids),mask,moving


def mesh_data(stage, path, raw, mat, moving=False):
    # No welding across different characters. Gauge corners retain fixed IDs.
    vertices = raw.reshape(-1,8)
    if moving:
        idx = np.arange(len(vertices),dtype=np.int32)
    else:
        vertices, idx = np.unique(vertices,axis=0,return_inverse=True)
        idx = idx.ravel().astype(np.int32)
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(idx)//3,3,np.int32)))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(idx))
    mesh.CreateSubdivisionSchemeAttr("none")
    mesh.CreateOrientationAttr("rightHanded")
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(vertices[:,3:6])))
    mesh.SetNormalsInterpolation("vertex")
    st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar("st",Sdf.ValueTypeNames.TexCoord2fArray,"vertex")
    st.Set(Vt.Vec2fArray.FromNumpy(np.ascontiguousarray(vertices[:,6:])))
    set_positions(mesh, np.ascontiguousarray(vertices[:,:3]), Usd.TimeCode.Default())
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
    return mesh


def set_positions(mesh, p, time):
    mesh.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(p), time)
    mesh.GetExtentAttr().Set(Vt.Vec3fArray.FromNumpy(np.stack([p.min(0),p.max(0)])), time)


def changes(model, ids):
    lookup = {int(face):i for i,face in enumerate(ids)}
    rows = defaultdict(list)
    for edit in model.edits:
        k = int(edit["face"])
        if k in lookup:
            rows[int(edit["frame"])].append((lookup[k], edit["points"]))
    return rows


def author(stage, model, energy):
    found = check_original(stage, model)
    panel = UsdGeom.Xform.Define(stage, LIVE).GetPrim()
    panel.SetDocumentation(NOTE)
    for part in ("Looks","Drawings"):
        UsdGeom.Scope.Define(stage, LIVE+"/"+part)
    mats = [material(stage, LIVE+"/Looks/"+name, model.materials[r], energy)
            for r,name in enumerate(ROLE)]
    # Rebind just the actual recessed LCD, not its bezel or unrelated materials.
    UsdShade.MaterialBindingAPI.Apply(found[BASE].GetPrim()).Bind(mats[BASE])
    # The original bridge grouped twelve unrelated static LEDs/lamps and
    # unlit shift lenses by finish. Preserve the exact static triangle prefix.
    mesh = found[OFF]
    static = int(np.count_nonzero(model.bind[:model.prefix] == OFF))
    fvi = np.asarray(mesh.GetFaceVertexIndicesAttr().Get())[:3*static].copy()
    mesh.GetFaceVertexIndicesAttr().Set(Vt.IntArray.FromNumpy(fvi))
    mesh.GetFaceVertexCountsAttr().Set(Vt.IntArray.FromNumpy(np.full(static,3,np.int32)))
    p = np.asarray(mesh.GetPointsAttr().Get())[fvi]
    mesh.GetExtentAttr().Set(Vt.Vec3fArray.FromNumpy(np.stack([p.min(0),p.max(0)])))
    retained = {r:str(found[r].GetPath()) for r in (OFF,BASE)}
    stale = [str(v.GetPath()) for r,v in found.items() if r not in (BASE,OFF)]
    for path in stale:
        stage.GetPrimAtPath(path).SetActive(False)
    for name,r,ids,mask,moving in groups(model):
        raw = model.frozen[model.prefix+ids].copy()
        raw[:,:,:3] = model.first[ids]
        shape = mesh_data(stage, name, raw, mats[r], moving)
        # A token is held between keys. No morphing digits inside a shutter.
        vis = shape.CreateVisibilityAttr()
        token = lambda i: "inherited" if mask[i] else "invisible"
        vis.Set(token(0))
        if not mask.all():
            vis.Set(token(0),-.5)
            for tick in np.flatnonzero(mask[1:]!=mask[:-1])+1:
                vis.Set(token(tick), float(tick)-.5)
        if moving:
            # Only the three OG gauge quads change shape. Put the transition
            # strictly between exposures; hold each gauge on *both* edges.
            pts = model.first[ids].copy()
            updates = changes(model, ids)
            for tick in range(N):
                for i,v in updates.get(tick, []):
                    pts[i] = v
                # Exact original floats at both 9.5 ms shutter endpoints.
                # Interpolating between identical single-precision values
                # can otherwise introduce an extra ULP at a checked edge.
                for edge in (-.2375,.2375):
                    set_positions(shape, pts.reshape(-1,3), tick+edge)
    return retained, stale


def verify(stage, model, energy, retained, stale):
    """Check active OG face IDs, geometry, shaders and both shutter edges."""
    need(stage and not stage.GetCompositionErrors(), "Reopen failed")
    need(all(not stage.GetPrimAtPath(p).IsActive() for p in stale), "Frozen characters leaked")
    need(stage.GetPrimAtPath(ROOT+"/ReplayCam") and stage.GetPrimAtPath(ROOT+"/Cockpit/Halo"),
         "Lost replay camera or halo")
    for r,path in retained.items():
        prim = stage.GetPrimAtPath(path)
        ids = np.asarray(prim.GetAttribute("faceVertexIndices").Get())
        p = np.asarray(prim.GetAttribute("points").Get())[ids]
        expected = model.frozen[:model.prefix][model.bind[:model.prefix] == r,:,:3].reshape(-1,3)
        need(p.shape == expected.shape and abs(p-expected).max()<2.e-5, "Lost static panel or lamp")
        desired = model.materials[r].copy()
        desired[3:6] *= energy
        need(np.max(abs(swatch(stage,prim)-desired))<1.e-7, "Wrong backing emission")
    seen = np.full_like(model.states,HIDDEN)
    count = moving_count = 0
    for name,r,ids,mask,moving in groups(model):
        shape = UsdGeom.Mesh.Get(stage,name)
        need(shape, f"Missing {name}")
        count += 1
        desired = model.materials[r].copy()
        desired[3:6] *= energy
        need(abs(swatch(stage,shape.GetPrim())-desired).max()<1.e-8, f"Wrong shader at {name}")
        vis = shape.GetVisibilityAttr()
        for edge in (-.2375,.2375):
            active = np.array([vis.Get(t+edge) == "inherited" for t in range(N)])
            need(np.array_equal(active,mask), f"Mixed or stale digits during exposure at {name}")
        subset = np.ix_(ids,mask)
        need(np.all(seen[subset] == HIDDEN), "Double drawing")
        seen[subset] = r
        fvi = np.asarray(shape.GetFaceVertexIndicesAttr().Get())
        pts = model.first[ids].copy()
        times = changes(model,ids) if moving else {}
        moving_count += int(moving)
        for frame in (range(N) if moving else [0]):
            for i,v in times.get(frame,[]):
                pts[i] = v
            for edge in (-.2375,.2375):
                got = np.asarray(shape.GetPointsAttr().Get(frame+edge))[fvi]
                need(np.array_equal(got,pts.reshape(-1,3)),f"Changed OG instrument at {name}")
    need(np.array_equal(seen,model.states), "Not all OG display and shift triangles survived")
    return dict(checked_exposures=N, checked_edges=2*N, groups=count, gauge_groups=moving_count,
                panel_faces=14, retained_unlit_faces=model.prefix-14, source_live_faces=len(seen),
                emission_scale=energy, panel_emissive=(model.materials[BASE,3:6]*energy).tolist(),
                max_emissive=float(model.materials[:,3:6].max()*energy),
                gear_changes=(np.flatnonzero(np.diff(model.readings[:,6]))+1).tolist(),
                page_changes=(np.flatnonzero(np.diff(model.readings[:,7]))+1).tolist(),
                fitted_not_telemetry=True, source_model=NOTE, verified=True)


def masked(layer):
    mask = Usd.StagePopulationMask()
    mask.Add(ROOT)
    stage = Usd.Stage.OpenMasked(layer,mask)
    need(stage and not stage.GetCompositionErrors(), f"Composition error: {layer}")
    return stage


def bake(source, output, model, energy=ENERGY):
    src = Path(source).resolve(strict=True)
    dst = Path(output).absolute()
    if os.path.lexists(dst):
        raise FileExistsError(dst)
    dst = dst.parent.resolve(strict=True)/dst.name
    need(dst.suffix == ".usdc" and 0 < energy <= .01,"Use .usdc and a physical OVRTX emission scale")
    original_layer = Sdf.Layer.FindOrOpen(str(src))
    root = Sdf.Layer.CreateNew(str(dst))
    rel = os.path.relpath(src,dst.parent).replace(os.sep,"/")
    try:
        for key in ("defaultPrim","framesPerSecond","timeCodesPerSecond","startTimeCode",
                    "endTimeCode","upAxis","metersPerUnit","kilogramsPerUnit","renderSettingsPrimPath"):
            if original_layer.pseudoRoot.HasInfo(key):
                root.pseudoRoot.SetInfo(key,original_layer.pseudoRoot.GetInfo(key))
        root.subLayerPaths = [rel if rel.startswith("../") else "./"+rel]
        stage = masked(root)
        retained, stale = author(stage,model,energy)
        need(not stage.GetCompositionErrors() and root.Save(), "Instrument layer save failed")
        del stage,root
        stats = verify(masked(str(dst)),model,energy,retained,stale)
        stats.update(source=rel,output_bytes=dst.stat().st_size)
        return stats
    except BaseException:
        dst.unlink(missing_ok=True)
        raise


def fixture(path, model):
    """CPU test, using the OG frozen hardware and glyph data, not a dummy LCD."""
    stage = Usd.Stage.CreateNew(str(path))
    stage.SetFramesPerSecond(50)
    stage.SetTimeCodesPerSecond(50)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(438)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage,"/World").GetPrim())
    car = UsdGeom.Xform.Define(stage,ROOT).GetPrim()
    car.CreateAttribute("rig:assetId",Sdf.ValueTypeNames.Token).Set("W09_44")
    selector = car.GetVariantSets().AddVariantSet("tires")
    selector.AddVariant("dry")
    selector.SetVariantSelection("dry")
    UsdGeom.Camera.Define(stage,ROOT+"/ReplayCam")
    UsdGeom.Xform.Define(stage,ROOT+"/Cockpit/Halo")
    UsdGeom.Xform.Define(stage,STEER).AddTranslateOp().Set(Gf.Vec3d(2.67,0,.557))
    UsdGeom.Xform.Define(stage,CONTROLS)
    for r in np.unique(model.bind):
        mat = material(stage,ROOT+"/Looks/"+ROLE[r],model.materials[r],1.)
        mesh_data(stage,CONTROLS+f"/Geometry/PLAIN_{r:04d}",model.frozen[model.bind==r],mat)
    need(stage.GetRootLayer().Save(),"Could not write fixture")


def save_readings(path, rows):
    with Path(path).open("x",newline="") as f:
        out = csv.writer(f)
        out.writerow("frame replay_frame fitted_race_s page gear fitted_kmh fitted_rpm throttle_fraction brake_fraction fitted_ax_ms2 red blue active_faces".split())
        for i,(t,speed,rpm,th,br,ax,g,page,red,blue,faces) in enumerate(rows):
            out.writerow([i,FIRST+i,f"{t:.10f}",PAGE[int(page)],int(g),f"{3.6*speed:.4f}",f"{rpm:.4f}",
                          f"{th:.6f}",f"{br:.6f}",f"{ax:.6f}",int(red),int(blue),int(faces)])


def main():
    p = argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("source",type=Path,nargs="?")
    p.add_argument("output",type=Path,nargs="?")
    p.add_argument("--clock",type=Path)
    p.add_argument("--report",type=Path)
    p.add_argument("--readings",type=Path)
    p.add_argument("--emission-scale",type=float,default=ENERGY)
    p.add_argument("--self-test",action="store_true")
    a = p.parse_args()
    if not a.self_test and not (a.source and a.output):
        p.error("supply the dry refit and a fresh binary output layer")
    for path in (a.report,a.readings,a.output):
        if path and os.path.lexists(path):
            raise FileExistsError(path)
    with tempfile.TemporaryDirectory(prefix="bh-live-") as work:
        temp = Path(work)
        if a.self_test:
            a.source = temp/"original.usdc"
            a.output = temp/"instruments.usdc"
            a.clock = a.clock or HERE.parent/"setup/records/cabinfit03/onboard.csv"
        data = original(compile_solver(temp),a.clock or a.source.parent/"return/onboard.csv")
        if a.self_test:
            fixture(a.source,data)
            saved = a.source.read_bytes()
        report = bake(a.source,a.output,data,a.emission_scale)
        if a.self_test:
            need(a.source.read_bytes()==saved,"Changed the frozen source")
        if a.readings:
            save_readings(a.readings,data.readings)
        result = json.dumps(report,indent=2)
        if a.report:
            with a.report.open("x") as f:
                f.write(result+"\n")
        print(result,flush=True)


if __name__=="__main__":
    main()
