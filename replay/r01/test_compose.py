"""Offline motion/authoring regression. These synthetic caches are not dynamics evidence."""
from __future__ import annotations

import csv
from dataclasses import replace
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np
from PIL import Image
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade

if __package__:
    from . import compose as c
else:
    import compose as c
from cars import rig
from newton_link.geometry import compose_local_to_world


def miniature(folder):
    paths = c.Paths(manifest=folder/"cars/manifest.json", physics=folder/"race.npz",
                    links=folder/"race_links.npz", cameras=folder/"mini.csv",
                    track=folder/"track/Sakhir.usda", spray=folder/"warp/spray.usdc",
                    out=folder/"out")
    for f in vars(paths).values():
        if f is not None:
            f.parent.mkdir(exist_ok=True, parents=True)
    paths.manifest.write_bytes(c.Paths().manifest.read_bytes())
    rows = c.camera_layer._read(c.Paths().cameras)[303:309]
    with paths.cameras.open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=rows[0].keys())
        writer.writeheader()
        for i, row in enumerate(rows):
            writer.writerow(dict(row, frame=i))
    return paths


class MiniCamera:
    """Run the real author on six frames; the full 1094-frame verifier runs separately."""

    @staticmethod
    def write(stage, path):
        with path.open(newline="") as f:
            rows = list(csv.DictReader(f))
        with patch.object(c.camera_layer, "_read", return_value=rows):
            c.camera_layer.write(stage, path)

    @staticmethod
    def verify(stage, path):
        cam = UsdGeom.Camera.Get(stage, c.camera_layer.PATH)
        c.check(cam and stage.GetEndTimeCode() == 5, "Unexpected mini camera")
        with path.open(newline="") as f:
            for row in csv.DictReader(f):
                for tc, eye, target, up in c.camera_layer._samples(row):
                    m = cam.GetLocalTransformation(Usd.TimeCode(tc))
                    c.check(Gf.IsClose(m, c.camera_layer._matrix(eye, target, up), 1e-8),
                            f"Bad mini camera at {tc}")


def stage_at(path, root, clock):
    path.parent.mkdir(parents=True, exist_ok=True)
    stage = Usd.Stage.CreateNew(str(path))
    c.metadata(stage, clock)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, root).GetPrim())
    return stage


def tiny_car(paths, clock, asset, info):
    stage = stage_at(paths.manifest.parent/info["usd"], "/Car", clock)
    def node(rel):
        return UsdGeom.Xform.Define(stage, "/Car/"+rel).GetPrim()
    for w in info["wheels"].values():
        for name in ("path", "upright", "axle", "spin"):
            node(w[name])
        for r in w["links"]+w["services"]:
            node(r["path"])
    for name in (info["cockpit"]["path"], info["drs"]["path"], info["drs"]["actuator"],
                 "Cockpit/SleeveL", "Cockpit/SleeveR"):
        node(name)
    tires = stage.GetDefaultPrim().GetVariantSets().AddVariantSet("tires")
    for mode in ("dry", "wet"):
        tires.AddVariant(mode)
        tires.SetVariantSelection(mode)
        with tires.GetVariantEditContext():
            for w in info["wheels"].values():
                tire = node(w["tire"])
                tire.CreateAttribute("test:mode", Sdf.ValueTypeNames.Token).Set(mode)
    tires.SetVariantSelection("dry")
    sleeves = {"Sleeve"+s:([2.35,.18*sign,.65], [2.66,.14*sign,.69])
               for sign,s in ((1,"L"), (-1,"R"))}
    rig.prepare(stage, "/Car", asset, info, sleeves)
    stage.GetRootLayer().Save()


def tiny_track(paths, clock):
    stage = stage_at(paths.track, "/World", clock)
    track = UsdGeom.Xform.Define(stage, c.TRACK).GetPrim()
    weather = track.GetVariantSets().AddVariantSet("weather")
    for mode in ("dry","wet"):
        weather.AddVariant(mode)
        weather.SetVariantSelection(mode)
        with weather.GetVariantEditContext():
            track.CreateAttribute("test:pavement", Sdf.ValueTypeNames.Token).Set(mode)
            if mode == "wet":
                Image.new("L", (1,1), 64).save(paths.track.with_name("depth.png"))
                track.CreateAttribute("sakhir:waterDepthUm", Sdf.ValueTypeNames.Asset).Set(
                    Sdf.AssetPath("./depth.png"))
    weather.SetVariantSelection("dry")
    stage.GetRootLayer().Save()


def tiny_spray(paths, clock):
    stage = stage_at(paths.spray, "/World", clock)
    UsdGeom.Xform.Define(stage, c.SPRAY)
    times = sorted(list(range(clock.frames))+[tc for tc, _ in clock.guards])
    for kind in ("Fan","Mist"):
        mesh = UsdGeom.Mesh.Define(stage, c.SPRAY+"/"+kind)
        mesh.CreateFaceVertexCountsAttr([3])
        mesh.CreateFaceVertexIndicesAttr([0,1,2])
        for t in times:
            mesh.GetPointsAttr().Set([(t,0,0), (t,1,0), (t,1,1)], float(t))
        path = c.SPRAY+"/Looks/"+kind
        mat = UsdShade.Material.Define(stage, path)
        shader = UsdShade.Shader.Define(stage, path+"/Surface")
        shader.CreateIdAttr("UsdPreviewSurface")
        opacity = shader.CreateInput("opacity", Sdf.ValueTypeNames.Float)
        if kind == "Mist":
            Image.new("RGB", (1,1), (12,12,12)).save(paths.spray.with_suffix(".mist.png"))
            coverage = UsdShade.Shader.Define(stage, path+"/Coverage")
            coverage.CreateIdAttr("UsdUVTexture")
            coverage.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath("./spray.mist.png"))
            opacity.ConnectToSource(coverage.CreateOutput("r", Sdf.ValueTypeNames.Float))
        else:
            opacity.Set(.6)
        mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
    stage.GetRootLayer().Save()


def optional_layers(paths, clock):
    paths = replace(paths,traffic=paths.out/"traffic/Traffic.usda",
                    incidents=paths.out/"incidents/incidents.usdc")
    stage = stage_at(paths.traffic, "/World", clock)
    traffic = UsdGeom.Xform.Define(stage, c.TRAFFIC).GetPrim()
    weather = traffic.GetVariantSets().AddVariantSet("weather")
    for mode in ("dry","wet"):
        weather.AddVariant(mode)
        weather.SetVariantSelection(mode)
        with weather.GetVariantEditContext():
            traffic.CreateAttribute("test:tires", Sdf.ValueTypeNames.Token).Set(mode)
    weather.SetVariantSelection("dry")
    stage.GetRootLayer().Save()
    stage = stage_at(paths.incidents, "/World", clock)
    UsdGeom.Xform.Define(stage, c.INCIDENTS)
    UsdGeom.Xform.Define(stage, c.INCIDENTS+"/Marker")
    stage.GetRootLayer().Save()
    return paths


def tiny_physics(manifest):
    """Fast rolling, yawing cars with intentionally alternating equivalent q and -q."""
    cars = [manifest[a] for a in c.IDS]
    ticks = np.arange(312, 373)/120.
    t = ticks[:,None]-2.65
    yaw = t*1.8 + .03*np.arange(4)
    q = np.stack([0*yaw, 0*yaw, np.sin(.5*yaw), np.cos(.5*yaw)], axis=-1)
    q[1::2] *= -1
    activation = np.array([c.DRS_CUES[a][0] for a in c.IDS])
    rear = np.stack([activation-3.725 + t*80, .8*np.sin(yaw), .05*yaw], axis=-1)
    offset = np.array([m["body_offset_m"] for m in cars])
    pos = rear + c.quat_rotate_vec(q, offset)
    wb = np.array([m["wheelbase_m"] for m in cars])
    front = rear + c.quat_rotate_vec(q, wb[:,None]*np.array([1.,0.,0.]))
    speed = 240 + 10*np.sin(yaw[:,:,None])+np.arange(4)
    spin = 2500. + np.cumsum(speed/120., axis=0)
    steer = (.09*np.sin(yaw[:,:,None]))*np.array([1.,.97,0.,0.])
    travel = (.015*np.cos(yaw[:,:,None]))*np.array([.6,.8,1.,-.5])
    def by_corner(key):
        return np.array([[m["wheels"][k][key] for k in c.CORNERS] for m in cars])
    return dict(time=ticks, car=np.array([m["number"] for m in cars]), wheel=c.CORNERS,
                body_offset=offset, wheelbase=wb, radius=by_corner("loaded_radius_m"),
                width=by_corner("tread_width_m"), pos=pos, asset_pos=rear, front_pos=front,
                quat=q, compression=travel, spin=spin, wheel_speed=speed, wheel_steer=steer)


def tiny_links(d, manifest):
    """Known rigid transforms, not an attempt to simulate closed-loop dynamics."""
    wheels = [[manifest[a]["wheels"][k] for k in c.CORNERS] for a in c.IDS]
    def fields(name):
        return np.array([[[r[name] for r in w["links"]] for w in car] for car in wheels])
    center = np.array([[w["center_m"] for w in car] for car in wheels])
    angles = .5*d["wheel_steer"]
    q = np.stack([0*angles,0*angles,np.sin(angles),np.cos(angles)], axis=-1)
    rods_q = np.repeat(q[...,None,:], 6, axis=-2)
    hub = center + np.stack([.01*angles,-.02*angles,d["compression"]], axis=-1)
    def shifted(name):
        return hub[...,None,:]+c.quat_rotate_vec(rods_q, fields(name)-center[:,:,None,:])
    def world(p):
        return compose_local_to_world(d["asset_pos"], d["quat"], p)
    a, b = shifted("in_m"), shifted("out_m")
    zero = np.zeros_like(angles)
    return dict(time=d["time"], car=d["car"], asset_id=c.IDS, wheel=c.CORNERS,
                corners_solved=np.ones(4,bool), link_name=fields("name")[0],
                nominal_length=fields("length_m"), link_in=a, link_out=b, link_quat=rods_q,
                upright_pos=hub, upright_quat=q, link_in_world=world(a), link_out_world=world(b),
                upright_pos_world=world(hub), rack_slide=zero, rocker_angle=zero,
                wishbone_angle=zero, length_error=np.zeros(a.shape[:-1]), joint_error=zero,
                compression_error=zero, steer_error=zero, solver_meta=json.dumps({"fixture":True}))


class CameraClockTests(unittest.TestCase):
    def test_full_broadcast_camera_and_shutters(self):
        file = c.Paths().cameras
        clock = c.Clock(file)
        self.assertEqual((clock.frames,clock.cuts,clock.gaps), (1094,[306,492,720,960],[306]))
        native = np.arange(-480,2239)/120
        keys = clock.keys(native)
        self.assertEqual(len(keys),2637)
        np.testing.assert_allclose(keys[[0,-1]], [[-.225,-3.3545],[1093.2,18.624]], atol=1.e-10)
        np.testing.assert_allclose(np.interp([305.40,305.499999,305.5,305.72],*keys.T),
                                   [2.7545,2.7545,2.8765,2.8765], atol=1.e-10)
        with self.assertRaisesRegex(ValueError,"outer shutter"):
            clock.keys(native[:-4])
        stage = Usd.Stage.CreateInMemory()
        UsdGeom.Xform.Define(stage,"/World")
        c.camera_layer.write(stage,file)
        c.camera_layer.verify(stage,file)
        event = stage.GetPrimAtPath(c.camera_layer.PATH).GetAttribute("bh:raceSeconds")
        self.assertLess(max(abs(event.Get(float(tc))-s) for tc,s in clock.probes),1e-8)

    def test_shortest_arc_and_flap(self):
        a = np.array([0.,0.,0.,1.])
        b = -rig.quat([0.,0.,1.], np.deg2rad(120.))
        for q, expected in ((b, rig.quat([0.,0.,1.], np.deg2rad(30.))), (-a, a)):
            np.testing.assert_allclose(c.slerp(a,q,.25),expected,atol=1e-12)
        np.testing.assert_allclose([c.flap((1.,2.,2.1),t) for t in (0.,1.05,1.2,2.05,2.2)],
                                   [0.,.5,1.,.5,0.], atol=1e-12)
        windows = c.flap_times(tiny_physics(json.loads(c.Paths().manifest.read_text())))
        for asset, (_,last,closed) in c.DRS_CUES.items():
            times = c.Clock(c.Paths().cameras).t
            self.assertEqual(c.flap(windows[asset],times[last]),1.)
            self.assertEqual(c.flap(windows[asset],times[closed]),0.)
            self.assertEqual(c.flap(windows[asset],times[-1]),0.)


class CompositionTests(unittest.TestCase):
    def test_reject_bad_physics_and_partial_links(self):
        with tempfile.TemporaryDirectory() as d:
            paths = miniature(Path(d))
            m = json.loads(paths.manifest.read_text())
            px = tiny_physics(m)
            for override,message in ((dict(asset_pos=px["pos"]), "body offset"),
                                     (dict(spin=px["spin"]%(2*np.pi)), "wrapped"),
                                     (dict(wheel=c.CORNERS[::-1]), "wheel IDs")):
                np.savez_compressed(paths.physics, **{**px,**override})
                with self.assertRaisesRegex(ValueError,message):
                    c.physics(paths.physics,m)
            np.savez_compressed(paths.physics,**px)
            bad = tiny_links(px,m)
            bad["corners_solved"][2] = False
            np.savez_compressed(paths.links,**bad)
            with self.assertRaisesRegex(ValueError,"four complete"):
                c.linkage(paths,m,px)
            bad["corners_solved"][2] = True
            bad["time"] = px["time"]+.001
            np.savez_compressed(paths.links,**bad)
            with self.assertRaisesRegex(ValueError,"timestamps"):
                c.linkage(paths,m,px)

    def test_two_roots_native_rig_and_holds(self):
        with tempfile.TemporaryDirectory() as d:
            folder = Path(d)
            paths = miniature(folder)
            m = json.loads(paths.manifest.read_text())
            clock = c.Clock(paths.cameras)
            px = tiny_physics(m)
            np.savez_compressed(paths.physics,**px)
            np.savez_compressed(paths.links,**tiny_links(px,m))
            for asset in c.IDS:
                tiny_car(paths,clock,asset,m[asset])
            tiny_track(paths,clock)
            with patch.object(rig.Preview,"solve",side_effect=AssertionError("Studio fallback")):
                c.compose(paths,dry_only=True,camera=MiniCamera)
                self.assertTrue((paths.out/"dry.usda").is_file())
                self.assertFalse((paths.out/"wet.usda").exists())
                with self.assertRaisesRegex(FileNotFoundError,"spray"):
                    c.compose(paths,camera=MiniCamera)
                tiny_spray(paths,clock)
                paths = optional_layers(paths,clock)
                built = c.compose(paths,camera=MiniCamera)
                final = c.compose(paths,verify_only=True,camera=MiniCamera)
            self.assertEqual(final["roots"],built["roots"])
            self.assertEqual(built["omitted_time_s"],{"3":.11})
            self.assertEqual(final["roots"]["wet"]["spray"]["mist_texture"],"./spray.mist.png")
            for mode in ("dry","wet"):
                root = paths.out/(mode+".usda")
                self.assertNotIn(str(folder),root.read_text())
                stage = Usd.Stage.Open(str(root))
                self.assertEqual(list(stage.GetRootLayer().subLayerPaths),["./motion.usdc"])
                track = stage.GetPrimAtPath(c.TRACK)
                self.assertEqual(track.GetAttribute("test:pavement").Get(),mode)
                self.assertEqual(bool(stage.GetPrimAtPath(c.SPRAY)),mode == "wet")
                self.assertEqual(bool(stage.GetPrimAtPath(c.INCIDENTS+"/Marker")),mode == "dry")
                self.assertEqual(stage.GetPrimAtPath(c.TRAFFIC).GetAttribute("test:tires").Get(),mode)
                for asset in c.IDS:
                    for w in m[asset]["wheels"].values():
                        tire = stage.GetPrimAtPath(c.car_path(asset)+"/"+w["tire"])
                        self.assertEqual(tire.GetAttribute("test:mode").Get(),mode)
                x = rig.CarRig(stage,c.car_path(c.IDS[0]),c.IDS[0])
                spin = x.wheels[0][1]
                self.assertGreater(spin.Get(1)-spin.Get(0),180.)
                self.assertAlmostEqual(spin.Get(2.25),spin.Get(2.499999),places=8)
                self.assertAlmostEqual(spin.Get(2.5),spin.Get(2.75),places=8)
                self.assertGreater(spin.Get(2.5)-spin.Get(2.499999),1440.)
                self.assertLess(x.flap.Get(2),-10.)
                np.testing.assert_allclose(x.root.GetAttribute("xformOp:translate").Get(),
                                           x.root.GetAttribute("xformOp:translate").Get(0),atol=1e-8)
            self.assertFalse(list(paths.out.glob(".compose-*")))
            self.assertLess(sum(f.stat().st_size for f in folder.rglob("*") if f.is_file()),5_000_000)


if __name__ == "__main__":
    unittest.main(verbosity=2)
