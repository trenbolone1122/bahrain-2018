#!/usr/bin/env python3
"""Attached ovstage + OVRTX 0.7. No Kit, pxr, device fallback, or auto-installer.

Run in an isolated process after obtaining permission for the NVIDIA licenses.
The minimal probe follows NVIDIA's documented minimal example (see README).
"""
from __future__ import annotations

import argparse
import contextlib
import csv
import importlib.metadata
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor

import numpy as np
from PIL import Image


ROBOT = "https://omniverse-content-production.s3.us-west-2.amazonaws.com/Samples/Robot-OVRTX/robot-ovrtx.usda"
PRODUCT = "/Render/Camera"
CAMERA = "/World/ShotCam"


class Journal:
    def __init__(self, path):
        self.path = path
        self.started = time.perf_counter()

    def __call__(self, event, **values):
        row = dict(event=event, elapsed_s=round(time.perf_counter() - self.started, 5), **values)
        data = json.dumps(row, allow_nan=False, separators=(",", ":"))
        print(data, flush=True)
        with self.path.open("a", encoding="utf-8") as f:
            print(data, file=f)


def probe_scene(out: Path) -> Path:
    """One local texture and a Z-up mesh, animated in X in front of a fixed lens."""
    y, x = np.indices((256, 256))
    rgb = np.where(((x // 32 + y // 32) % 2)[:, :, None],
                   [242, 76, 15], [7, 159, 221]).astype(np.uint8)
    Image.fromarray(rgb).save(out / "checks.png")
    stage = out / "probe.usda"
    stage.write_text("""#usda 1.0
(
    defaultPrim = "World"
    metersPerUnit = 1
    upAxis = "Z"
    startTimeCode = 0
    endTimeCode = 25
    framesPerSecond = 50
    timeCodesPerSecond = 50
)
def Xform "World" {
    def Camera "ShotCam" {
        float horizontalAperture = 0.36
        float verticalAperture = 0.2025
        float focalLength = 0.36
        float2 clippingRange = (0.01, 100)
        float exposure = 0
        float exposure:time = 1
        float exposure:fStop = 1
        float exposure:iso = 100
        float exposure:responsivity = 1
        float fStop = 0
        double3 xformOp:translate = (0, -7.6, 3.6)
        float xformOp:rotateX = 70
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateX"]
    }
    def DistantLight "Key" {
        float inputs:intensity = 3.1
        bool inputs:normalize = true
        float inputs:angle = 5
        float3 xformOp:rotateXYZ = (37, -26, 0)
        uniform token[] xformOpOrder = ["xformOp:rotateXYZ"]
    }
    def DomeLight "Fill" {
        float inputs:intensity = 0.22
        color3f inputs:color = (1, 1, 1)
    }
    def Material "Enamel" {
        token outputs:surface.connect = </World/Enamel/Surface.outputs:surface>
        def Shader "Surface" {
            uniform token info:id = "UsdPreviewSurface"
            color3f inputs:diffuseColor.connect = </World/Enamel/Image.outputs:rgb>
            float inputs:roughness = 0.34
            token outputs:surface
        }
        def Shader "Image" {
            uniform token info:id = "UsdUVTexture"
            asset inputs:file = @./checks.png@
            token inputs:sourceColorSpace = "sRGB"
            token inputs:wrapS = "repeat"
            token inputs:wrapT = "repeat"
            float2 inputs:st.connect = </World/Enamel/UV.outputs:result>
            float3 outputs:rgb
        }
        def Shader "UV" {
            uniform token info:id = "UsdPrimvarReader_float2"
            string inputs:varname = "st"
            float2 outputs:result
        }
    }
    def Material "Stone" {
        token outputs:surface.connect = </World/Stone/Surface.outputs:surface>
        def Shader "Surface" {
            uniform token info:id = "UsdPreviewSurface"
            color3f inputs:diffuseColor = (0.2, 0.2, 0.2)
            float inputs:roughness = 0.8
            token outputs:surface
        }
    }
    def Mesh "Deck" (prepend apiSchemas = ["MaterialBindingAPI"]) {
        point3f[] points = [(-25,-25,0),(25,-25,0),(25,25,0),(-25,25,0)]
        int[] faceVertexCounts = [4]
        int[] faceVertexIndices = [0,1,2,3]
        uniform token subdivisionScheme = "none"
        rel material:binding = </World/Stone>
    }
    def Mesh "Cart" (prepend apiSchemas = ["MaterialBindingAPI"]) {
        double3 xformOp:translate.timeSamples = {
            0: (-1.42,0,0.72),
            25: (1.42,0,0.72)
        }
        float xformOp:rotateZ = -15
        uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:rotateZ"]
        point3f[] points = [(-1,-0.65,-0.72),(1,-0.65,-0.72),(1,0.65,-0.72),(-1,0.65,-0.72),
                             (-1,-0.65,0.72),(1,-0.65,0.72),(1,0.65,0.72),(-1,0.65,0.72)]
        int[] faceVertexCounts = [4,4,4,4,4,4]
        int[] faceVertexIndices = [0,1,5,4, 1,2,6,5, 2,3,7,6, 3,0,4,7, 4,5,6,7, 3,2,1,0]
        texCoord2f[] primvars:st = [(0,0),(1,0),(1,1),(0,1), (0,0),(1,0),(1,1),(0,1),
                                    (0,0),(1,0),(1,1),(0,1), (0,0),(1,0),(1,1),(0,1),
                                    (0,0),(1,0),(1,1),(0,1), (0,0),(1,0),(1,1),(0,1)] (interpolation = "faceVarying")
        uniform token subdivisionScheme = "none"
        rel material:binding = </World/Enamel>
    }
}
""", encoding="utf-8")
    return stage


def product_layer(scene, camera, width, height, fps, spp, spi, bounces=3, denoise=True):
    """Author a stronger layer instead of editing or flattening the source."""
    if not re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+", camera):
        raise ValueError(f"Expected an absolute USD camera prim path, got {camera!r}")
    if any(c in str(scene) for c in ("@", "\n", "\r")):
        raise ValueError("Invalid USD sublayer path")
    if min(width, height, fps, spp, spi) <= 0 or bounces < 0:
        raise ValueError("Invalid resolution, FPS, spp, iteration size, or bounce count")
    # A positive inherited sensor rate could drop frames during fast substeps.
    # The simulation shutter and temporal integration are application-owned.
    override = """    double2 omni:sensor:frameRate = (0, 1)
    double shutter:open = 0
    double shutter:close = 0"""
    for name in reversed(camera[1:].split("/")):
        override = f'over "{name}" {{\n{override}\n}}'
    distance = os.environ.get('BH_SOURCE_AIR')=='1'
    aux = ('PtWorldPos','PtZDepth') if distance else (('PtWorldPos',) if os.environ.get('BH_DECK')=='1' else ())
    extra = ''.join(', <'+var+'>' for var in aux)
    define = '\n        '.join('def RenderVar "'+var+'" {\n            string sourceName = "'+var+'"\n        }' for var in aux)
    return f"""#usda 1.0
(
    metersPerUnit = 1
    upAxis = "Z"
    timeCodesPerSecond = {fps:.12g}
    framesPerSecond = {fps:.12g}
    subLayers = [@{scene}@]
)
{override}
def Scope "Render" {{
    def RenderProduct "Camera" {{
        int2 resolution = ({width}, {height})
        rel camera = <{camera}>
        token omni:rtx:rendermode = "PathTracing"
        uint omni:rtx:pt:samplesPerPixel = {spp}
        int omni:rtx:pt:samplesPerIteration = {min(spp, spi, 32)}
        uint omni:rtx:pt:limits:maxBounces = {bounces}
        bool omni:rtx:pt:adaptiveSampling:enabled = false
        bool omni:rtx:pt:denoising:enabled = {str(denoise).lower()}
        bool omni:rtx:pt:denoising:optix:temporal = false
        rel orderedVars = [<HdrColor>{extra}]
        {define}
        def RenderVar "HdrColor" {{
            string sourceName = "HdrColor"
        }}
    }}
}}
"""


def map_array(ovrtx, frame, name):
    """Own a CPU copy before releasing either the DLPack mapping or the step."""
    var = frame.render_vars[f"{PRODUCT}/{name}"].map(device=ovrtx.Device.CPU)
    try:
        view = np.from_dlpack(var)
        try:
            pixels = view.copy()
        finally:
            del view
    finally:
        var.unmap()
    return pixels


@contextlib.contextmanager
def session(args, journal):
    # Set the opt-out before either runtime is loaded. Do not import pxr here.
    os.environ["NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED"] = "1"
    import ovrtx
    import ovstage

    native = args.out / f"{args.mode}-ovrtx.log"
    info = subprocess.check_output([
        "nvidia-smi", "--query-gpu=index,name,driver_version,memory.total,compute_cap",
        "--format=csv,noheader"], text=True, timeout=30).strip()
    if not info:
        raise RuntimeError("nvidia-smi returned no GPU")
    versions = {n: importlib.metadata.version(n) for n in ("ovrtx", "ovstage", "numpy", "pillow")}
    journal("host", devices=info.splitlines(), packages=versions, native_log=native.name)
    cfg = dict(log_level="info", log_file_path=str(native.resolve()), enable_crash_reporter=False)
    if args.mode != "minimal":
        # The only enabled mode is PathTracing. Convergence (checked on each
        # sample) is exclusive to this mode; a render setting alone isn't proof.
        cfg.update(active_cuda_gpus="0", enable_pathtracing=True, enable_minimal=False,
                   enable_realtimepathtracing=False, texture_streaming_mode="disable",
                   motion_bvh="disable")
    if args.cache:
        args.cache.mkdir(parents=True, exist_ok=True)
        cfg["cache_root_path"] = str(args.cache.resolve())
    journal("create_renderer", cold_shader_cache="allow at least 5 minutes")
    r = ovrtx.Renderer(config=ovrtx.RendererConfig(**cfg))
    try:
        journal("renderer", version=list(r.version), **{
            k: getattr(r.config, k) for k in ("active_cuda_gpus", "enable_pathtracing",
                                              "enable_minimal", "enable_realtimepathtracing")})
        stage = ovstage.Stage("ovrtx.example.minimal" if args.mode == "minimal" else "Bahrain.Render")
        try:
            r.attach_ovstage(stage)
            try:
                yield ovrtx, ovstage, r, stage
            finally:
                r.detach_ovstage()
        finally:
            stage.destroy()
    finally:
        r.destroy()


def minimal(args, journal, ovrtx, ovstage, renderer, stage):
    """NVIDIA's remote robot, unchanged RenderProduct and 1/60 s step."""
    journal("minimal_open", url=ROBOT)
    ovstage.population.open_usd(stage, ROBOT, ordinal=1)
    stage.advance_write_floor(1, ovstage.Scope.ALL).wait()
    journal("minimal_step")
    result = renderer.step(render_products={PRODUCT}, delta_time=1.0 / 60, ordinal=1)
    try:
        frame = result[PRODUCT].frames[-1]
        try:
            image = map_array(ovrtx, frame, "LdrColor")
        finally:
            del frame
    finally:
        del result
    Image.fromarray(image).save(args.out / "render.png")
    if image[..., :3].std() < 1:
        raise RuntimeError("Remote NVIDIA minimal returned a near-flat frame")
    journal("minimal_readback", shape=list(image.shape), file="render.png")


def display(linear, ev):
    """A fixed exposure, a filmic shoulder and sRGB OETF; never auto-expose."""
    x = np.maximum(linear * np.float32(2.0 ** ev), 0.0)
    y = np.minimum((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 1)
    y = np.where(y <= 0.0031308, 12.92 * y, 1.055 * y ** (1.0 / 2.4) - 0.055)
    return np.rint(255 * y).astype(np.uint8)


class PathTracer:
    """One attached, persistent renderer. USD time and sensor time are distinct."""
    def __init__(self, args, journal, ovrtx, ovstage, renderer, stage):
        self.args, self.journal = args, journal
        self.ovrtx, self.ovstage = ovrtx, ovstage
        self.renderer, self.stage = renderer, stage
        self.ordinal = 1
        self.previous_time = None
        self.medium=None
        if os.environ.get('BH_SOURCE_AIR')=='1':
            lamps=os.environ.get('BH_CAMERA_LAMPS')=='1'
            assert args.camera==CAMERA and args.bounces==(0 if lamps else 8) and args.width==1920
            from source_air import Medium
            self.medium=Medium(args.timeline,journal,transmission_only=lamps)
        scene = args.stage.resolve(strict=True)
        settings = (args.camera, args.width, args.height, args.fps,
                    args.spp, args.spi, args.bounces, args.denoise)
        # Keep a portable copy as evidence. The anonymous in-memory root uses
        # an absolute path so resolution doesn't depend on the process cwd.
        portable = product_layer(Path(os.path.relpath(scene, args.out)).as_posix(), *settings)
        (args.out / f"{args.mode}-product.usda").write_text(portable, encoding="utf-8")
        journal("open", stage=scene.name, camera=args.camera,
                mode="PathTracing", aov="HdrColor", size=[args.width, args.height],
                fps=args.fps, spp=args.spp, spi=min(args.spp, args.spi, 32),
                bounces=args.bounces, denoise=args.denoise)
        ovstage.population.open_usd_from_string(
            stage, product_layer(scene.as_posix(), *settings), ordinal=self.ordinal)
        stage.advance_write_floor(self.ordinal, ovstage.Scope.ALL).wait()
        journal("open_complete", ordinal=self.ordinal)

    def _step(self, delta):
        return self.renderer.step(render_products={PRODUCT}, ordinal=self.ordinal, delta_time=delta)

    def sample(self, seconds, cut=False):
        started = time.perf_counter()
        self.ordinal += 1
        # ovstage's population API consumes seconds, not USD timecodes.
        self.ovstage.population.update_from_usd_time_async(
            self.stage, ordinal=self.ordinal, time=seconds).wait()
        self.stage.advance_write_floor(self.ordinal, self.ovstage.Scope.ALL).wait()
        if self.previous_time is None or seconds <= self.previous_time:
            # The simulation clock may not be negative. Offset by one frame
            # to accommodate negative shutter positions around frame zero.
            self.renderer.reset(time=max(0.0, seconds))
            delta = 1.0 / self.args.fps + min(0.0, seconds)
        else:
            delta = seconds - self.previous_time
            # Forward time jumps do not require rebasing the sensor clock.
            # Repeated rebases can invalidate every progressive iteration for
            # deforming USD geometry. A cut still drops all product history.
            self.renderer.clear_history(render_products={PRODUCT}, first_frame_quality=bool(cut))
        if self.previous_time is None:
            self.journal("first_step", time_s=seconds, ordinal=self.ordinal)
            for index in range(self.args.warmup):
                self._step(delta if index == 0 else 0.0)
            if self.args.warmup:
                self.renderer.clear_history(render_products={PRODUCT}, first_frame_quality=True)
                delta = 0.0
                self.journal("warmed", steps=self.args.warmup)
        self.previous_time = seconds
        steps = []
        for i in range(self.args.spp + 8):
            result = self._step(delta if i == 0 else 0.0)
            try:
                frames = result[PRODUCT].frames
                if len(frames) != 1:
                    raise RuntimeError("Expected one unscheduled Camera frame per step")
                frame = frames[0]
                steps.append(int(frame.progression))
                if frame.converged:
                    pixels = map_array(self.ovrtx, frame, "HdrColor")
                    if self.medium is not None:
                        depth = (map_array(self.ovrtx, frame, "PtWorldPos"),map_array(self.ovrtx, frame, "PtZDepth"))
                        if getattr(self.args,'probe_water_depth',False) and self.ordinal in (2,5,9):
                            np.save(self.args.out / f"surface-{self.ordinal}.npy",depth[0],allow_pickle=False)
                    if getattr(self.args,'surface_test',None) is not None:
                        wpos=depth[0] if self.medium is not None else map_array(self.ovrtx,frame,'PtWorldPos')
                        self.args.surface_test(seconds,self.ordinal,wpos)
                        del wpos
                    break
            finally:
                frame = frames = result = None
        else:
            raise RuntimeError(f"PathTracing never converged at t={seconds}s: {steps}")
        if pixels.shape != (self.args.height, self.args.width, 4) or pixels.dtype.kind != "f":
            raise RuntimeError(f"Unexpected HdrColor: {pixels.shape} {pixels.dtype}")
        rgb = pixels[:, :, :3].astype(np.float32)
        if self.medium is not None:
            self.medium.apply(rgb,depth,seconds)
        if not np.isfinite(rgb).all():
            raise FloatingPointError(f"Non-finite HdrColor at {seconds}")
        return rgb, dict(ordinal=self.ordinal, t_s=seconds, progression=steps,
                         converged=True, render_s=round(time.perf_counter() - started, 6))


def smoke(args, journal, *rt):
    args.stage = probe_scene(args.out)
    args.fps, args.camera = 50.0, CAMERA
    tracer = PathTracer(args, journal, *rt)
    centers = []
    for frame in (0, 25):
        rgb, info = tracer.sample(frame / args.fps)
        name = f"smoke-{frame:06d}.png"
        image = display(rgb, args.ev)
        Image.fromarray(image).save(args.out / name)
        r, g, b = np.moveaxis(rgb, 2, 0)
        red = (r > 1.8 * g) & (r > 2 * b) & (r > 0.002)
        cyan = (b > 1.8 * r) & (g > 1.6 * r) & (b > 0.002)
        mask = red | cyan
        center = float(np.where(mask)[1].mean()) if mask.any() else -1
        centers.append(center)
        journal("smoke_frame", frame=frame, file=name, red_pixels=int(red.sum()),
                cyan_pixels=int(cyan.sum()), center_x=center, rgb_mean=float(image.mean()),
                linear_p95=float(np.percentile(rgb, 95)), **info)
    if min(centers) < 0 or centers[1] - centers[0] < 0.1 * args.width:
        raise RuntimeError(f"Checker not detected moving to the right: {centers}")
    journal("motion", center_x_px=centers, dx_px=centers[1] - centers[0])


def frame_list(value):
    """Indexes or half-open slices, e.g. '0,24,48:56,60:90:2'."""
    if isinstance(value, str):
        frames = []
        for part in value.split(","):
            if ":" in part:
                fields = [int(k) for k in part.split(":")]
                if len(fields) not in (2, 3):
                    raise ValueError(f"Invalid range {part!r}")
                frames.extend(range(*fields))
            else:
                frames.append(int(part))
    else:
        frames = list(map(int, value))
    if not frames or min(frames) < 0 or len(set(frames)) != len(frames):
        raise ValueError("Specify unique nonnegative output frames")
    return frames


def sampling_plan(frames, fps, subframes, shutter=None, timeline=None, schedule=None):
    """The USD timeline uses *output frame* time, never race-clock CSV time."""
    if not math.isfinite(fps) or fps <= 0 or subframes < 1:
        raise ValueError("FPS and subframes must be positive")
    rows = {}
    if timeline is not None:
        with Path(timeline).open(newline="", encoding="utf-8-sig") as f:
            for row in csv.DictReader(f):
                key = int(row["frame"])
                if key in rows:
                    raise ValueError(f"Duplicate timeline frame {key}")
                rows[key] = row["shot"], float(row["shutter"])
    plan = []
    previous = None
    for index in frame_list(frames):
        shot, duration = rows[index] if timeline is not None else ("default", 0.5 / fps)
        if shutter is not None:
            duration = float(shutter)
        # Adjacent exposures never overlap, even at a hard editorial cut.
        if not 0.0 <= duration <= 1.0 / fps + 1e-10:
            raise ValueError(f"Invalid shutter length at frame {index}: {duration} s")
        count = subframes if duration else 1
        if schedule and duration:
            bins = [int(v) for lo,hi,v in schedule if lo <= index <= hi]
            if len(bins)!=1 or not 1<=bins[0]<=128:
                raise ValueError(f"Missing, overlapping or invalid temporal schedule: {index}")
            count=bins[0]
        times = [index / fps + ((i + 0.5) / count - 0.5) * duration for i in range(count)]
        cut = previous != (index - 1, shot)
        plan.append((index, shot, cut, times))
        previous = index, shot
    return plan


def render_linear(tracer, times, cut):
    """One persistent accumulator; free each CPU-mapped HDR var before the next."""
    total = None
    stats = []
    for i, ts in enumerate(times):
        sample, info = tracer.sample(ts, cut=cut and i == 0)
        if total is None:
            total = sample
        else:
            total += sample
        del sample
        stats.append(info)
    if len(times) > 1:
        total *= np.float32(1.0 / len(times))
    return total, stats


def save_pixels(path, rgb, quality):
    # A half-written frame must never be mistaken for a resumable final.
    scratch = path.with_name(path.name + ".partial")
    try:
        im = Image.fromarray(rgb)
        if path.suffix == ".png":
            im.save(scratch, format="PNG", compress_level=2)
        else:
            im.save(scratch, format="JPEG", quality=quality, subsampling=0)
        os.replace(scratch, path)
    finally:
        scratch.unlink(missing_ok=True)


def render(args, journal, *rt, sink=None):
    """Overlap CPU delivery with rendering; queue at most one prior frame."""
    plan = sampling_plan(args.frames, args.fps, args.subframes, args.shutter, args.timeline,
                         getattr(args,'schedule',None))
    if args.format == "raw" and sink is None:
        raise ValueError("raw RGB requires an output sink")
    if not math.isfinite(args.ev) or not -30 <= args.ev <= 30:
        raise ValueError("Expected a fixed exposure in stops between -30 and +30")
    if sink is None:
        for index, *_ in plan:
            dst = args.out / f"{index:06d}.{args.format}"
            if dst.exists() and not args.overwrite:
                raise FileExistsError(f"Use a new directory or --overwrite: {dst}")
    tracer = PathTracer(args, journal, *rt)
    journal("plan", count=len(plan), format=args.format if sink is None else "stream",
            camera=args.camera, subframes=args.subframes, ev=args.ev,
            shutter="box-midpoint", accumulation="float32 linear HdrColor RGB")

    # Evaluate the display transform only once. After the filmic rolloff,
    # inputs >= 8 are white. A dense LUT avoids pow() over the whole film.
    lut = display(np.linspace(0, 8, 65536, dtype=np.float32), 0)
    scale = np.float32(65535.0 / 8.0 * 2.0 ** args.ev)

    def deliver(index, shot, cut, linear, stats):
        stripe = linear[::8, ::8]
        y = stripe @ np.array([0.2126, 0.7152, 0.0722], np.float32)
        values = np.percentile(y, (5, 50, 95, 99.9)).round(7).tolist()
        if getattr(args,'linear',False):
            # Keep the physical radiance around for later camera-response tests.
            # Stored only on the mounted volume and never in lightweight receipts.
            np.save(args.out / f"{index:06d}.npy",linear,allow_pickle=False)
        camera_response = getattr(args, "camera_response", None)
        if getattr(args,'sensor_with_timing',None) is not None:
            rgb=args.sensor_with_timing(index,shot,linear,stats)
            gate=linear.shape
            # The onboard lens integrates a larger source gate into its fixed
            # 1080-line delivery gate. The sensor, not this check, does the work.
            if args.camera=='/World/Cars/W09_44/ReplayCam' and args.format=='raw' and sink is not None:
                if linear.shape!=(1512,2688,3):raise ValueError('Invalid full onboard camera gate')
                gate=(1080,1920,3)
            if rgb.shape != gate or rgb.dtype != np.uint8:
                raise ValueError("Timed camera RGB8 output does not match its film gate")
        elif camera_response is not None:
            rgb = camera_response(linear, shot, ev=args.ev)
            if rgb.shape != linear.shape or rgb.dtype != np.uint8:
                raise ValueError("Camera must return a native RGB8 image")
        else:
            linear *= scale
            np.clip(linear, 0, 65535, out=linear)
            np.rint(linear, out=linear)
            rgb = lut[linear.astype(np.uint16)]
        name = None
        if sink is not None:
            sink(index, rgb)
        else:
            name = f"{index:06d}.{args.format}"
            save_pixels(args.out / name, rgb, args.quality)
        journal("frame", frame=index, file=name, shot=shot, cut=cut, samples=stats,
                linear_y_p5_p50_p95_p999=values, rgb_mean=round(float(rgb[::8, ::8].mean()), 3))
        if getattr(args,'linear',False):
            print('OVRTX HDR',index,'shutter',len(stats),'converged',all(s['converged'] for s in stats),flush=True)

    started = time.perf_counter()
    times = []
    with ThreadPoolExecutor(max_workers=1, thread_name_prefix="frame-output") as io:
        pending = None
        for index, shot, cut, ts in plan:
            linear, stats = render_linear(tracer, ts, cut)
            master = os.environ.get('BH_MASTER')=='1'
            if master:
                assert len(stats)==len(ts)==8 and all(s['converged'] for s in stats)
                assert np.isfinite(linear).all() and np.std(linear[::8,::8])>1.e-4
            if not times and (tracer.medium is not None or master):
                assert len(stats)==len(ts) and all(s['converged'] for s in stats)
                assert np.isfinite(linear).all() and np.std(linear[::8,::8])>1.e-4
                journal('first_frame_passed',frame=index,exposures=len(stats))
            times.append(sum(item["render_s"] for item in stats))
            if pending is not None:
                pending.result()
            pending = io.submit(deliver, index, shot, cut, linear, stats)
            if (len(times)==1 and (tracer.medium is not None or master)) or (master and len(times)%16==0):
                pending.result()
                print('SOURCE FRAME CHECKPOINT',index,flush=True)
            del linear
        pending.result()
    elapsed = time.perf_counter() - started
    summary = dict(frames=len(plan), first=plan[0][0], last=plan[-1][0],
                   subframes=sum(len(p[-1]) for p in plan), spp=args.spp,
                   first_render_s=round(times[0], 5), frame_loop_s=round(elapsed, 5),
                   median_later_render_s=round(float(np.median(times[1:])), 5) if len(times)>1 else None)
    journal("sequence", **summary)
    (args.out / "render-summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    return summary


def render_frames(stage, *, out, frames, camera=CAMERA, timeline=None, fps=50.0,
                  width=1920, height=1080, subframes=1, shutter=None, spp=8, spi=8,
                  bounces=3, ev=0.0, denoise=True, warmup=1, cache=None,
                  output="png", quality=95, sink=None, overwrite=False):
    """Render a pass or chunk. sink(frame_index, rgb_uint8) receives ordered frames.

    A sink runs on a single output thread and replaces file output. It may write
    to the stdin of an encoder. An exception in the sink aborts the render.
    """
    args = argparse.Namespace(
        mode="render", out=Path(out), stage=Path(stage), camera=camera,
        frames=frames, timeline=timeline, fps=fps, subframes=subframes, shutter=shutter,
        width=width, height=height, spp=spp, spi=spi, bounces=bounces, ev=ev,
        denoise=denoise, warmup=warmup, cache=Path(cache) if cache else None,
        format=output, quality=quality, overwrite=overwrite)
    return execute(args, sink=sink)


def execute(args, sink=None):
    args.out.mkdir(exist_ok=True, parents=True)
    journal = Journal(args.out / f"{args.mode}.jsonl")
    result = None
    try:
        if args.mode == "render":
            if args.format not in ("png", "jpg", "raw") or not 1 <= args.quality <= 100:
                raise ValueError("Expected png, jpg or raw and JPEG quality 1..100")
            if args.stage is None:
                raise ValueError("render requires --stage")
            args.frames = frame_list(args.frames)
        with session(args, journal) as runtime:
            if args.mode == "render":
                result = render(args, journal, *runtime, sink=sink)
            else:
                {"smoke": smoke, "minimal": minimal}[args.mode](args, journal, *runtime)
    except BaseException as e:
        journal("error", type=type(e).__name__, message=str(e))
        raise
    if args.mode in ('render','smoke') and args.denoise:
        native=args.out / f"{args.mode}-ovrtx.log"
        errors=[line.strip()[:450] for line in native.read_text(errors='replace').splitlines()
                if 'skipping denoising' in line.lower() or
                ('[error]' in line.lower() and ('denois' in line.lower() or 'optix_error' in line.lower()))]
        if errors:
            raise RuntimeError("Native denoising was requested but failed: "+errors[-1])
    journal("finished", task=args.mode)
    return result


def main(argv=None, *, camera_response=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("mode", choices=["smoke", "minimal", "render"])
    p.add_argument("--out", required=True, type=Path)
    p.add_argument("--cache", type=Path, help="optional writable OVRTX cache")
    p.add_argument("--width", type=int, default=640)
    p.add_argument("--height", type=int, default=360)
    p.add_argument("--spp", type=int, default=8)
    p.add_argument("--spi", type=int, default=4, help="samples per PT iteration")
    p.add_argument("--warmup", type=int, default=1)
    p.add_argument("--bounces", type=int, default=3)
    p.add_argument("--ev", type=float, default=0.0)
    p.add_argument("--denoise", action=argparse.BooleanOptionalAction, default=True)
    p.add_argument("--stage", type=Path, help="root USD for render")
    p.add_argument("--camera", default=CAMERA)
    p.add_argument("--fps", type=float, default=50.0)
    p.add_argument("--frames", default="0", help="indices or half-open slices, e.g. 0,12,25:50")
    p.add_argument("--timeline", type=Path, help="CSV frame,shot,shutter (duration in seconds)")
    p.add_argument("--subframes", type=int, default=1)
    p.add_argument("--schedule", type=json.loads, help="Inclusive frame windows [[first,last,shutter_samples],...]")
    p.add_argument("--linear", action="store_true", help="Also retain native float32 shutter-averaged HDR on disk")
    p.add_argument("--shutter", type=float, help="seconds; overrides CSV; else half-frame")
    p.add_argument("--format", choices=["png", "jpg", "raw"], default="png",
                   help="raw emits packed RGB24 on stdout; logs go to stderr and --out")
    p.add_argument("--quality", type=int, default=95, help="JPEG, 4:4:4")
    p.add_argument("--overwrite", action="store_true", help="replace existing numbered frames")
    args = p.parse_args(argv)
    args.camera_response = camera_response
    if args.mode == "render" and args.format == "raw":
        # Reserve the original stdout for pixels before loading the runtime:
        # native logs may use file descriptor 1 directly, not sys.stdout.
        sys.stdout.flush()
        with os.fdopen(os.dup(1), "wb") as stream:
            os.dup2(2, 1)
            execute(args, sink=lambda _index, rgb: stream.write(memoryview(rgb).cast("B")))
    else:
        execute(args)


if __name__ == "__main__":
    main()
