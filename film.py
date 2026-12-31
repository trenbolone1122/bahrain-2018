"""Local frame queues, CPU passes and 50 Hz finish. No service accounts required."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess as sp
import tempfile
import wave
import zlib

import queue_plan
from rain import wet_plan

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "out"
BIN = ROOT / "build/bin"
N = 1920 * 1080 * 3
HEADER = b"P6\n1920 1080\n255\n"
AUDIO = {"race": "data/bahrain_soft.wav", "water": "rain/bts3.wav", "breakdown": "inline/freeze.wav"}
LENGTH = {"race": 1594, "water": 320, "breakdown": 1438}
ENV = dict(os.environ, WHEEL_Z="-.14", APEX_FULL_TRACK="1", BH_REFRACT="1",
           BH_GRASS_TEST="1", MALLOC_ARENA_MAX="8")
ENV.pop("BH_GATE", None)  # the interactive farm gate is not part of a local job
for key, default in (("APEX_OIDN_DEVICE", "cuda"), ("APEX_OIDN_DIR", str(ROOT / "oidn/lib")),
                     ("BH_THREADS", "14"), ("APEX_PACK_THREADS", "16")):
    ENV.setdefault(key, default)
ENV["LD_LIBRARY_PATH"] = ENV["APEX_OIDN_DIR"] + ":" + ENV.get("LD_LIBRARY_PATH", "")


def schedules(variant):
    path = ROOT / ("queue_plan.py" if variant == "dry" else "rain/wet_plan.py")
    tag = hashlib.sha256(path.read_bytes()).hexdigest()
    plans = (queue_plan.plan("final", 1920, 512, tag, "") if variant == "dry"
             else wet_plan.plan("wetlocal", "final", 512, tag))
    return [part["queue"] for part in plans]


def ordered(variant):
    return sorted(q for lane in schedules(variant) for q in lane)


def check():
    for variant, count in (("dry", 1591), ("wet", 480)):
        q = ordered(variant)
        expected = [i for i in range(1594) if not 1094 <= i < 1097] if variant == "dry" else list(range(480))
        assert [v[0] for v in q] == expected and len(q) == count
        assert all(w == 1920 and spp == 512 and r == int(f >= 1097 or variant == "wet")
                   for f, w, spp, r, _, _ in q)
        print(variant, len(q), "exposures; lane sizes", list(map(len, schedules(variant))))
    for name, path in AUDIO.items():
        with wave.open(str(ROOT / path)) as wav:
            assert wav.getnchannels() == 2 and wav.getframerate() == 48000
            assert wav.getnframes() == (2046 if name == "race" else LENGTH[name]) * 960
    for name, size in (("intro", 724*93*4), ("onboard", 608*93*4), ("replay", N)):
        assert len(zlib.decompress((ROOT / "art" / (name + ".deflate")).read_bytes())) == size
    assert len((ROOT / "inline/wheel.dat").read_text().splitlines()) == 376
    print("Audio and titles OK")


def plate(variant, n):
    p = OUT / variant / f"{n:05}.ppm"
    with p.open("rb") as f:
        if f.read(len(HEADER)) != HEADER or p.stat().st_size != N + len(HEADER):
            raise ValueError(f"Not a complete 1080p RGB plate: {p}")
        return f.read()


def render(args):
    v = args.variant
    q = ordered(v) if args.lane is None else schedules(v)[args.lane]
    if args.frame is not None:
        q = [row for row in q if row[0] == args.frame]
        if not q:
            raise ValueError("Not an exposed frame in this queue")
    dest = OUT / v
    dest.mkdir(exist_ok=True)
    if args.resume:
        jobs = []
        for row in q:
            try:
                plate(v, row[0])
            except (FileNotFoundError, ValueError):
                jobs.append(row)
        q = jobs
    if not q:
        print("No missing plates")
        return
    src = ROOT / "build" / v
    for asset in ("road", "verge_grass", "pilot_gloves", "bh_cover_v1", "bh_monocoque_v1", "body_airbox_v3"):
        if not (src / "assets" / (asset + ".ppm")).is_file():
            raise FileNotFoundError(f"Missing {asset}. Run bash build.sh assets and build the renderer.")
    with tempfile.NamedTemporaryFile(mode="w", dir=dest) as f:
        for n, w, spp, rep, dt, ev in q:
            f.write(f"{n} {w} {spp} {rep} {dt:.8f} {ev:.8f}\n")
        f.flush()
        sp.run(["./build/bahrain", f.name, dest], cwd=src, env=ENV, check=True)
    for n, *_ in q:
        plate(v, n)


def rigs():
    for program, first, end, filename in (("inline", 0, 189, "freeze.rgb"), ("making", 240, 400, "hand.rgb")):
        with (OUT / filename).open("wb") as f:
            sp.run([BIN / program, str(first), str(end)], cwd=ROOT / "apex", env=ENV, stdout=f, check=True)
            if f.tell() != (end-first)*N:
                raise ValueError(filename)


def encode(name, program, frames=(), suffix=""):
    output = OUT / (name + suffix + ".mp4")
    tmp = output.with_suffix(".part.mp4")
    crf, group, preset = {"race": (13, 100, "slow"), "water": (12, 50, "slow"),
                          "breakdown": (13, 50, "medium")}[name]
    cmd = ["ffmpeg", "-y", "-v", "error", "-xerror", "-nostdin", "-f", "rawvideo", "-pix_fmt", "rgb24",
           "-s", "1920x1080", "-r", "50", "-i", "pipe:0", "-i", ROOT / AUDIO[name], "-map", "0:v", "-map", "1:a",
           "-vf", "scale=out_color_matrix=bt709:out_range=tv:flags=accurate_rnd+full_chroma_int,format=yuv420p",
           "-colorspace", "bt709", "-color_primaries", "bt709", "-color_trc", "bt709",
           "-c:v", "libx264", "-profile:v", "high", "-level:v", "4.2", "-preset", preset, "-crf", str(crf),
           "-g", str(group), "-fps_mode", "passthrough", "-c:a", "aac", "-b:a", "320k", "-movflags", "+faststart"]
    if name == "race":
        cmd += ["-af", "atrim=end_sample=1530240,afade=t=out:st=31.76:d=0.12"]
    if name == "breakdown" and not suffix:
        cmd += ["-metadata", "comment=Original race footage at 8.10-12.06 s: Formula 1, Bahrain 2018. Reconstructed sound."]
    cmd.append(tmp)
    if name == "water":
        cmd += ["-map", "0:v", "-an", "-c:v", "rawvideo", "-pix_fmt", "rgb24", "-threads", "2",
                "-fps_mode", "passthrough", "-f", "rawvideo", OUT / "water.rgb"]
    env = ENV.copy()
    env.pop("BH_CG_ONLY", None)
    if suffix == "-cg":
        env["BH_CG_ONLY"] = "1"
    with sp.Popen([BIN / program], cwd=OUT, env=env, stdin=sp.PIPE, stdout=sp.PIPE) as comp:
        with sp.Popen(cmd, stdin=comp.stdout) as enc:
            comp.stdout.close()
            with comp.stdin:
                for frame in frames:
                    if len(frame) != N:
                        raise ValueError("Short picture")
                    comp.stdin.write(frame)
            if comp.wait() or enc.wait():
                raise RuntimeError(f"{name} composition or encode failed")
    v, a = json.loads(sp.check_output(["ffprobe", "-v", "error", "-show_streams", "-of", "json", tmp]))["streams"]
    n = LENGTH[name]
    assert (v["width"], v["height"], v["avg_frame_rate"], int(v["nb_frames"])) == (1920, 1080, "50/1", n)
    assert a["channels"] == 2 and abs(float(a["duration"]) - n/50) < .002
    tmp.replace(output)
    print(output, n, "frames")


def dry(a, b):
    for i in range(a, b):
        yield plate("dry", i)


def raw(filename, count):
    with (OUT / filename).open("rb") as f:
        if os.fstat(f.fileno()).st_size != N*count:
            raise ValueError(f"Wrong length: {filename}")
        for _ in range(count):
            yield f.read(N)


def finish(name, cg_only):
    if name == "race":
        for layer in ("intro", "onboard", "replay"):
            (OUT / (layer + ".bin")).write_bytes(zlib.decompress((ROOT / "art" / (layer + ".deflate")).read_bytes()))
        encode(name, "merge", (plate("dry", q[0]) for q in ordered("dry")))
    elif name == "water":
        for layer in ("title.rgba", "grip.rgba"):
            shutil.copyfile(ROOT / "rain" / layer, OUT / layer)
        with (OUT / "scene.rgb").open("wb") as f:
            for i in range(480):
                f.write(plate("wet", i))
        encode(name, "wipe")
    else:
        (OUT / "labels.bin").write_bytes(zlib.decompress((ROOT / "inline/labels.z").read_bytes()))
        shutil.copyfile(ROOT / "build/wheel.dat", OUT / "wheel.dat")
        (OUT / "dry.rgb").write_bytes(plate("dry", 522))
        if cg_only:
            shutil.copyfile(OUT / "dry.rgb", OUT / "real.rgb")
        else:
            ref = ROOT / "reference/clip.mp4"
            sp.run(["ffmpeg", "-y", "-v", "error", "-xerror", "-i", ref, "-an", "-vf",
                    "trim=start_frame=522:end_frame=720", "-fps_mode", "passthrough", "-pix_fmt", "rgb24",
                    "-f", "rawvideo", OUT / "match.rgb"], check=True)
            (OUT / "real.rgb").write_bytes(next(raw("match.rgb", 198)))
        def sequence():
            yield from dry(306, 522)
            yield from raw("freeze.rgb", 189)
            yield from (dry(522, 720) if cg_only else raw("match.rgb", 198))
            yield from dry(1345, 1545)
            yield from dry(1385, 1545)
            yield from raw("water.rgb", 320)
            yield from dry(720, 875)
        encode(name, "edit", sequence(), "-cg" if cg_only else "")


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    cmds = p.add_subparsers(dest="cmd", required=True)
    cmds.add_parser("check")
    cmds.add_parser("rig")
    r = cmds.add_parser("render")
    r.add_argument("variant", choices=("dry", "wet"))
    r.add_argument("--frame", type=int)
    r.add_argument("--lane", type=int, choices=range(4))
    r.add_argument("--resume", action="store_true")
    s = cmds.add_parser("finish")
    s.add_argument("name", choices=tuple(LENGTH))
    s.add_argument("--cg-only", action="store_true", help="replace the breakdown's live-action insert with CG")
    opts = p.parse_args()
    OUT.mkdir(exist_ok=True)
    if opts.cmd == "render":
        render(opts)
    elif opts.cmd == "finish":
        finish(opts.name, opts.cg_only)
    elif opts.cmd == "rig":
        rigs()
    else:
        check()
