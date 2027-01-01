"""One detached CUDA solve and bounded OpenUSD conversion, principal cars only.

After approval, managed-compute preflight and the filmwake02 checkpoint:
  BH_NVIDIA_AUTHORIZED=1 BH_PROFILE=fx BH_ACCEL=rtx \
    modal run --detach setup/warpfx/newwake/wake_job.py
Never rerun this launcher to check status. Use the printed call ID in wait.py.
"""

import os
from pathlib import Path

import modal


HERE = Path(__file__).resolve().parent
FX = HERE.parent
SETUP = FX.parent
ROOT = SETUP.parent
NAME = "warpwake01"
STORE = "bahrain-ovrtx-work"
app = modal.App("job-bahrain-warpeject")
volume = modal.Volume.from_name(STORE)
if (os.environ.get("BH_NVIDIA_AUTHORIZED") != "1" or os.environ.get("BH_PROFILE") != "fx"
        or os.environ.get("BH_ACCEL") != "rtx"):
    raise RuntimeError("Only the previously authorized fx / rtx profile is supported")

image = (modal.Image.from_registry(
    os.environ["BH_RUN_IMAGE"],
    setup_dockerfile_commands=["ENTRYPOINT []", "CMD []"])
    .env({"BH_RUN_IMAGE":os.environ["BH_RUN_IMAGE"]}).env({"NVIDIA_DRIVER_CAPABILITIES": "all", "NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED": "1",
          "BH_ENVS": "/env", "BH_PYTHON": "/usr/bin/python3.12", "PYTHONDONTWRITEBYTECODE": "1",
          "BH_PROFILE": "fx", "BH_ACCEL": "rtx", "BH_NVIDIA_AUTHORIZED": "1",
          "OMP_NUM_THREADS": "4", "OPENBLAS_NUM_THREADS": "1", "WHEEL_Z": "-.14",
          "APEX_FULL_TRACK": "1"}))
for pin in ("install.sh", "roots.txt", "usd.txt", "sim.txt", "joint.txt"):
    image = image.add_local_file(SETUP/pin, "/pins/"+pin, copy=True)
image = image.run_commands("bash /pins/install.sh usd sim joint")
for script in ("contact.py", "smoke.py", "kernels.py", "spray.py", "mesh.py", "film.py"):
    image = image.add_local_file(FX/script, "/src/setup/warpfx/"+script)
for script in ("wake_kernels.py", "solve.py", "author.py"):
    image = image.add_local_file(HERE/script, "/src/setup/warpfx/newwake/"+script)
for name in ("setup/targets/road.npz", "setup/targets/cameras.csv", "replay/r01/track/water.py"):
    image = image.add_local_file(ROOT/name, "/src/"+name)


@app.function(image=image, volumes={"/work": volume}, gpu="RTX-PRO-6000", cpu=8,
              memory=65536, timeout=1800, retries=0, max_containers=1,
              scaledown_window=2, allow_pickle=False)
def convert():
    import hashlib
    import json
    import os
    from pathlib import Path
    import shutil
    import subprocess
    import tempfile
    import time
    import traceback
    import zipfile

    jobs = Path("/work/jobs")
    source = jobs/"physfit02/race.npz"
    prior = jobs/"warprace01"
    film = jobs/"filmwake02/fx/displacement.npz"
    job = jobs/NAME
    job.mkdir(parents=True, exist_ok=False)
    fx = job/"fx"
    fx.mkdir()
    report = job/"result.json"
    layer = fx/"spray.usdc"
    seed = 20180408
    start = time.monotonic()
    rec = dict(name=NAME, task="four-car-wake", volume=STORE, ok=False, phase="starting",
               receipt=str(report.relative_to("/work")), source=str(source), film=str(film),
               output=str(fx), layer=str(layer), root="/World/Spray", seed=seed, packets=2450000,
               timings={})
    env = dict(os.environ, PYTHONPATH="/src/setup/warpfx/newwake:/src/setup/warpfx",
               PYTHONUNBUFFERED="1", PXR_WORK_THREAD_LIMIT="8")
    scripts = Path("/src/setup/warpfx/newwake")
    small = ("warp.json", "wake_probe.json", "contacts.json", "spray.json", "spray.film.json")

    def check(ok, why):
        if not ok:
            raise ValueError(why)

    def read(path):
        return json.loads(path.read_text())

    def sha(path):
        digest = hashlib.sha256()
        with path.open("rb") as stream:
            for block in iter(lambda: stream.read(8*1024*1024), b""):
                digest.update(block)
        return digest.hexdigest()

    def checkpoint(phase):
        rec.update(phase=phase, seconds=round(time.monotonic()-start, 3))
        report.write_text(json.dumps(rec, indent=2, allow_nan=False)+"\n")
        volume.commit()
        print("CHECKPOINT", phase, rec["seconds"], flush=True)

    def run(step, interpreter, *args):
        now = time.monotonic()
        print("START", step, flush=True)
        command = ["/env/"+interpreter+"/bin/python", "-B", "-u", *map(str, args)]
        proc = subprocess.Popen(command, env=env, cwd="/src", stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True, errors="replace")
        tail = ""
        for line in proc.stdout:
            tail = (tail+line)[-1800:]
            print(line.rstrip()[:900], flush=True)
        rec["code"] = proc.wait()
        rec["timings"][step] = round(time.monotonic()-now, 3)
        if rec["code"]:
            rec["failure_tail"] = tail
            raise RuntimeError(f"{step} failed, exit {rec['code']}")

    def archive(src, dest):
        # Standard NPZ, streamed member by member using bounded memory.
        # Do not pass a multi-GB NumPy object through a managed call.
        with zipfile.ZipFile(src) as z, zipfile.ZipFile(
                dest, "x", compression=zipfile.ZIP_DEFLATED, compresslevel=1) as out:
            for name in z.namelist():
                check(name.endswith(".npy") and Path(name).name == name, "Invalid NPZ member")
                with z.open(name) as a, out.open(name, "w", force_zip64=True) as b:
                    shutil.copyfileobj(a, b, 4*1024*1024)
        with zipfile.ZipFile(src) as a, zipfile.ZipFile(dest) as b:
            check([(q.filename, q.file_size, q.CRC) for q in a.infolist()] ==
                  [(q.filename, q.file_size, q.CRC) for q in b.infolist()],
                  "Compressed cache CRC mismatch")

    try:
        gpu = subprocess.check_output(
            ["nvidia-smi", "--query-gpu=name,driver_version,memory.total", "--format=csv,noheader"],
            text=True).strip()
        rec["gpu"] = gpu
        check(len(gpu.splitlines()) == 1 and "RTX PRO 6000" in gpu, "Unexpected GPU: "+gpu)
        for dependency in ("physfit02", "wheelcheck01", "warpphys03", "warprace01", "warpthin01"):
            check(read(jobs/dependency/"result.json")["ok"], "Invalid prerequisite "+dependency)
        original = read(prior/"result.json")
        check(original["phase"] == "verified" and original["emitted"] == 694798
              and original["physical_samples"] == 13892879 and original["contacts"] == 130512
              and (prior/"fx/droplets.npz").stat().st_size == original["files"]["droplets.npz"],
              "Missing prior Warp validation")
        rec["source_sha256"] = sha(source)
        check(rec["source_sha256"] == original["source_sha256"] ==
              "b042619bc462776bc6583934c7edb4cd128731f8b7f0f931b94bed2a543475ab",
              "PhysX cache changed")
        rec["road_sha256"] = sha(Path("/src/setup/targets/road.npz"))
        check(rec["road_sha256"] == "31ad8c3e219486a1a3c9d5422a8bfcae3b73cbcc952cd313166e684087157b33",
              "Ground mesh changed")
        marker = read(film.with_name("displacement-verified.json"))
        rec["film_sha256"] = sha(film)
        check(marker["ok"] and marker["sha256"] == rec["film_sha256"]
              == "ebb9607059fe8d1bef5c36a7edfbcd93773893edc1b3a25f793d767401be6ab7"
              and marker["source"] == rec["source_sha256"] and marker["frames"] == 1094
              and marker["cars"] == [44, 14, 31, 27, 10, 20, 28, 55, 9, 18, 8, 2, 35, 11]
              and marker["bytes"] == film.stat().st_size, "Film cache not verified")
        rec["ledger_airborne_l"] = marker["primary"]["airborne_l"]
        rec["prior_job"] = "warprace01"
        checkpoint("gates-passed")

        run("smoke", "sim", scripts.parent/"smoke.py", "--device", "cuda:0", "--out", fx/"warp.json")
        smoke = read(fx/"warp.json")
        check(smoke["status"] == "PASS" and smoke["cuda"]["is_cuda"]
              and smoke["cuda"]["hit_count"] == 375 and smoke["cuda"]["repeat_bitwise"]
              and "RTX PRO 6000" in smoke["cuda"]["device_name"], "Hardware smoke mismatch")
        rec.update(device=smoke["cuda"]["device"], warp_version=smoke["warp_version"])
        checkpoint("cuda-smoke-passed")

        with tempfile.TemporaryDirectory(prefix="wake-") as folder:
            local = Path(folder)
            # solve.py stops on any failure in its two repeated small live
            # wake batches before it reaches the full emitter and integrator.
            run("solve", "sim", scripts/"solve.py", "--cache", source, "--film", film,
                "--out", local, "--packets", rec["packets"])
            for name in ("wake_probe.json", "contacts.json", "spray.json"):
                shutil.copyfile(local/name, fx/name)
            probe = read(fx/"wake_probe.json")
            spray = read(fx/"spray.json")
            check(probe["status"] == "PASS" and probe["is_cuda"] and probe["repeat_bitwise"]
                  and probe["rays"] == 2048 and probe["dry_bypasses"] == 32,
                  "Representative wake batch failed")
            check(spray["status"] == "PASS" and spray["is_cuda"] and not spray["traffic"]
                  and spray["order"] == [44, 14, 31, 27] and spray["seed"] == seed
                  and spray["frames"] == 1094 and spray["skip_after_frames"] == [305]
                  and spray["emitted"] > 2*original["emitted"] and all(spray["checks"].values())
                  and spray["water"]["missed_intervals"] == 0
                  and abs(spray["water"]["airborne_l"]-rec["ledger_airborne_l"]) < 1.e-5,
                  "Failed spray integrity")
            rec.update(emitted=spray["emitted"], physical_samples=spray["sampled_particles"],
                       airborne_l=spray["water"]["airborne_l"],
                       represented_l=spray["water"]["represented_l"],
                       probe=probe["status"], impacts=spray["ground_hits"])
            checkpoint("wake-verified")

            then = time.monotonic()
            archive(local/"droplets.npz", fx/"droplets.npz")
            rec["timings"]["compress"] = round(time.monotonic()-then, 3)
            rec["cache_bytes"] = (fx/"droplets.npz").stat().st_size
            checkpoint("compressed-cache")
            # Reserve at least 50 MB for sidecars, respecting a hard combined
            # cap of 20 decimal GB even for an unexpectedly dense rain film.
            gb = min(17.5, 19.95-rec["cache_bytes"]/1.e9)
            rec["layer_budget_gb"] = gb
            run("author", "usd", scripts/"author.py", local/"droplets.npz",
                "--out", local/layer.name, "--grains", 6, "--filaments", 4, "--max-gb", gb)
            look = read(local/"spray.film.json")
            check(look["status"] == "PASS" and look["reopened"] and look["mode"] == "grain"
                  and look["texture"] is None and look["root"] == rec["root"]
                  and not look["emission_lighting"] and look["time_samples"] == 1096
                  and look["physical_samples"] == rec["physical_samples"]
                  and look["original_physical_emissions"] == rec["emitted"]
                  and abs(look["airborne_l"]-rec["airborne_l"]) < 1.e-4,
                  "Closed USDC lost trajectories or physical water")
            rec["layer_sha256"] = sha(local/layer.name)
            for name in ("spray.usdc", "spray.film.json"):
                shutil.copyfile(local/name, fx/name)
                check((fx/name).stat().st_size == (local/name).stat().st_size,
                      "Incomplete volume copy: "+name)
            rec["files"] = {p.name: p.stat().st_size for p in fx.iterdir() if p.is_file()}
            check(sum(rec["files"].values()) < 20_000_000_000, "Combined byte cap exceeded")
            checkpoint("layer-committed")
        check(sha(layer) == rec["layer_sha256"], "Committed layer SHA mismatch")
        run("reopen", "usd", scripts/"author.py", layer, "--verify-only")
        rec.update(ok=True, volume_reopen=True)
    except Exception:
        rec.update(failed_after=rec["phase"], error=traceback.format_exc()[-1400:])
        print(rec["error"], flush=True)
    checkpoint("verified" if rec["ok"] else "failed")
    rec["assets"] = {"receipt.json": report.read_bytes()}
    for name in small:
        p = fx/name
        if p.is_file() and p.stat().st_size < 150_000:
            rec["assets"][name] = p.read_bytes()
    return rec


@app.local_entrypoint()
def main():
    with (HERE/(NAME+".call")).open("x") as stream:
        call = convert.spawn()
        stream.write(call.object_id)
    print("Submitted", NAME, call.object_id, flush=True)
