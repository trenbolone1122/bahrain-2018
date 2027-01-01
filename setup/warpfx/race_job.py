"""One detached production Warp job. No OVRTX process or shared launcher edits.

From the project root, after approval and the managed-compute preflight:
  BH_NVIDIA_AUTHORIZED=1 BH_PROFILE=fx BH_ACCEL=rtx \
    modal run --detach setup/warpfx/race_job.py
  modal run setup/receive.py --call-id <printed call ID> --timeout 480

The second command only waits. Never restart the first command to check status.
"""

import os
from pathlib import Path

import modal


HERE = Path(__file__).resolve().parent
SETUP = HERE.parent
ROOT = SETUP.parent
NAME = "warprace01"
STORE = "bahrain-ovrtx-work"
app = modal.App("job-bahrain-warp-race")
volume = modal.Volume.from_name(STORE)

if (os.environ.get("BH_NVIDIA_AUTHORIZED") != "1" or os.environ.get("BH_PROFILE") != "fx"
        or os.environ.get("BH_ACCEL") != "rtx"):
    raise RuntimeError("This job requires the authorized fx / rtx environment")

# Match the existing fx image layer exactly. Upload only the frozen inputs, so
# unrelated edits to the shared renderer or vehicle workers cannot affect it.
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
    image = image.add_local_file(HERE/script, "/src/setup/warpfx/"+script)
for asset in ("setup/targets/road.npz", "setup/targets/cameras.csv", "replay/r01/track/water.py"):
    image = image.add_local_file(ROOT/asset, "/src/"+asset)


@app.function(image=image, volumes={"/work": volume}, gpu="RTX-PRO-6000", cpu=6, memory=32768,
              timeout=1800, scaledown_window=2, max_containers=1, retries=0, allow_pickle=False)
def race():
    import hashlib
    import json
    import os
    from pathlib import Path
    import shutil
    import subprocess
    import tempfile
    import time
    import traceback

    start = time.monotonic()
    jobs = Path("/work/jobs")
    source = jobs/"physfit02/race.npz"
    job = jobs/NAME
    job.mkdir(parents=True, exist_ok=False)
    fx = job/"fx"
    fx.mkdir()
    receipt = job/"result.json"
    log_path = job/"runner.log"
    record = dict(name=NAME, task="warp-race", profile="fx", volume=STORE, ok=False,
                  receipt=str(receipt.relative_to("/work")), source=str(source),
                  output=str(fx), layer=str(fx/"spray.usdc"), seed=20180408,
                  rate=288, slots=128, phase="starting", timings={})
    env = dict(os.environ, PYTHONUNBUFFERED="1", PYTHONPATH="/src/setup/warpfx",
               PXR_WORK_THREAD_LIMIT="6")

    def read(path):
        return json.loads(path.read_text())

    def check(ok, message):
        if not ok:
            raise RuntimeError(message)

    def checkpoint(phase):
        record.update(phase=phase, seconds=round(time.monotonic()-start, 3))
        receipt.write_text(json.dumps(record, indent=2, allow_nan=False)+"\n")
        volume.commit()
        print(phase, record["seconds"], flush=True)

    def run(label, profile, *args):
        now = time.monotonic()
        command = ["/env/"+profile+"/bin/python", "-B", "-u", *map(str, args)]
        print("START", label, flush=True)
        with log_path.open("a") as log:
            log.write("START "+label+"\n")
            child = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     env=env, cwd="/src", text=True, errors="replace")
            for line in child.stdout:
                log.write(line)
                log.flush()
                print(line.rstrip()[:800], flush=True)
            record["code"] = child.wait()
        record["timings"][label] = round(time.monotonic()-now, 3)
        check(record["code"] == 0, f"{label} failed, exit {record['code']}")

    try:
        gpu = subprocess.check_output(
            ["nvidia-smi", "--query-gpu=name,driver_version,memory.total", "--format=csv,noheader"],
            text=True).strip()
        record["gpu"] = gpu
        check(len(gpu.splitlines()) == 1 and "RTX PRO 6000" in gpu, "Unexpected accelerator: "+gpu)
        for prior in ("physfit02", "wheelcheck01", "warpphys03"):
            check(read(jobs/prior/"result.json")["ok"], "Failed prerequisite: "+prior)
        reference = read(jobs/"wheelcheck01/fx/contacts.json")
        smoke = read(jobs/"warpphys03/return/warp.json")
        check(reference["status"] == "PASS" and reference["is_cuda"]
              and reference["ray_count"] == reference["ray_hits"] == 130512,
              "Invalid prerequisite: wheelcheck01")
        check(smoke["status"] == "PASS" and smoke["cuda"]["is_cuda"]
              and smoke["cuda"]["hit_count"] == 375, "Invalid prerequisite: warpphys03")
        digest = hashlib.sha256(source.read_bytes()).hexdigest()
        expected = "b042619bc462776bc6583934c7edb4cd128731f8b7f0f931b94bed2a543475ab"
        check(digest == expected, "Authoritative physfit02 file changed")
        record.update(source_sha256=digest, prior_contact_check="wheelcheck01",
                      prior_batch="warpphys03")
        checkpoint("prerequisites-ok")

        # A small, repeated droplet batch on this worker before the large pass.
        # Compare both actual hardware output and the independent CPU oracle.
        run("sample", "sim", "setup/warpfx/smoke.py", "--device", "cuda:0",
            "--out", fx/"warp.json")
        probe = read(fx/"warp.json")
        hw = probe["cuda"]
        check(probe["status"] == "PASS" and probe["warp_version"] == "1.19.0"
              and hw["device"] == "cuda:0" and hw["is_cuda"] and hw["repeat_bitwise"]
              and "RTX PRO 6000" in hw["device_name"] and hw["count"] == 1024
              and hw["hit_count"] == smoke["cuda"]["hit_count"], "Live CUDA smoke failed")
        record.update(device=hw["device"], hardware=hw["device_name"],
                      warp_version=probe["warp_version"], smoke_hits=hw["hit_count"])
        checkpoint("live-sample-ok")

        # Strict mode gates the full emitter on the rechecked wheel contacts.
        run("simulate", "sim", "setup/warpfx/spray.py", source, "--device", "cuda:0",
            "--strict", "--out", fx, "--seed", record["seed"], "--rate", record["rate"],
            "--slots", record["slots"], "--road", "setup/targets/road.npz",
            "--cameras", "setup/targets/cameras.csv", "--water", "replay/r01/track/water.py")
        contact = read(fx/"contacts.json")
        spray = read(fx/"spray.json")
        check(contact["status"] == "PASS" and contact["is_cuda"] and not contact["persistent"]
              and contact["ray_hits"] == reference["ray_hits"], "Wheel gate disagrees with reference")
        check(spray["status"] == "PASS" and spray["device"] == "cuda:0" and spray["is_cuda"]
              and spray["frames"] == 1094 and spray["skip_after_frames"] == [305]
              and spray["emission_violations"] == 0 and spray["visible"]["min"] > 0
              and all(spray["checks"].values()), "Invalid CUDA simulation cache")
        record.update(contacts=contact["ray_hits"], emitted=spray["emitted"],
                      physical_samples=spray["sampled_particles"], impacts=spray["ground_hits"])
        checkpoint("cuda-cache-committed")

        # Assemble the crate on local scratch, then copy the closed, verified
        # files to the volume. Verify the *volume* copy with its relative map.
        with tempfile.TemporaryDirectory(prefix="warp-race-") as scratch:
            folder = Path(scratch)
            run("author", "usd", "setup/warpfx/film.py", fx/"droplets.npz",
                "--out", folder/"spray.usdc", "--filaments", 3, "--fan-scale", 1.,
                "--mist-scale", .8, "--mist-peak", .055)
            film = read(folder/"spray.film.json")
            check(film["status"] == "PASS" and film["mode"] == "soft" and film["reopened"]
                  and film["frames"] == 1094 and film["time_samples"] == 1096
                  and film["physical_samples"] == spray["sampled_particles"]
                  and film["original_physical_emissions"] == spray["emitted"]
                  and film["Fan"]["max_glint_width_m"] <= .006751,
                  "Reopened local film layer differs from the simulation")
            for name in ("spray.mist.png", "spray.usdc", "spray.film.json"):
                shutil.copyfile(folder/name, fx/name)
                check((folder/name).stat().st_size == (fx/name).stat().st_size,
                      "Incomplete volume copy: "+name)
        record["files"] = {p.name: p.stat().st_size for p in fx.iterdir() if p.is_file()}
        checkpoint("film-copied")
        run("reopen", "usd", "-c",
            "import sys,json; from pathlib import Path; from film import verify; "
            "fx=Path(sys.argv[1]); "
            "verify(fx/'spray.usdc', json.loads((fx/'spray.film.json').read_text()))", fx)
        record.update(ok=True, volume_reopen=True)
    except Exception:
        record["error"] = traceback.format_exc()[-1500:]
        record["failed_after"] = record["phase"]
        if log_path.exists():
            with log_path.open("rb") as f:
                f.seek(max(0, log_path.stat().st_size - 1500))
                record["failure_tail"] = f.read().decode("utf-8", errors="replace")
        print(record["error"], flush=True)
    checkpoint("verified" if record["ok"] else "failed")
    record["assets"] = {"receipt.json": receipt.read_bytes()}
    for file in ("warp.json", "contacts.json", "spray.json", "spray.film.json", "spray.mist.png"):
        path = fx/file
        if path.is_file() and path.stat().st_size <= 150_000:
            record["assets"][file] = path.read_bytes()
    return record


@app.local_entrypoint()
def main():
    flag = SETUP/"records"/(NAME+".call")
    flag.parent.mkdir(parents=True, exist_ok=True)
    with flag.open("x") as f:
        call = race.spawn()
        f.write(call.object_id)
    print("Submitted", NAME, call.object_id, flush=True)
