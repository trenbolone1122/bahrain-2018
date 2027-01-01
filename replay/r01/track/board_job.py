"""One CPU-only corrective layer. Reuse committed layers; never render or flatten."""
from pathlib import Path

import os
import modal


HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent.parent if HERE.name == "track" else Path("/src")
TASK = "boards01"
STORE = "bahrain-ovrtx-work"
app = modal.App("job-bahrain-boards")
volume = modal.Volume.from_name(STORE)
image = (
    modal.Image.from_registry(
        os.environ["BH_RUN_IMAGE"],
        setup_dockerfile_commands=["ENTRYPOINT []", "CMD []"],
    )
    .env({"BH_RUN_IMAGE":os.environ["BH_RUN_IMAGE"]}).env({"NVIDIA_DRIVER_CAPABILITIES": "all", "NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED": "1",
          "BH_ENVS": "/env", "BH_PYTHON": "/usr/bin/python3.12", "PYTHONDONTWRITEBYTECODE": "1",
          "BH_PROFILE": "usd", "BH_ACCEL": "cpu", "BH_NVIDIA_AUTHORIZED": "0",
          "OMP_NUM_THREADS": "4", "OPENBLAS_NUM_THREADS": "1", "WHEEL_Z": "-.14",
          "APEX_FULL_TRACK": "1"})
)
for name in ("install.sh", "roots.txt", "usd.txt"):
    image = image.add_local_file(ROOT/"setup"/name, "/pins/"+name, copy=True)
image = image.run_commands("bash /pins/install.sh usd")
for rel in ("setup/bridge/bridge.py", "setup/targets/camera_layer.py",
            "replay/r01/display/author.py", "replay/r01/track/boards.py"):
    image = image.add_local_file(ROOT/rel, "/src/"+rel)


@app.function(image=image, volumes={"/work": volume}, gpu=None, cpu=8, memory=24576,
              timeout=1200, retries=0, max_containers=1, scaledown_window=2, allow_pickle=False)
def correct():
    import hashlib
    import json
    import os
    from pathlib import Path
    import subprocess
    import time
    import traceback

    start = time.monotonic()
    work = Path("/work")
    job = work/"jobs"/TASK
    job.mkdir(parents=True, exist_ok=False)
    root = work/"replay/r01"
    source = root/"display/SakhirDisplay.usda"
    pilots = work/"jobs/paritystage01"
    output = root/"track"/TASK
    entry = output/"SakhirBoards.usda"
    receipt, log = job/"result.json", job/"runner.log"
    record = dict(name=TASK, task="board-correction", device="cpu", cpu=8, memory_mib=24576,
                  timeout_s=1200, volume=STORE, receipt=str(receipt.relative_to(work)),
                  source=str(source), entry=str(entry), pilots=str(pilots), ok=False)

    def checkpoint(state):
        record.update(phase=state, seconds=round(time.monotonic()-start, 3))
        receipt.write_text(json.dumps(record, indent=2, allow_nan=False)+"\n")
        volume.commit()
        print(state, record["seconds"], flush=True)

    def run(script, *args):
        cmd = ["/env/usd/bin/python", "-B", "-u", "replay/r01/"+script, *map(str, args)]
        proc = subprocess.run(cmd, cwd="/src", env=dict(os.environ, PXR_WORK_THREAD_LIMIT="8"),
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                              errors="replace")
        with log.open("a") as f:
            print(*cmd, file=f)
            f.write(proc.stdout)
        record["code"] = proc.returncode
        if proc.returncode:
            raise RuntimeError(f"{script}: {proc.stdout[-1500:]}")
        value = json.loads(proc.stdout.strip().splitlines()[-1])
        if not value.get("ok"):
            raise RuntimeError(f"Verification did not pass: {script}")
        return value

    try:
        if output.exists() or os.environ.get("BH_ACCEL") != "cpu" or Path("/dev/nvidia0").exists():
            raise RuntimeError("Need new output on an isolated CPU worker")
        pins = Path("/env/usd/versions.txt").read_text().splitlines()
        if not {"numpy==2.2.6", "pillow==11.3.0", "scipy==1.15.3", "usd-core==25.11"}.issubset(pins):
            raise RuntimeError("Unexpected USD environment")
        record["packages"] = pins
        ads = json.loads((work/"jobs/ads02/result.json").read_text())
        base = json.loads((pilots/"result.json").read_text())
        if (not ads["ok"] or ads["phase"] != "verified" or ads["entry"] != str(source) or
                ads["checks"] != 13128 or not base["ok"]):
            raise RuntimeError("Expected verified ads02 over paritystage01")
        for name, item in ads["files"].items():
            if hashlib.sha256((source.parent/name).read_bytes()).hexdigest() != item["sha256"]:
                raise RuntimeError(f"Changed display file: {name}")
        record["camera_sha256"] = hashlib.sha256((pilots/"lenses.csv").read_bytes()).hexdigest()
        checkpoint("preflight")
        args = ("--track", source, "--out", output, "--pilots", pilots, "--shot-dir", job)
        data = run("track/boards.py", *args, "--center", "761.10", "51.46", "4.62",
                   "--yaw", "-23.21", "--size", "24.74", "1.88")
        if (not data["art"]["animated"] or sum(x["moved"] for x in data["housing"]) != 530 or
                data["unchanged_signage_triangles"] != 1183779-530 or len(data["shots"]) != 2):
            raise ValueError("Unexpected source split or missing animation")
        record.update(shots=data["shots"], housing=data["housing"], override_bytes=data["override_bytes"])
        checkpoint("committed")
        check = run("track/boards.py", *args, "--verify-only")
        sequence = run("display/author.py", "--verify-only", "--out", source.parent, "--entry", entry,
                       "--cameras", pilots/"lenses.csv")
        for name, report in [("verify.json", check), ("display-verify.json", sequence)]:
            (job/"return"/name).write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
        if (sequence["checks"] != 13128 or not sequence["frozen_geometry_uv_normal_emission_match"]
                or sequence["states"] != {"Pit": 3, "Edition": 35} or
                [x["camera_checks"] for x in check["shots"]] != [3282, 3282]):
            raise ValueError("Panel sequence or lens checks incomplete")
        record.update(ok=True, exposure_checks=sequence["checks"], cameras_per_shot=3282,
                      unchanged_signage_triangles=check["unchanged_signage_triangles"])
    except Exception:
        record["error"] = traceback.format_exc()[-1900:]
        print(record["error"], flush=True)
    checkpoint("verified" if record["ok"] else "failed")
    record["assets"] = {"receipt.json": receipt.read_bytes()}
    for path in (output/"boards.json", job/"return/probe.json", job/"return/verify.json",
                 job/"return/display-verify.json", log):
        if path.is_file() and path.stat().st_size < 60000:
            record["assets"][path.name] = path.read_bytes()
    return record


@app.local_entrypoint()
def main():
    flag = ROOT/"setup/records"/(TASK+".call")
    flag.parent.mkdir(parents=True, exist_ok=True)
    with flag.open("x") as f:
        call = correct.spawn()
        f.write(call.object_id)
    print("Submitted", TASK, call.object_id, flush=True)
