"""One CPU-only Sakhir OpenUSD conversion. No simulation or renderer imports."""
from pathlib import Path

import os
import modal


here = Path(__file__).resolve().parent
root = here.parent
source = root / "apex/assets"
run_name = "trackusd01"
store = "bahrain-ovrtx-work"
app = modal.App("job-bahrain-track-usd")
volume = modal.Volume.from_name(store)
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
for f in ("install.sh", "roots.txt", "usd.txt"):
    image = image.add_local_file(here / f, "/pins/" + f, copy=True)
image = image.run_commands("bash /pins/install.sh usd")
image = image.add_local_file(here / "bridge/bridge.py", "/src/setup/bridge/bridge.py")
for f in ("author.py", "placements.py", "surfaces.py", "water.py", "smoke.py"):
    image = image.add_local_file(root / "replay/r01/track" / f, "/src/replay/r01/track/" + f)
for f in ("road.ppm", "verge_grass.ppm"):
    image = image.add_local_file(source / f, "/src/apex/assets/" + f)


@app.function(image=image, volumes={"/work": volume}, gpu=None, cpu=12, memory=65536,
              timeout=2600, retries=0, scaledown_window=2, max_containers=1, allow_pickle=False)
def convert():
    import json
    import os
    from pathlib import Path
    import shutil
    import subprocess
    import tempfile
    import time
    import traceback

    started = time.monotonic()
    job = Path("/work/jobs") / run_name
    job.mkdir(parents=True, exist_ok=False)
    archive = Path("/work/model/track/geometry")
    output = Path("/work/replay/r01/track")
    result = job / "result.json"
    run_log = job / "runner.log"
    record = dict(name=run_name, task="track-usd", ok=False, device="cpu", volume=store,
                  receipt=str(result.relative_to("/work")), archive=str(archive),
                  output=str(output), entry=str(output/"Sakhir.usda"))
    runner_env = dict(os.environ, TRACK_WORK="/work/model/track", TRACK_OUT=str(output),
                      BRIDGE_TEXTURE_ROOT="/src/apex/assets", PXR_WORK_THREAD_LIMIT="8",
                      PYTHONUNBUFFERED="1")

    def checkpoint(phase):
        record.update(phase=phase, seconds=round(time.monotonic()-started, 3))
        result.write_text(json.dumps(record, indent=2))
        volume.commit()
        print(phase, record["seconds"], flush=True)

    def run(file, *args):
        command = ["/env/usd/bin/python", "-B", "replay/r01/track/" + file, *map(str, args)]
        with run_log.open("a") as log:
            proc = subprocess.Popen(
                command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, cwd="/src",
                text=True, errors="replace", env=runner_env)
            for line in proc.stdout:
                log.write(line)
                log.flush()
                if file != "smoke.py" or "smoke" in line or not line.startswith("USD "):
                    print(line.rstrip()[:1500], flush=True)
            record["code"] = proc.wait()
        if record["code"]:
            raise RuntimeError(f"{file} {args[:1]} failed, exit {record['code']}")

    try:
        if output.exists():
            raise FileExistsError(f"Refusing to replace {output}")
        previous = json.loads(Path("/work/jobs/trackcapture01/result.json").read_text())
        if not previous["ok"] or previous["archive"] != str(archive):
            raise ValueError("Incomplete source capture")
        pins = Path("/env/usd/versions.txt").read_text().strip().splitlines()
        if not {"numpy==2.2.6", "pillow==11.3.0", "scipy==1.15.3", "usd-core==25.11"}.issubset(pins):
            raise RuntimeError(f"Unexpected USD authoring environment: {pins}")
        record["packages"] = pins
        checkpoint("preflight")
        run("smoke.py")
        checkpoint("fixture-passed")
        # USDC crate output is first assembled on this worker's own scratch.
        # Only the final folder is committed, then reopened from the volume.
        with tempfile.TemporaryDirectory(prefix="sakhir-") as scratch:
            stage = Path(scratch) / "track"
            run("author.py", "build", "--archive", archive, "--output", stage)
            manifest = json.loads((stage/"manifest.json").read_text())
            totals = manifest["totals"]
            record["totals"] = totals
            if any(totals[k] != previous[j] for k, j in [
                    ("triangles", "triangles"), ("instances", "instances"), ("lights", "emitters")]):
                raise ValueError("Changed source counts")
            output.parent.mkdir(exist_ok=True, parents=True)
            shutil.copytree(stage, output)
            record["output_bytes"] = sum(p.stat().st_size for p in stage.rglob("*") if p.is_file())
            checkpoint("authored")
        run("author.py", "verify", "--output", output)
        report = json.loads((output/"verify.json").read_text())
        lights = report["floods"]
        if (not report["ok"] or (lights["masts"], lights["roof_arms"], lights["heads"],
                lights["road_stations"]) != (62, 18, 1075, 265)):
            raise ValueError("Incomplete reopened survey")
        record.update(ok=True, floods=lights, water_atlas=report["atlas"])
    except Exception:
        record["error"] = traceback.format_exc()[-1400:]
        print(record["error"], flush=True)
    checkpoint("verified" if record["ok"] else "failed")
    record["assets"] = {"receipt.json": result.read_bytes()}
    for file in ("manifest.json", "verify.json"):
        item = output / file
        if item.is_file() and item.stat().st_size <= 60_000:
            record["assets"][file] = item.read_bytes()
    if run_log.is_file():
        with run_log.open("rb") as log:
            log.seek(max(0, run_log.stat().st_size - 30000))
            record["assets"]["runner.log"] = log.read()
    return record


@app.local_entrypoint()
def main():
    flag = here / "records" / (run_name + ".call")
    flag.parent.mkdir(parents=True, exist_ok=True)
    with flag.open("x") as f:
        call = convert.spawn()
        f.write(call.object_id)
    print("Submitted", run_name, call.object_id, flush=True)
