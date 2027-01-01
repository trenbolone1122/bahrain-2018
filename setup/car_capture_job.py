"""One approved CPU-only geometry capture, with a portable receipt."""
from pathlib import Path
import os
import modal

here = Path(__file__).resolve().parent
root = here.parent
run_name = "carmodel01"
store = "bahrain-ovrtx-work"
app = modal.App("job-bahrain-car-models")
volume = modal.Volume.from_name(store)
image = (
    modal.Image.from_registry(
        os.environ["BH_RUN_IMAGE"],
        setup_dockerfile_commands=["ENTRYPOINT []", "CMD []"],
    ).env({"BH_RUN_IMAGE":os.environ["BH_RUN_IMAGE"]}).env({
        "BH_ENVS": "/env", "BH_PYTHON": "/usr/bin/python3.12",
        "BH_PROFILE": "usd", "BH_ACCEL": "cpu",
        "PYTHONDONTWRITEBYTECODE": "1", "OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1",
        "PYTHON": "/env/usd/bin/python", "CARS_JOBS": "8", "PXR_WORK_THREAD_LIMIT": "8",
    })
)
for name in ("install.sh", "roots.txt", "usd.txt"):
    image = image.add_local_file(here/name, "/pins/"+name, copy=True)
image = image.run_commands("bash /pins/install.sh usd")
image = image.add_local_dir(root / "apex", "/src/apex",
                            ignore=["build/**","assets/**","sound/**","**/__pycache__/**"])
for item in ("setup/bridge/bridge.h","setup/bridge/bridge.py","art/gloves.png"):
    image = image.add_local_file(root/item, "/src/"+item)
for path in sorted((root / "cars").rglob("*")):
    if (path.is_file() and not any(p.startswith(".") for p in path.relative_to(root).parts)
            and (path.name == "Makefile" or path.suffix in (".cpp",".h",".sh",".py",".json",".md"))):
        image = image.add_local_file(path, "/src/"+path.relative_to(root).as_posix())


@app.function(image=image, volumes={"/work": volume}, gpu=None, cpu=8, memory=32768,
              timeout=2400, scaledown_window=2, retries=0, max_containers=1, allow_pickle=False)
def capture():
    import json
    import os
    from pathlib import Path
    import shutil
    import subprocess
    import time
    import traceback

    started = time.monotonic()
    job = Path("/work/jobs") / run_name
    job.mkdir(exist_ok=False, parents=True)
    source = Path("/tmp/bahrain-2018")
    target = Path("/work/model/cars")
    result = job / "result.json"
    runner = job / "runner.log"
    record = dict(name=run_name, task="car-models", volume=store,
                  receipt=str(result.relative_to("/work")), device="cpu", ok=False,
                  archive=str(target), models={})

    def flush():
        record["seconds"] = round(time.monotonic()-started, 3)
        result.write_text(json.dumps(record, indent=2)+"\n")
        volume.commit()

    def run(args, log):
        process = subprocess.Popen(args, cwd=source, stdout=subprocess.PIPE,
                                   stderr=subprocess.STDOUT, text=True, errors="replace")
        for line in process.stdout:
            log.write(line)
            log.flush()
            print(line.rstrip()[:720], flush=True)
        if process.wait():
            raise RuntimeError(f"Exit {process.returncode}: {args}")

    try:
        ids = ("W09_44", "MCL33_14", "VJM11_31", "RS18_27")
        if any((target/i).exists() for i in ids):
            raise FileExistsError("Refusing to replace an existing car folder")
        record["compiler"] = subprocess.check_output(["g++","--version"],text=True).splitlines()[0]
        record["python"] = Path("/env/usd/versions.txt").read_text().strip().splitlines()
        record["logical_cpus_visible"] = len(os.sched_getaffinity(0))
        print("CPU-only conversion", record["compiler"],record["python"], flush=True)
        shutil.copytree("/src", source)
        target.mkdir(parents=True, exist_ok=True)
        for path in (source / "cars").iterdir():
            if path.is_file() and not (target / path.name).exists():
                shutil.copyfile(path, target/path.name)
        flush()
        with runner.open("w") as log:
            for asset in ids:
                # First entry is the representative run: verify every binding
                # and stream from disk before proceeding to the next entry.
                run(["bash", "cars/build.sh", "--model-only", asset],log)
                origin = source / "cars" / asset
                shutil.copytree(origin, target / asset)
                run([os.environ["PYTHON"], "-u", "cars/model_check.py", str(target/asset)], log)
                report = json.loads((target / asset / "layers-check.json").read_text())
                report["path"] = str(target / asset)
                report["seconds_elapsed"] = round(time.monotonic()-started,3)
                record["models"][asset] = report
                flush()
        record["ok"] = len(record["models"]) == 4
    except Exception:
        record["error"] = traceback.format_exc()[-1800:]
        print(record["error"], flush=True)
    flush()
    record["assets"] = {"receipt.json": result.read_bytes()}
    for asset in record["models"]:
        stats = target / asset / "geometry.json"
        if stats.stat().st_size < 64000:
            record["assets"][asset+"-geometry.json"] = stats.read_bytes()
    if runner.exists():
        with runner.open("rb") as f:
            f.seek(max(0,runner.stat().st_size-32000))
            record["assets"]["runner.log"] = f.read()
    return record


@app.local_entrypoint()
def main():
    flag = here / "records" / (run_name + ".call")
    flag.parent.mkdir(parents=True, exist_ok=True)
    with flag.open("x") as f:
        call = capture.spawn()
        f.write(call.object_id)
    print("Submitted",run_name,call.object_id,flush=True)
