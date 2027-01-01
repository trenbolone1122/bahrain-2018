"""One managed CPU-only physical display conversion and committed-volume reopen."""
from pathlib import Path

import os
import modal


HERE = Path(__file__).resolve().parent
# Modal imports the entry module again at /root/job.py on the worker.
# There is no third ancestor there. Native scripts are mounted under /src.
ROOT = HERE.parent.parent.parent if HERE.name=="display" else Path("/src")
REL = "replay/r01/display"
TASK = "ads02"
STORE = "bahrain-ovrtx-work"
app = modal.App("job-bahrain-ads")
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
image = image.add_local_dir(ROOT/"apex","/src/apex",
                            ignore=["assets/**","sound/**","build/**","**/__pycache__/**"])
for rel in ("setup/bridge/bridge.h", "setup/bridge/bridge.py", "setup/targets/cameras.csv",
            REL+"/capture.cpp", REL+"/author.py"):
    image = image.add_local_file(ROOT/rel, "/src/"+rel)


@app.function(image=image, volumes={"/work":volume}, gpu=None, cpu=6, memory=16384,
              timeout=1200, scaledown_window=2, retries=0, max_containers=1, allow_pickle=False)
def convert():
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
    dest = work/REL
    # ads01 stopped during module import, before the function could run.
    # Never start conversion or touch the Volume if it wrote anything.
    for path in (work/"jobs/ads01",dest):
        if os.path.lexists(path):
            raise FileExistsError(f"Previous output exists: {path}")
    job.mkdir(parents=True,exist_ok=False)
    source = dest.parent/"track/look01/SakhirPilot.usda"
    receipt = job/"result.json"
    runner = job/"runner.log"
    record = dict(name=TASK,task="display",ok=False,volume=STORE,device="cpu",cpu=6,
                  memory_mib=16384,timeout_s=1200,receipt=str(receipt.relative_to(work)),
                  source=str(source),entry=str(dest/"SakhirDisplay.usda"),prior_outputs_absent=True)

    def checkpoint(phase):
        record.update(phase=phase,seconds=round(time.monotonic()-start,3))
        receipt.write_text(json.dumps(record,indent=2,allow_nan=False)+"\n")
        volume.commit()
        print(phase,record["seconds"],flush=True)

    def run(*args):
        cmd = ["/env/usd/bin/python","-B","-u",REL+"/author.py",*map(str,args)]
        result = subprocess.run(cmd,cwd="/src",env=dict(os.environ,PXR_WORK_THREAD_LIMIT="6"),
                                stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                                text=True,errors="replace")
        with runner.open("a") as log:
            log.write(result.stdout)
        record["code"] = result.returncode
        if record["code"]:
            raise RuntimeError(f"Display {args[:1]} exit {record['code']}: {result.stdout[-1400:]}")
        result = json.loads(result.stdout.splitlines()[-1])
        if (not result["ok"] or result["checks"] != 13128 or result["weather"] != ["dry","wet"]
                or not result["frozen_geometry_uv_normal_emission_match"]
                or result["states"] != {"Pit":3,"Edition":35}):
            raise ValueError("Incomplete sequence or source mismatch")
        return result

    try:
        if dest.exists():
            raise FileExistsError(f"Will not replace {dest}")
        if (os.environ.get("BH_ACCEL")!="cpu" or os.environ.get("BH_NVIDIA_AUTHORIZED")!="0"
                or Path("/dev/nvidia0").exists()):
            raise RuntimeError("Expected an isolated CPU worker")
        prior = json.loads((work/"jobs/paritystage01/result.json").read_text())
        look = json.loads((source.parent/"look.json").read_text())
        if (not prior["ok"] or not look["ok"] or look["entry"]!=source.name or not source.is_file()
                or look["materials"]["Display"]!=26 or look["led_scale"]!=1/1024):
            raise RuntimeError("Missing or changed source look01")
        pins = Path("/env/usd/versions.txt").read_text().splitlines()
        if not {"numpy==2.2.6","pillow==11.3.0","scipy==1.15.3","usd-core==25.11"}.issubset(pins):
            raise RuntimeError("Unexpected OpenUSD authoring environment")
        record["packages"] = pins
        clock = hashlib.sha256(Path("/src/setup/targets/cameras.csv").read_bytes()).hexdigest()
        if clock!="d2182a3644f3bf4a2f771862029b920d8a8169f3bcd29a05bc0c03d590b46c71":
            raise RuntimeError("Changed live camera CSV")
        record["camera_csv_sha256"] = clock
        record["compiler"] = subprocess.check_output(["g++","--version"],text=True).splitlines()[0]
        checkpoint("preflight")
        # Local worker scratch only. Exercise the original C++ and USD path on
        # a tiny static track shell before referencing any production asset.
        run("--fixtures")
        checkpoint("fixture-passed")
        dest.mkdir(parents=True,exist_ok=False)
        first = run("--track",source,"--out",dest)
        record["files"] = {p.name:dict(bytes=p.stat().st_size,
                                     sha256=hashlib.sha256(p.read_bytes()).hexdigest())
                           for p in sorted(dest.iterdir()) if p.is_file()}
        checkpoint("committed")
        report = run("--verify-only","--out",dest)
        if first != report or first != json.loads((dest/"verify.json").read_text()):
            raise RuntimeError("Reopened stage differs from committed build")
        record.update(ok=True,checks=report["checks"],frames=report["frames"],states=report["states"])
    except Exception:
        record["error"] = traceback.format_exc()[-1900:]
        print(record["error"],flush=True)
    checkpoint("verified" if record["ok"] else "failed")
    record["assets"] = {"receipt.json":receipt.read_bytes()}
    for file in (runner,dest/"display.json",dest/"verify.json"):
        if file.is_file() and file.stat().st_size<=60000:
            record["assets"][file.name] = file.read_bytes()
    return record


@app.local_entrypoint()
def main():
    flag = ROOT/"setup/records"/(TASK+".call")
    flag.parent.mkdir(parents=True,exist_ok=True)
    with flag.open("x") as f:
        call = convert.spawn()
        f.write(call.object_id)
    print("Submitted",TASK,call.object_id,flush=True)
