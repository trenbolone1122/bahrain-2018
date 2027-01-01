"""One isolated, CPU-only dry incident author. No simulation or rendering.

After managed-compute preflight and authorization, from the project root:
    modal run --detach replay/r01/incidents/job.py
    modal run setup/receive.py --call-id ID --timeout 480
The second command waits for this exact call. It does not submit a new job.
"""
from pathlib import Path

import os
import modal

NAME = "incidents01"
STORE = "bahrain-ovrtx-work"
# Modal imports this launcher as /root/job.py on the worker, not from a
# nested checkout. Its mounted author.py, by contrast, is under /src.
FILE = Path(__file__).resolve()
ROOT = FILE.parent.parent.parent.parent if len(FILE.parents) > 3 else Path("/src")
app = modal.App("job-bahrain-incidents-cpu")
volume = modal.Volume.from_name(STORE)

# Reuse the team's standalone USD image. No vendor SDK, RTX profile, GPU
# attachment, renderer, assets, credentials or local recordings are needed.
image = (modal.Image.from_registry(os.environ["BH_RUN_IMAGE"],
         setup_dockerfile_commands=["ENTRYPOINT []","CMD []"])
         .env({"BH_RUN_IMAGE":os.environ["BH_RUN_IMAGE"]}).env({"NVIDIA_DRIVER_CAPABILITIES":"all","NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED":"1",
               "BH_ENVS":"/env","BH_PYTHON":"/usr/bin/python3.12","PYTHONDONTWRITEBYTECODE":"1",
               "BH_PROFILE":"usd","BH_ACCEL":"cpu","BH_NVIDIA_AUTHORIZED":"0",
               "OMP_NUM_THREADS":"4","OPENBLAS_NUM_THREADS":"1","WHEEL_Z":"-.14","APEX_FULL_TRACK":"1"}))
for pin in ("install.sh","roots.txt","usd.txt"):
    pins = ROOT/"setup" if len(FILE.parents) > 3 else Path("/pins")
    image = image.add_local_file(pins/pin, "/pins/"+pin, copy=True)
image = image.run_commands("bash /pins/install.sh usd")
for name in ("scene.h","optix_api.h","bh_camera.h","bh_track.h","bh_motion.h","bh_motion.cpp",
             "bh_sparks.h","bh_sparks.cpp","bh_smoke.cpp"):
    image = image.add_local_file(ROOT/"apex"/name, "/src/apex/"+name)
for name in ("capture.h","capture.cpp","cloud.cpp","author.py"):
    image = image.add_local_file(ROOT/"replay/r01/incidents"/name, "/src/replay/r01/incidents/"+name)
for name in ("setup/targets/cameras.csv","setup/warpfx/mesh.py"):
    image = image.add_local_file(ROOT/name, "/src/"+name)


@app.function(image=image,volumes={"/work":volume},gpu=None,cpu=6,memory=16384,
              timeout=1200,scaledown_window=2,max_containers=1,retries=0,allow_pickle=False)
def build():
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
    work = Path("/work")
    job = work/"jobs"/NAME
    job.mkdir(parents=True,exist_ok=False)
    result = job/"result.json"
    source = work/"jobs/physfit02/race.npz"
    dst = work/"replay/r01/incidents"
    names = ["incidents.usdc","incidents.smoke.png","incidents.json"]
    rec = dict(name=NAME, task="dry-incident-authoring", ok=False, volume=STORE,
               receipt=str(result.relative_to(work)), layer=str(dst/names[0]), accelerator="cpu")

    def check(condition, reason):
        if not condition:
            raise RuntimeError(reason)

    def checkpoint(phase):
        rec.update(phase=phase, seconds=round(time.monotonic()-start,3))
        result.write_text(json.dumps(rec,indent=2,allow_nan=False)+"\n")
        volume.commit()
        print("CHECKPOINT",phase,rec["seconds"],flush=True)

    def run(layer, *args):
        cmd = ["/env/usd/bin/python","-B","-u","replay/r01/incidents/author.py",
               "--out",str(layer),*map(str,args)]
        op = subprocess.run(cmd,cwd="/src",env=dict(os.environ,PXR_WORK_THREAD_LIMIT="6"),
                            stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True,errors="replace")
        with (job/"runner.log").open("a") as log:
            log.write(op.stdout)
        print(op.stdout[-1200:],flush=True)
        check(op.returncode == 0,"Incident author failed: "+op.stdout[-700:])
        data = json.loads(layer.with_suffix(".json").read_text())
        check(data["status"] == "PASS" and data["usd"] == [0,25,11],
              "Wrong runtime or failed USD checks")
        return data

    try:
        check(os.environ.get("BH_ACCEL") == "cpu" and os.environ.get("BH_PROFILE") == "usd",
              "Expected a standalone CPU worker")
        check(json.loads((source.parent/"result.json").read_text())["ok"],"Missing physfit02")
        digest = hashlib.sha256(source.read_bytes()).hexdigest()
        check(digest == "b042619bc462776bc6583934c7edb4cd128731f8b7f0f931b94bed2a543475ab",
              "Authoritative PhysX cache changed")
        check(not any((dst/n).exists() for n in names),"Refusing to replace incident assets")
        rec.update(physics_sha256=digest, compiler=subprocess.check_output(
            ["g++","--version"],text=True).splitlines()[0])
        checkpoint("inputs-verified")
        with tempfile.TemporaryDirectory(prefix="incidents-") as temp:
            tmp = Path(temp)
            options = ["--physics",source,"--with-traffic"]
            probe = run(tmp/"probe.usdc",*options,"--probe")
            check(probe["probe"] and probe["race_sha256"] == digest,"Invalid representative probe")
            shutil.copyfile(tmp/"probe.json",job/"probe.json")
            rec["probe_counts"] = probe["counts"]
            checkpoint("representative-exposures-verified")
            report = run(tmp/names[0],*options)
            check(not report["probe"] and report["race_sha256"] == digest and
                  all(report["counts"][k] == v for k,v in probe["counts"].items()),
                  "Representative sample not reproduced in full layer")
            check(report["smoke"]["puffs"] == 130 and report["smoke"]["last_key"] < 719.5
                  and not report["counts"]["720"] and not report["counts"]["305"]
                  and not report["counts"]["306"], "Activity leaked across cuts")
            dst.mkdir(exist_ok=True,parents=True)
            for n in (names[1],names[2],names[0]):
                with (tmp/n).open("rb") as src, (dst/n).open("xb") as target:
                    shutil.copyfileobj(src,target)
            check(run(dst/names[0],"--verify-only") == report, "Volume copy mismatch")
            rec.update(files={n:(dst/n).stat().st_size for n in names},
                       stage_sha256=report["layer_sha256"], meshes=report["mesh_count"],
                       trajectories=report["sparks"]["trajectories"], smoke=report["smoke"],
                       fl_offset_m=report["first_smoke_fl_xy_distance_m"], volume_reopen=True,ok=True)
    except Exception:
        rec["error"] = traceback.format_exc()[-1600:]
        print(rec["error"],flush=True)
    checkpoint("verified" if rec["ok"] else "failed")
    print(json.dumps(rec),flush=True)
    rec["assets"] = {"receipt.json":result.read_bytes()}
    for path in [job/"probe.json",dst/"incidents.json"]:
        if path.is_file() and path.stat().st_size < 64000:
            rec["assets"][path.name] = path.read_bytes()
    return rec


@app.local_entrypoint()
def main():
    call = build.spawn()
    print("Submitted",NAME,call.object_id,flush=True)
