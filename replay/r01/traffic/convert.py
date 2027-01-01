"""One detached CPU conversion and committed-volume reopen. No GPU imports."""
from pathlib import Path
import os
import modal

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent.parent
NAME = "traffic01"
STORE = "bahrain-ovrtx-work"
REL = "replay/r01/traffic"
app = modal.App("job-bahrain-traffic")
volume = modal.Volume.from_name(STORE)
image = modal.Image.from_registry(
    os.environ["BH_RUN_IMAGE"],
    setup_dockerfile_commands=["ENTRYPOINT []", "CMD []"],
).env({"BH_RUN_IMAGE":os.environ["BH_RUN_IMAGE"]}).env({
    "BH_ENVS": "/env", "BH_PYTHON": "/usr/bin/python3.12",
    "BH_PROFILE": "usd", "BH_ACCEL": "cpu",
    "PYTHONDONTWRITEBYTECODE": "1", "OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1",
    "PYTHON": "/env/usd/bin/python", "CARS_JOBS": "8", "PXR_WORK_THREAD_LIMIT": "8",
})
for f in ("install.sh","roots.txt","usd.txt"):
    image = image.add_local_file(ROOT/"setup"/f, "/pins/"+f, copy=True)
image = image.run_commands("bash /pins/install.sh usd")
image = image.add_local_dir(ROOT/"apex", "/src/apex",
                            ignore=["build/**","assets/**","sound/**","**/__pycache__/**"])
for rel in ("setup/bridge/bridge.h","setup/bridge/bridge.py",
            "setup/targets/cameras.csv","setup/targets/camera_layer.py",
            "setup/newton_link/__init__.py","setup/newton_link/api.py","setup/newton_link/geometry.py",
            "cars/build.py","cars/rig.py","cars/spec.py","cars/model_check.py",
            "cars/model.cpp","cars/parts.h","cars/corners.cpp","cars/paint.cpp",
            "replay/r01/compose.py"):
    image = image.add_local_file(ROOT/rel,"/src/"+rel)
for f in ("Makefile","emit.cpp","pose.cpp","source.py","author.py"):
    image = image.add_local_file(HERE/f,"/src/"+REL+"/"+f)


@app.function(image=image, volumes={"/work":volume}, gpu=None, cpu=8, memory=32768,
              timeout=1500, retries=0, scaledown_window=2, max_containers=1, allow_pickle=False)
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

    start = time.monotonic()
    dest = Path("/work")/REL
    physics = Path("/work/jobs/physfit02/race.npz")
    expected = "b042619bc462776bc6583934c7edb4cd128731f8b7f0f931b94bed2a543475ab"
    dest.mkdir(exist_ok=False,parents=True)
    result = dest/"result.json"
    record = dict(name=NAME, volume=STORE, entry=str(dest/"Traffic.usda"), ok=False,
                  receipt=str(result), device="cpu", cpu=8, memory_mib=32768, timeout_s=1500)

    def checkpoint(phase):
        record.update(phase=phase,seconds=round(time.monotonic()-start,3))
        result.write_text(json.dumps(record,indent=2,allow_nan=False)+"\n")
        volume.commit()
        print(phase,record["seconds"],flush=True)

    def run(command, source):
        from collections import deque
        tail = deque(maxlen=9)
        proc = subprocess.Popen(command,cwd=source,text=True,stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT,errors="replace")
        for line in proc.stdout:
            line = line.rstrip()
            tail.append(line[:480])
            if not line.startswith("#"):
                print(line[:700],flush=True)
        if proc.wait():
            raise RuntimeError(f"Exit {proc.returncode}: {command[:3]}\n"+"\n".join(tail))

    try:
        record["packages"] = Path("/env/usd/versions.txt").read_text().splitlines()
        if not {"numpy==2.2.6","usd-core==25.11","scipy==1.15.3"}.issubset(record["packages"]):
            raise RuntimeError("Changed authoring environment")
        if os.getenv("BH_ACCEL")!="cpu" or Path("/dev/nvidia0").exists():
            raise RuntimeError("Not an isolated CPU conversion")
        if hashlib.sha256(physics.read_bytes()).hexdigest()!=expected:
            raise RuntimeError("Wrong clock input, expected unchanged physfit02")
        record["compiler"] = subprocess.check_output(["g++","--version"],text=True).splitlines()[0]
        checkpoint("preflight")
        with tempfile.TemporaryDirectory(prefix="bh-traffic-") as tmp:
            source = Path(tmp)/"bahrain-2018"
            assembled = Path(tmp)/"traffic"
            shutil.copytree("/src",source)
            run(["make","-j8","-f",REL+"/Makefile"],source)
            checkpoint("compiled")
            cmd = ["/env/usd/bin/python","-B","-u",REL+"/author.py"]
            run([*cmd,"build","--physics",physics,"--out",assembled],source)
            if set(p.name for p in dest.iterdir())!={"result.json"}:
                raise FileExistsError("Refusing to merge traffic with another build")
            shutil.copytree(assembled,dest,dirs_exist_ok=True)
            checkpoint("committed")
            # Fresh process. Only the committed field and the unchanged
            # clock input are read back; no composed stage survives build.
            run([*cmd,"verify","--physics",physics,"--out",dest],source)
        measured = json.loads((dest/"verify.json").read_text())
        if (not measured["ok"] or len(measured["numbers"])!=10 or
                measured["physics_sha256"]!=expected):
            raise RuntimeError("Incomplete traffic reopen")
        record.update(ok=True,verified=measured)
    except Exception:
        record["error"] = traceback.format_exc()[-2600:]
        print(record["error"],flush=True)
    checkpoint("verified" if record["ok"] else "failed")
    return record


@app.local_entrypoint()
def main():
    with (HERE/(NAME+".call")).open("x") as flag:
        call = convert.spawn()
        flag.write(call.object_id+"\n")
    print("Submitted",NAME,call.object_id,flush=True)
