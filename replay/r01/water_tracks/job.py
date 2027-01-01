"""Single authorized filmwake02 launch, from project root:

BH_NVIDIA_AUTHORIZED=1 BH_PROFILE=fx BH_ACCEL=rtx \
  modal run --detach replay/r01/water_tracks/job.py
BH_RETURNS=replay/r01/water_tracks/records \
  modal run setup/receive.py --call-id <call> --timeout 600

Only the second command is a wait; never resubmit for status.
"""
import os
from pathlib import Path
import modal

HERE=Path(__file__).resolve().parent
# Modal also imports this launcher as /root/job.py. Path.parent is stable
# at the root; indexing into a shallow path's .parents is not.
ROOT=HERE.parent.parent.parent
REL="replay/r01/water_tracks"
NAME="filmwake02"
STORE="bahrain-ovrtx-work"
app=modal.App("job-bahrain-filmwake02")
volume=modal.Volume.from_name(STORE)

if (os.getenv("BH_NVIDIA_AUTHORIZED")!="1" or os.getenv("BH_PROFILE")!="fx"
        or os.getenv("BH_ACCEL")!="rtx"):
    raise RuntimeError("Authorized Bahrain fx / rtx environment required")

# Intentionally identical pinned fx environment to the reference Warp job.
image = (modal.Image.from_registry(
    os.environ["BH_RUN_IMAGE"],
    setup_dockerfile_commands=["ENTRYPOINT []", "CMD []"])
    .env({"BH_RUN_IMAGE":os.environ["BH_RUN_IMAGE"]}).env({"NVIDIA_DRIVER_CAPABILITIES": "all", "NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED": "1",
          "BH_ENVS": "/env", "BH_PYTHON": "/usr/bin/python3.12", "PYTHONDONTWRITEBYTECODE": "1",
          "BH_PROFILE": "fx", "BH_ACCEL": "rtx", "BH_NVIDIA_AUTHORIZED": "1",
          "OMP_NUM_THREADS": "4", "OPENBLAS_NUM_THREADS": "1", "WHEEL_Z": "-.14",
          "APEX_FULL_TRACK": "1"}))
for pin in ("install.sh","roots.txt","usd.txt","sim.txt","joint.txt"):
    image=image.add_local_file(ROOT/"setup"/pin,"/pins/"+pin,copy=True)
image=image.run_commands("bash /pins/install.sh usd sim joint")
for name in ("common.py","chart.cpp","hubs.py","kernels.py","solve.py","author.py"):
    image=image.add_local_file(HERE/name,"/src/"+REL+"/"+name)
for name in ("apex/scene.h","apex/scene.cpp","apex/bh_motion.cpp","apex/bh_motion.h",
             "apex/bh_track.h","apex/bh_camera.h","apex/optix_api.h","apex/wheels.cpp",
             "apex/bh_tyre.h","cars/parts.h","setup/bridge/bridge.h",
             "replay/r01/traffic/Makefile","replay/r01/traffic/pose.cpp","replay/r01/traffic/source.py",
             "setup/targets/road.npz","setup/targets/cameras.csv","replay/r01/track/water.py"):
    image=image.add_local_file(ROOT/name,"/src/"+name)


@app.function(image=image, volumes={"/work":volume}, gpu="RTX-PRO-6000", cpu=6, memory=32768,
              timeout=1800, retries=0, scaledown_window=2, max_containers=1, allow_pickle=False)
def film():
    import hashlib
    import json
    import os
    from pathlib import Path
    import shutil
    import subprocess
    import tempfile
    import time
    import traceback

    start=time.monotonic()
    jobs=Path("/work/jobs")
    job=jobs/NAME
    job.mkdir(parents=True,exist_ok=False)
    fx=job/"fx"
    fx.mkdir()
    source=jobs/"physfit02/race.npz"
    field=Path("/work/replay/r01/traffic/traffic.npz")
    scripts=Path("/src")/REL
    receipt=job/"result.json"
    logfile=job/"runner.log"
    rec=dict(name=NAME,volume=STORE,receipt=str(receipt),source=str(source),field=str(field),
             layer=str(fx/"WaterTracks.usdc"),cache=str(fx/"displacement.npz"),
             root="/World/WaterTracks",ok=False,phase="starting",timings={},
             gpus=1,cpu=6,memory_mib=32768,timeout_s=1800,retries=0)
    env=dict(os.environ,PYTHONUNBUFFERED="1",PXR_WORK_THREAD_LIMIT="6",PYTHONPATH="/src")
    usd=["/env/usd/bin/python","-B","-u"]
    sim=["/env/sim/bin/python","-B","-u"]

    def check(ok,msg):
        if not ok:
            raise RuntimeError(msg)

    def read(file):
        return json.loads(file.read_text())

    def checkpoint(phase):
        rec.update(phase=phase,seconds=round(time.monotonic()-start,3))
        receipt.write_text(json.dumps(rec,indent=2,allow_nan=False)+"\n")
        volume.commit()
        print("CHECKPOINT",phase,rec["seconds"],flush=True)

    def run(label,*args):
        now=time.monotonic()
        print("START",label,flush=True)
        with logfile.open("a") as log:
            log.write("START "+label+"\n")
            child=subprocess.Popen(list(map(str,args)),env=env,cwd="/src",stdout=subprocess.PIPE,
                                   stderr=subprocess.STDOUT,text=True,errors="replace")
            for line in child.stdout:
                print(line.rstrip()[:1000],flush=True)
                log.write(line)
                log.flush()
            rec["exit_code"]=child.wait()
        rec["timings"][label]=round(time.monotonic()-now,3)
        check(rec["exit_code"]==0,label+" failed: "+str(rec["exit_code"]))

    try:
        gpu=subprocess.check_output(
            ["nvidia-smi","--query-gpu=name,driver_version,memory.total","--format=csv,noheader"],
            text=True).strip()
        rec.update(gpu=gpu)
        check(len(gpu.splitlines())==1 and "RTX PRO 6000" in gpu,"Unexpected hardware: "+gpu)
        for prior in ("physfit02","wheelcheck01","warpphys03"):
            check(read(jobs/prior/"result.json")["ok"],"Failed prerequisite: "+prior)
        ref=read(jobs/"wheelcheck01/fx/contacts.json")
        check(ref["status"]=="PASS" and ref["is_cuda"] and ref["ray_count"]==ref["ray_hits"]==130512,
              "Primary wheel reference failed")
        smoke=read(jobs/"warpphys03/return/warp.json")
        check(smoke["status"]=="PASS" and smoke["cuda"]["is_cuda"] and
              smoke["cuda"]["hit_count"]==375,"Existing Warp gate failed")
        tr=read(field.parent/"result.json")
        check(tr["ok"] and tr["verified"]["ok"] and tr["verified"]["frames"]==1094 and
              tr["verified"]["traffic_cache_sha256"]==hashlib.sha256(field.read_bytes()).hexdigest(),
              "Traffic prerequisite failed")
        check("usd-core==25.11" in Path("/env/usd/versions.txt").read_text() and
              "warp-lang==1.19.0" in Path("/env/sim/versions.txt").read_text(),"Toolchain changed")
        checkpoint("preflight-ok")
        with tempfile.TemporaryDirectory(prefix="bh-film-") as temp:
            wd=Path(temp)
            run("chart","g++","-std=c++17","-O2","-ffp-contract=off","-Iapex",
                scripts/"chart.cpp","-o",wd/"chart")
            run("pose","make","-j6","-f","replay/r01/traffic/Makefile","OUT="+str(wd/"motion"),"pose")
            run("fixture",*usd,scripts/"author.py","fixture",wd)
            run("hubs",*usd,scripts/"hubs.py","--race",source,"--field",field,
                "--pose",wd/"motion/pose","--out",wd/"hubs.npz")
            run("cuda",*sim,scripts/"solve.py","run",wd)
            test=read(wd/"cuda.json")
            check(test["ok"] and test["device"]=="cuda:0" and test["is_cuda"] and
                  test["repeat_bitwise_totals"],"Failed live accelerator fixture")
            rec["sample"]=test
            for filename in ("displacement.npz","cuda.json"):
                shutil.copyfile(wd/filename,fx/filename)
            run("ledger-reopen",*usd,scripts/"solve.py","verify",fx)
            verified=read(fx/"displacement-verified.json")
            check(verified["ok"] and verified["sha256"]==hashlib.sha256(
                  (wd/"displacement.npz").read_bytes()).hexdigest(),"Ledger copy mismatch")
            rec.update(cache_sha256=verified["sha256"],primary=verified["primary"],
                       traffic=verified["traffic"])
            checkpoint("displacement-verified")
            print("DISPLACEMENT READY",rec["cache_sha256"],rec["primary"],rec["traffic"],flush=True)
            run("usdc",*usd,scripts/"author.py","build",wd)
            for filename in ("WaterTracks.usdc","WaterTracks.json"):
                shutil.copyfile(wd/filename,fx/filename)
            checkpoint("stage-copied")
            run("volume-reopen",*usd,scripts/"author.py","verify",fx)
            proof=read(fx/"reopen.json")
            check(proof["ok"] and proof["root"]==rec["root"] and proof["frames"]==1094 and
                  proof["time_keys"]>=1096,"Incomplete volume stage")
            rec.update(verified=proof,files={p.name:p.stat().st_size for p in fx.iterdir() if p.is_file()},
                       ok=True)
    except Exception:
        rec["error"]=traceback.format_exc()[-2200:]
        rec["failed_after"]=rec["phase"]
        if logfile.exists():
            with logfile.open("rb") as f:
                f.seek(max(0,logfile.stat().st_size-2400))
                rec["tail"]=f.read().decode(errors="replace")
        print(rec["error"],flush=True)
    checkpoint("verified" if rec["ok"] else "failed")
    rec["assets"]={"receipt.json":receipt.read_bytes()}
    for name in ("cuda.json","displacement-verified.json","WaterTracks.json","reopen.json"):
        file=fx/name
        if file.is_file() and file.stat().st_size<100000:
            rec["assets"][name]=file.read_bytes()
    return rec


@app.local_entrypoint()
def main():
    with (HERE/(NAME+".call")).open("x") as flag:
        call=film.spawn()
        flag.write(call.object_id+"\n")
    print("Submitted",NAME,call.object_id,flush=True)
