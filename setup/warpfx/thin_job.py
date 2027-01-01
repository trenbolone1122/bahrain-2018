"""One CPU-only USDC conversion. No solver, GPU, renderer, or publication.

After managed-compute approval and preflight, submit exactly once:
  modal run --detach setup/warpfx/thin_job.py
Collect the two small JSON reports using the recorded call ID:
  modal run setup/receive.py --call-id <id> --timeout 480
"""

from pathlib import Path

import os
import modal


HERE = Path(__file__).resolve().parent
SETUP = HERE.parent
NAME = "warpthin01"
STORE = "bahrain-ovrtx-work"
app = modal.App("job-bahrain-warp-thin")
volume = modal.Volume.from_name(STORE)

# The existing USD-only, CPU image. No NVIDIA SDK or simulation profile.
image = (modal.Image.from_registry(
    os.environ["BH_RUN_IMAGE"],
    setup_dockerfile_commands=["ENTRYPOINT []", "CMD []"])
    .env({"BH_RUN_IMAGE":os.environ["BH_RUN_IMAGE"]}).env({"NVIDIA_DRIVER_CAPABILITIES": "all", "NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED": "1",
          "BH_ENVS": "/env", "BH_PYTHON": "/usr/bin/python3.12", "PYTHONDONTWRITEBYTECODE": "1",
          "BH_PROFILE": "usd", "BH_ACCEL": "cpu", "BH_NVIDIA_AUTHORIZED": "0",
          "OMP_NUM_THREADS": "4", "OPENBLAS_NUM_THREADS": "1", "WHEEL_Z": "-.14",
          "APEX_FULL_TRACK": "1"}))
for pin in ("install.sh", "roots.txt", "usd.txt"):
    image = image.add_local_file(SETUP/pin, "/pins/"+pin, copy=True)
image = image.run_commands("bash /pins/install.sh usd")
for script in ("mesh.py", "film.py", "film_qa.py"):
    image = image.add_local_file(HERE/script, "/src/setup/warpfx/"+script)


@app.function(image=image, volumes={"/work": volume}, gpu=None, cpu=6, memory=32768,
              timeout=1200, retries=0, max_containers=1, scaledown_window=2, allow_pickle=False)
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
    jobs = Path("/work/jobs")
    prior = jobs/"warprace01"
    source = prior/"fx/droplets.npz"
    job = jobs/NAME
    job.mkdir(parents=True, exist_ok=False)
    fx = job/"fx"
    fx.mkdir()
    receipt = job/"result.json"
    layer = fx/"spray.usdc"
    report = fx/"spray.film.json"
    rec = dict(name=NAME, task="thin-conversion", profile="usd", device="cpu",
               volume=STORE, ok=False, receipt=str(receipt.relative_to("/work")),
               source=str(source), output=str(fx), layer=str(layer),
               phase="starting", timings={})

    def require(ok, message):
        if not ok:
            raise ValueError(message)

    def sha(path):
        digest = hashlib.sha256()
        with path.open("rb") as stream:
            for block in iter(lambda: stream.read(8*1024*1024), b""):
                digest.update(block)
        return digest.hexdigest()

    def commit(phase):
        rec.update(phase=phase, seconds=round(time.monotonic()-start, 3))
        receipt.write_text(json.dumps(rec, indent=2, allow_nan=False)+"\n")
        volume.commit()
        print(phase, rec["seconds"], flush=True)

    def usd(step, *args):
        now = time.monotonic()
        print("START", step, flush=True)
        proc = subprocess.run(["/env/usd/bin/python", "-B", "-u", *map(str, args)],
                              cwd="/src/setup/warpfx", capture_output=True, text=True,
                              errors="replace", env=dict(os.environ, PXR_WORK_THREAD_LIMIT="6"))
        rec["timings"][step] = round(time.monotonic()-now, 3)
        rec["code"] = proc.returncode
        if proc.returncode:
            raise RuntimeError(f"{step} failed: {proc.stdout[-400:]} {proc.stderr[-1000:]}")
        print(proc.stdout[-1400:], flush=True)
        return proc.stdout

    try:
        require(os.environ["BH_ACCEL"] == "cpu" and os.environ["BH_PROFILE"] == "usd",
                "Expected CPU-only authoring")
        pins = Path("/env/usd/versions.txt").read_text().splitlines()
        require({"numpy==2.2.6", "pillow==11.3.0", "usd-core==25.11"}.issubset(pins),
                "Unexpected OpenUSD profile")
        parent = prior/"result.json"
        expected = "585558327400a837bea1e2d6f4320f68bdccd2d9d0cc4b87d12819f2c38dd838"
        require(sha(parent) == expected, "Authoritative warprace01 receipt changed")
        ref = json.loads(parent.read_text())
        previous = json.loads((prior/"fx/spray.film.json").read_text())
        require(ref["ok"] and ref["volume_reopen"] and ref["phase"] == "verified"
                and ref["files"]["droplets.npz"] == source.stat().st_size == 436355603
                and ref["emitted"] == 694798 and ref["physical_samples"] == 13892879,
                "Unverified physical cache")
        rec.update(source_sha256=sha(source), source_bytes=source.stat().st_size,
                   prior_receipt_sha256=expected, prior_job=ref["name"])
        commit("cache-verified")
        with tempfile.TemporaryDirectory(prefix="warp-thin-") as tmp:
            scratch = Path(tmp)
            usd("fixture", "-c", "import sys; from pathlib import Path; "
                "from film_qa import trial; trial(Path(sys.argv[1]), True)", scratch/"fixture")
            commit("fixture-passed")
            usd("author", "film.py", source, "--out", scratch/layer.name,
                "--grain", "--grains", 4, "--filaments", 2, "--mist-scale", 1,
                "--fan-scale", 1, "--grain-opacity", ".70")
            film = json.loads((scratch/report.name).read_text())
            require(film["status"] == "PASS" and film["reopened"] and film["mode"] == "grain"
                    and film["texture"] is None and not film["emission_lighting"]
                    and film["grain_opacity"] == .70 and film["fps"] == 50
                    and film["frames"] == 1094 and film["time_samples"] == 1096
                    and film["frame_start"] == 0 and film["frame_end"] == 1093
                    and film["cut_guards"] == [305.499999, 305.5]
                    and film["physical_samples"] == ref["physical_samples"]
                    and film["original_physical_emissions"] == ref["emitted"],
                    "Invalid film or changed simulation counts")
            for name, copies, bound in (("Fan", 2, .039), ("Mist", 4, .031)):
                m = film[name]
                require(all(m[k] == previous[name][k] for k in
                            ("sampled_trajectories", "fixed_slots", "max_active"))
                        and m["faces_per_packet"] == copies and m["max_edge_m"] <= bound
                        and m["vertices"] == 3*copies*m["fixed_slots"],
                        "Invalid or altered "+name+" trajectories")
            rec["layer_sha256"] = sha(scratch/layer.name)
            for dest in (layer, report):
                shutil.copyfile(scratch/dest.name, dest)
                require(dest.stat().st_size == (scratch/dest.name).stat().st_size,
                        "Incomplete copy to "+str(dest))
            rec["files"] = {p.name: p.stat().st_size for p in (layer, report)}
            commit("film-copied")
        require(sha(layer) == rec["layer_sha256"] and json.loads(report.read_text()) == film,
                "Volume copy differs from scratch")
        raw = usd("reopen", "-c",
                  "import json,sys; from pathlib import Path; from film_qa import check_grains; "
                  "p=Path(sys.argv[1]); info=json.loads(p.with_suffix('.film.json').read_text()); "
                  "print(json.dumps(check_grains(p,info,[0,305,306,333,526,640,844,1093])))", layer)
        rec.update(readback=json.loads(raw.strip().splitlines()[-1]), volume_reopen=True, ok=True)
    except Exception:
        rec.update(error=traceback.format_exc()[-1800:], failed_after=rec["phase"])
        print(rec["error"], flush=True)
    commit("verified" if rec["ok"] else "failed")
    rec["assets"] = {"receipt.json": receipt.read_bytes()}
    if report.is_file() and report.stat().st_size <= 100_000:
        rec["assets"][report.name] = report.read_bytes()
    return rec


@app.local_entrypoint()
def main():
    flag = SETUP/"records"/(NAME+".call")
    flag.parent.mkdir(parents=True, exist_ok=True)
    with flag.open("x") as stream:
        call = convert.spawn()
        stream.write(call.object_id)
    print("Submitted", NAME, call.object_id, flush=True)
