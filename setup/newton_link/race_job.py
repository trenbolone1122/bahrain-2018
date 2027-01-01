"""Isolated managed RTX PRO 6000 production job for Newton race linkage cache.

Runs a single detached GPU job (`linksrace01`) on volume
`bahrain-ovrtx-work` with `allow_pickle=False` and `timeout=1700`:

1. Representative-corner validation gate (strict tolerances, no relaxed checks):
   - Solves `W09_44 FL` (steered front corner) across strided frames of the
     actual `/work/jobs/physfit02/race.npz` trajectory (covering peak race
     compression and steering).
   - Runs `verify_joints.py` (basic revolute/prismatic/ball, closed 4-bar,
     full `±45 mm / ±0.42 rad` W09 4-corner envelope) on the same GPU.
   - Aborts immediately if either gate fails (zero blind retries).
2. Full 4-car × 4-corner (`16` batched corners × `2719` frames) production
   Newton `SolverXPBD` solve written to `/work/jobs/linksrace01/race_links.npz`.
3. Leaves the full `race_links.npz` on the Modal volume and returns ONLY small
   JSON/log validation receipts (`<= 2 MiB` per file) back to the sandbox.

Launch from `bahrain-2018/`:
    BH_PROFILE=fx BH_ACCEL=rtx BH_NVIDIA_AUTHORIZED=1 BH_RAM=24576 \\
        modal run --detach setup/newton_link/race_job.py --run linksrace01

Receive small receipts only:
    BH_PROFILE=fx BH_ACCEL=rtx BH_NVIDIA_AUTHORIZED=1 BH_RAM=24576 \\
        modal run setup/receive.py --call-id <call_id> --timeout 1700
"""

from __future__ import annotations

import os
from pathlib import Path
import modal

PKG_DIR = Path(__file__).resolve().parent
SETUP_DIR = PKG_DIR.parent
ROOT_DIR = SETUP_DIR.parent

if os.environ.get("BH_NVIDIA_AUTHORIZED") != "1":
    raise RuntimeError("NVIDIA software authorization required (set BH_NVIDIA_AUTHORIZED=1)")

PROFILES = ["usd", "sim", "joint"]
ENV = {
    "NVIDIA_DRIVER_CAPABILITIES": "all",
    "NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED": "1",
    "BH_ENVS": "/env",
    "BH_PYTHON": "/usr/bin/python3.12",
    "PYTHONDONTWRITEBYTECODE": "1",
    "BH_PROFILE": "fx",
    "BH_ACCEL": "rtx",
    "BH_NVIDIA_AUTHORIZED": "1",
    "OMP_NUM_THREADS": "4",
    "OPENBLAS_NUM_THREADS": "1",
    "WHEEL_Z": "-.14",
    "APEX_FULL_TRACK": "1",
}

app = modal.App("job-bahrain-linksrace-rtx")
volume = modal.Volume.from_name("bahrain-ovrtx-work", create_if_missing=True)

image = (
    modal.Image.from_registry(
        os.environ["BH_RUN_IMAGE"],
        setup_dockerfile_commands=["ENTRYPOINT []", "CMD []"],
    )
    .env({"BH_RUN_IMAGE":os.environ["BH_RUN_IMAGE"]}).env(ENV)
)
for pin_file in ["install.sh", "roots.txt"] + [f"{p}.txt" for p in PROFILES]:
    image = image.add_local_file(SETUP_DIR / pin_file, f"/pins/{pin_file}", copy=True)
image = image.run_commands("bash /pins/install.sh " + " ".join(PROFILES))

for d in ("setup", "replay", "cars"):
    image = image.add_local_dir(
        ROOT_DIR / d,
        f"/src/{d}",
        ignore=[
            "**/__pycache__/**",
            "**/*.pyc",
            "records/**",
            "**/*.mp4",
            "**/*.log",
            "**/build/**",
        ],
    )

MAX_RETURN_ASSET_BYTES = 2_000_000


@app.function(
    image=image,
    volumes={"/work": volume},
    gpu="RTX-PRO-6000",
    cpu=int(os.environ.get("BH_CPU", "4")),
    memory=int(os.environ.get("BH_RAM", "24576")),
    timeout=min(int(os.environ.get("BH_TIMEOUT", "1700")), 1700),
    scaledown_window=2,
    retries=0,
    max_containers=1,
    allow_pickle=False,
)
def execute_race_links(
    name: str = "linksrace01",
    physx_rel: str = "jobs/physfit02/race.npz",
    rep_stride: int = 8,
    xpbd_iters: int = 80,
) -> dict:
    import hashlib
    import json
    import shutil
    import subprocess as sp
    import time
    import traceback
    from pathlib import Path

    start = time.monotonic()
    work = Path("/work")
    job_dir = work / "jobs" / name
    job_dir.mkdir(exist_ok=False, parents=True)
    out_dir = job_dir / "return"
    out_dir.mkdir()

    physx_path = work / physx_rel
    race_links_path = job_dir / "race_links.npz"
    log_path = job_dir / "runner.log"

    rec: dict = {
        "name": name,
        "task": "race-links",
        "ok": False,
        "receipt": f"jobs/{name}/result.json",
        "volume": "bahrain-ovrtx-work",
        "physx_source": str(physx_path),
        "race_links_volume_path": f"jobs/{name}/race_links.npz",
    }

    def flush() -> None:
        rec["seconds"] = round(time.monotonic() - start, 3)
        (job_dir / "result.json").write_text(json.dumps(rec, indent=2) + "\n", encoding="utf-8")
        volume.commit()

    def run_step(label: str, cmd: list[str], log_f) -> float:
        t0 = time.monotonic()
        header = f"START [{label}] {' '.join(cmd)}"
        log_f.write(header + "\n")
        log_f.flush()
        print(header, flush=True)
        proc = sp.Popen(
            cmd,
            cwd="/src",
            stdout=sp.PIPE,
            stderr=sp.STDOUT,
            text=True,
            errors="replace",
            bufsize=1,
        )
        assert proc.stdout is not None
        for line in proc.stdout:
            log_f.write(line)
            log_f.flush()
            if len(line) < 800:
                print(line.rstrip(), flush=True)
        code = proc.wait()
        dt = round(time.monotonic() - t0, 3)
        footer = f"DONE [{label}] exit={code} sec={dt}"
        log_f.write(footer + "\n")
        log_f.flush()
        print(footer, flush=True)
        if code != 0:
            raise RuntimeError(f"Step {label!r} failed with exit code {code}")
        return dt

    try:
        gpu = sp.check_output(
            ["nvidia-smi", "--query-gpu=name,driver_version,memory.total", "--format=csv,noheader"],
            text=True,
        ).strip()
        rec["gpu"] = gpu
        print("ACCELERATOR", gpu, flush=True)
        if gpu.count("RTX PRO 6000") != 1:
            raise RuntimeError(f"Expected one RTX PRO 6000 per worker, got: {gpu!r}")

        if not physx_path.is_file():
            raise FileNotFoundError(f"Missing PhysX race cache on volume: {physx_path}")
        rec["physx_bytes"] = int(physx_path.stat().st_size)

        joint_ver = Path("/env/joint/versions.txt")
        if joint_ver.is_file():
            shutil.copyfile(joint_ver, out_dir / "joint-versions.txt")
        flush()

        py = "/env/joint/bin/python"
        rep_tmp_npz = Path("/tmp/rep_fl_race_sample.npz")
        rep_report = out_dir / "rep_corner_race_check.json"
        joints_report = out_dir / "newton_joints_check.json"
        race_report = out_dir / "newton_race.json"

        with log_path.open("w", encoding="utf-8") as log_f:
            # Phase 1a: Representative corner gate on actual race.npz (W09 #44 FL)
            rec["rep_corner_sec"] = run_step(
                "rep-corner-W09-FL",
                [
                    py,
                    "-u",
                    "setup/newton_link/solve_cache.py",
                    "--physx",
                    str(physx_path),
                    "--manifest",
                    "/src/cars/manifest.json",
                    "--device",
                    "cuda:0",
                    "--cars",
                    "44",
                    "--corners",
                    "FL",
                    "--stride",
                    str(int(rep_stride)),
                    "--xpbd-iters",
                    str(int(xpbd_iters)),
                    "--out",
                    str(rep_tmp_npz),
                    "--report",
                    str(rep_report),
                ],
                log_f,
            )
            rep_data = json.loads(rep_report.read_text(encoding="utf-8"))
            if rep_data.get("status") != "PASS":
                raise RuntimeError(f"Representative corner gate FAILED: {rep_data.get('status')}")
            if rep_tmp_npz.exists():
                rep_tmp_npz.unlink()

            # Phase 1b: Newton basic joints + closed 4-bar + W09 full-envelope gate
            rec["joints_verify_sec"] = run_step(
                "verify-joints-cuda",
                [
                    py,
                    "-u",
                    "setup/newton_link/verify_joints.py",
                    "--device",
                    "cuda:0",
                    "--manifest",
                    "/src/cars/manifest.json",
                    "--out",
                    str(joints_report),
                ],
                log_f,
            )
            joints_data = json.loads(joints_report.read_text(encoding="utf-8"))
            if joints_data.get("status") != "PASS":
                raise RuntimeError(f"Joint verification gate FAILED: {joints_data.get('status')}")

            flush()

            # Phase 2: Full 4-car x 4-corner production Newton linkage solve
            rec["full_race_sec"] = run_step(
                "solve-race-4cars-4corners",
                [
                    py,
                    "-u",
                    "setup/newton_link/solve_cache.py",
                    "--physx",
                    str(physx_path),
                    "--manifest",
                    "/src/cars/manifest.json",
                    "--device",
                    "cuda:0",
                    "--xpbd-iters",
                    str(int(xpbd_iters)),
                    "--out",
                    str(race_links_path),
                    "--report",
                    str(race_report),
                ],
                log_f,
            )

        if not race_links_path.is_file() or race_links_path.stat().st_size < 1024:
            raise RuntimeError(f"Missing or truncated race_links.npz at {race_links_path}")

        h = hashlib.sha256()
        with race_links_path.open("rb") as f:
            while chunk := f.read(1 << 20):
                h.update(chunk)

        race_data = json.loads(race_report.read_text(encoding="utf-8"))
        rec["race_links_bytes"] = int(race_links_path.stat().st_size)
        rec["race_links_sha256"] = h.hexdigest()
        rec["race_status"] = race_data.get("status")
        rec["audit_summary"] = {
            k: race_data["audit"][k]
            for k in (
                "passed",
                "frames",
                "cars",
                "asset_ids",
                "corners_solved",
                "max_length_error_mm",
                "max_world_length_error_mm",
                "max_joint_error_mm",
                "max_compression_error_mm",
                "max_steer_error_deg",
                "max_quat_norm_error",
                "max_world_transform_consistency_m",
            )
            if k in race_data.get("audit", {})
        }
        if race_data.get("status") != "PASS":
            raise RuntimeError(f"Full race audit did not PASS: {rec['audit_summary']}")

        rec["code"] = 0
        rec["ok"] = True
    except Exception:
        rec["code"] = 1
        rec["error"] = traceback.format_exc()[-1600:]

    flush()

    # Return ONLY small receipts & validation reports back to sandbox (NEVER race_links.npz).
    rec["assets"] = {"receipt.json": (job_dir / "result.json").read_bytes()}
    if log_path.exists():
        with log_path.open("rb") as f:
            f.seek(max(0, log_path.stat().st_size - 60000))
            rec["assets"]["runner.log"] = f.read()
    for f in sorted(out_dir.iterdir()):
        if not f.is_file() or f.is_symlink():
            continue
        if f.suffix == ".npz":
            continue
        if f.stat().st_size <= MAX_RETURN_ASSET_BYTES:
            rec["assets"][f.name] = f.read_bytes()
    return rec


@app.local_entrypoint()
def main(
    run: str = "linksrace01",
    physx: str = "jobs/physfit02/race.npz",
    rep_stride: int = 8,
    xpbd_iters: int = 80,
) -> None:
    import re

    assert re.fullmatch(r"[a-z0-9-]+", run), f"Invalid run name: {run!r}"
    flag = PKG_DIR / f"{run}.call"
    with flag.open("x", encoding="utf-8") as f:
        call = execute_race_links.spawn(
            name=run,
            physx_rel=physx,
            rep_stride=int(rep_stride),
            xpbd_iters=int(xpbd_iters),
        )
        f.write(call.object_id)
    print("Submitted", run, call.object_id, flush=True)
