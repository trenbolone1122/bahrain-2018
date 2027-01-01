"""Single CPU-only Sakhir mesh capture; collect the receipt with receive.py."""
from pathlib import Path

import os
import modal


here = Path(__file__).resolve().parent
root = here.parent
run_name = "trackcapture01"
store = "bahrain-ovrtx-work"
app = modal.App("job-bahrain-track-capture")
volume = modal.Volume.from_name(store)
image = (
    modal.Image.from_registry(
        os.environ["BH_RUN_IMAGE"],
        setup_dockerfile_commands=["ENTRYPOINT []", "CMD []"],
    )
    .env({"BH_RUN_IMAGE":os.environ["BH_RUN_IMAGE"]}).env({"PYTHONDONTWRITEBYTECODE": "1", "JOBS": "12",
          "TRACK_WORK": "/work/model/track"})
    .add_local_dir(root / "apex", "/src/apex",
                   ignore=["build/**", "assets/**", "sound/**", "**/__pycache__/**"])
)
for relative in ("setup/bridge/bridge.h", "replay/r01/track/build.sh", "replay/r01/track/capture.cpp"):
    image = image.add_local_file(root / relative, "/src/" + relative)


@app.function(image=image, volumes={"/work": volume}, gpu=None,
              cpu=12, memory=65536, timeout=1800, scaledown_window=2,
              retries=0, max_containers=1, allow_pickle=False)
def capture():
    import csv
    import json
    import os
    from pathlib import Path
    import subprocess
    import time
    import traceback

    started = time.monotonic()
    job = Path("/work/jobs") / run_name
    job.mkdir(parents=True, exist_ok=False)
    work = Path(os.environ["TRACK_WORK"])
    geometry = work / "geometry"
    result = job / "result.json"
    log_path = job / "runner.log"
    record = dict(name=run_name, task="track-capture", ok=False, device="cpu",
                  volume=store, receipt=str(result.relative_to("/work")),
                  archive=str(geometry))
    try:
        if (geometry / "index.tsv").exists():
            raise FileExistsError("Refusing to replace an existing track archive")
        record["compiler"] = subprocess.check_output(
            ["g++", "--version"], text=True).splitlines()[0]
        print("CPU-only:", record["compiler"], flush=True)
        with log_path.open("w") as log:
            process = subprocess.Popen(
                ["bash", "replay/r01/track/build.sh", "capture"], cwd="/src",
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, errors="replace",
            )
            for line in process.stdout:
                log.write(line)
                log.flush()
                print(line.rstrip()[:500], flush=True)
            record["code"] = process.wait()
        if record["code"]:
            raise RuntimeError("CPU geometry capture failed")
        sections = {}
        with (geometry / "index.tsv").open() as table:
            for r in csv.DictReader(table, delimiter="\t"):
                name = r["section"]
                s = sections.setdefault(name, dict(models=0, triangles=0, lights=0))
                if s["models"] != int(r["model"]) or (geometry / r["file"]).stat().st_size < 36:
                    raise AssertionError(f"Incomplete mesh dictionary: {name}")
                s["models"] += 1
                s["triangles"] += int(r["triangles"])
                s["lights"] += int(r["lights"])
        if len(sections) != 12:
            raise AssertionError(f"Incomplete scene: {list(sections)}")
        for label in ("Foliage", "Grandstands", "Spectators"):
            count, remainder = divmod((geometry / (label + ".xforms")).stat().st_size, 100)
            if remainder or not count:
                raise AssertionError(f"Incomplete placements: {label}")
            sections[label]["instances"] = count
        record.update(
            sections=sections,
            triangles=sum(s["triangles"] for s in sections.values()),
            instances=sum(s.get("instances", 0) for s in sections.values()),
            emitters=sum(s["lights"] for s in sections.values()),
            archive_bytes=sum(p.stat().st_size for p in geometry.iterdir() if p.is_file()),
            ok=True,
        )
    except Exception:
        record["error"] = traceback.format_exc()[-1200:]
    record["seconds"] = round(time.monotonic() - started, 3)
    result.write_text(json.dumps(record, indent=2))
    volume.commit()
    record["assets"] = {"receipt.json": result.read_bytes()}
    if log_path.exists():
        with log_path.open("rb") as log:
            log.seek(max(0, log_path.stat().st_size - 30000))
            record["assets"]["runner.log"] = log.read()
    return record


@app.local_entrypoint()
def main():
    flag = here / "records" / (run_name + ".call")
    flag.parent.mkdir(parents=True, exist_ok=True)
    with flag.open("x") as f:
        call = capture.spawn()
        f.write(call.object_id)
    print("Submitted", run_name, call.object_id, flush=True)
