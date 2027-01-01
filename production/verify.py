"""Read-only integrity checks. No SDK, job submission or network requests."""
from pathlib import Path
import argparse
import csv
import hashlib
import json
import re
import subprocess

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent

def check(value, message):
    if not value:
        raise ValueError(message)

def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()

def read(name):
    return json.loads((HERE / name).read_text(encoding="utf-8"))

def rows(name):
    with (HERE / "records" / name).open(encoding="utf-8", newline="") as f:
        return list(csv.DictReader(f))

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    for key in ("physics", "links", "film"):
        ap.add_argument("--"+key, type=Path)
    args=ap.parse_args()
    locked=read("../setup/locked_sources.json")
    for name,spec in locked.items():
        check(sha(ROOT / spec["path"])==spec["sha256"], "Changed source: "+name)
    m=read("records/master.json")
    v=read("records/verification.json")
    p=read("records/race.json")
    n=read("records/newton_race.json")["audit"]
    w=read("records/contacts.json")
    check(sha(ROOT/"cars/manifest.json")==m["physics"]["manifest"],"Car manifest")
    check(sha(ROOT/"setup/targets/cameras.csv")==m["master_camera_sha256"],"Master clock")
    check(sha(ROOT/"setup/records/motionstage01/lenses.csv")==m["physics"]["cameras"],"Composition clock")
    check(p["status"]=="PASS" and p["cpu_only"] and p["hz"]==120 and not p["kinematic_intervals"],"OVPhysX")
    check(p["cache_sha256"]==m["physics"]["physics"] and p["samples"]==2719,"Vehicle source")
    solver=n["solver_meta"]
    check(n["passed"] and n["frames"]==p["samples"] and solver["solver"]=="newton.solvers.SolverXPBD"
          and solver["is_cuda"] and solver["num_corners"]==16,"Newton")
    check(w["is_cuda"] and w["status"]=="PASS" and not w["persistent"]
          and w["ray_count"]==w["ray_hits"]==p["samples"]*16*3,"Warp")
    frames=rows("frame-index.csv")
    edit=rows("edit.csv")
    seq=list(range(1061))+list(range(1114,1553))
    check(v["verified"] and len(frames)==len(edit)==v["frames"]==len(seq),"Frame coverage")
    for i,(frame,cue,target) in enumerate(zip(frames,edit,seq)):
        check(i==int(frame["output"])==int(cue["frame"]) and
              int(frame["source"])==int(cue["reference_frame"])==target and
              int(frame["stage"])==int(cue["stage_frame"]),f"Timeline at {i}")
        check(all(re.fullmatch("[0-9a-f]{64}",frame[k]) for k in ("hdr_sha256","rgb_sha256")),f"Hash at {i}")
        check(0<=float(frame["decode_mean_abs_error"])<12,f"Decoded sample at {i}")
    check(len({f["rgb_sha256"] for f in frames})==v["unique_camera_images"]==1500,"Camera images")
    check(sum(bool(f["lamp_worker"]) for f in frames)==v["lamp_pass_frames"]==1120,"Emitter coverage")
    check(sum(int(f["lamp_pixels"] or 0)>0 for f in frames)==v["lamp_response_frames"]==861,"Visible emitters")
    check(sum(bool(f["warp_field"]) for f in frames)==145,"Smoke depth coverage")
    parts=read("settings/sections.json")
    jobs=read("settings/jobs.json")
    if "terrain_sources" in v:
        check(v["terrain_replacements"]==341 and v["unchanged_camera_images"]==1159,"Replacement coverage")
        selected=set()
        for name,first,last in (("verge",720,960),("crest",960,1061)):
            scene=v["terrain_sources"][name]
            info=read("records/"+name+".json")
            check(info["base_sha256"]==m["sha256"] and info["physics"]==m["physics"],"Original motion and stage")
            if name=="verge":
                check(info["resolution"]==[4096,4096] and info["kerb"]["mat_faces"]==832,"Runoff coverage")
            else:
                check(info["dimension"]==4096 and info["triangles"]==372400,"Climb coverage")
            for n in range(first,last):
                worker=frames[n]["job"]
                cfg=jobs[worker]
                check(cfg["source"]==scene and n in cfg["ranges"][cfg["lane"]],"Terrain stage at "+str(n))
                check(cfg["master"] and cfg["spp"]==32 and cfg["subframes"]==8,"Sampling at "+str(n))
                selected.add(worker)
        check(len(selected)==v["terrain_workers"],"Terrain workers")
        check([i for i,row in enumerate(frames) if row["job"] in selected]==list(range(720,1061)),"Cut isolation")
        print("PASS: 240 kerb and grass frames, 101 climb frames, 1159 preserved camera images.")
    cursor=0
    for part in parts:
        start,end=part["range"]
        check(cursor==start<end<=len(frames),part["name"])
        for f in frames[start:end]:
            check(f["job"] in part["bases"] and f["job"] in jobs,"Base input")
            if f["lamp_worker"]:
                check(f["lamp_worker"] in part["lamps"] and f["lamp_worker"] in jobs,"Lamp input")
        cursor=end
    check(cursor==1500 and len(parts)==22,"Section count")
    print(f"PASS: {len(locked)} locked inputs, four cars, 16 corners, {w['ray_hits']} road hits.")
    print("PASS: 22 consecutive sections, 1500 frame records, 1120 lamp exposures.")
    for key in ("physics","links"):
        path=getattr(args,key)
        if path:
            check(sha(path)==m["physics"][key],key+" cache does not match the recorded run")
            print("PASS: original",key,"cache SHA-256")
    if args.film:
        check(sha(args.film)==v["sha256"],"Movie hash")
        info=json.loads(subprocess.check_output(["ffprobe","-v","error","-show_streams","-of","json",args.film]))
        video,audio=info["streams"]
        check((video["width"],video["height"],video["r_frame_rate"],video["nb_frames"])==(1920,1080,"50/1","1500"),"Video")
        check(audio["sample_rate"]=="48000" and audio["channels"]==2,"Audio")
        check(all(abs(float(s["duration"])-30)<.001 for s in (video,audio)),"Duration")
        subprocess.run(["ffmpeg","-nostdin","-v","error","-xerror","-i",args.film,"-map","0:v","-map","0:a","-f","null","-"],check=True)
        print("PASS: exact movie SHA-256 and full audio/video decode")

if __name__=="__main__":
    main()
