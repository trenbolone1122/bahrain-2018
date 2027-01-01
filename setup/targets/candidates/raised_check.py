"""Validation only. No calibration data or candidate output is ever written."""
import argparse
from copy import copy
from hashlib import sha256
from pathlib import Path
import subprocess
import sys

import numpy as np

import assess as a
import candidate as c
import edition_check as e
import raised as r

SHA = "54695540b0fcc2645a5efc65ea16be1f662934dd6c7ae4475b45ac74f6c4d184"
RESERVED = {732,767,782,803,823,841,852,863,876,887,901,914,927,938,951}
MANUAL_TITLE = set(e.FIT) | set(e.CHECK) | {741,760,779,800,820,838,850,855}
FULL = (720,787,844,846,985,1045)
# Additional native fullcheck01-1 vs OG stress checks. Not in the fresh split.
# OG x,y and approximate observed rendered x,y, ~8-12 px tolerance.
CAR_CHECK = [
    (720,14,"axle",533,463,733,454), (720,31,"axle",924,445,1023,450),
    (720,44,"axle",1201,494,1221,505),
    (787,14,"axle",589,562,585,559), (787,31,"axle",1026,547,1023,553),
    (787,44,"axle",776,652,790,650),
    (844,14,"capRR",255,583,233,597), (844,14,"capFR",389,606,409,612),
    (844,27,"capRR",1030,670,1011,650), (844,27,"capFR",1306,699,1300,671),
]


def cameras(cache, usd):
    if sha256(cache.read_bytes()).hexdigest()!=a.CACHE_SHA:
        raise ValueError("expected the unmodified physfit02 cache")
    base = c.source()
    zoom, alt = c.build(base,"zoom"), r.build(base)
    assert sha256(c.as_bytes(zoom)).hexdigest()==a.FROZEN["zoom"]
    assert sha256(c.as_bytes(alt)).hexdigest()==SHA
    r.verify(base,alt)
    gap(alt[r.START:r.STOP])
    views = [a.v.View(c.HERE.parent,cache)]
    for rows in (zoom,alt):
        v = copy(views[0])
        v.eye = c.vec(rows,"eye")
        v.x,v.y,v.z = c.basis(rows)
        v.f = np.array([float(row["focal_px"]) for row in rows])
        views.append(v)
    if usd:
        a.usd_test(c.as_bytes(alt))
        sys.path.insert(0,str(c.HERE.parents[2]/"replay/r01/track"))
        import boards
        m,_ = boards.pose(boards.CENTER,boards.YAW,boards.SIZE)
        assert np.allclose([*boards.CENTER,boards.YAW,*boards.SIZE],e.FIXED)
        old = e.points(e.RAIL)
        # Use the actual unrounded source tangent as in boards.py.
        angle = np.radians(e.RAIL[3])
        u = (old-e.RAIL[:3]) @ [np.cos(angle),np.sin(angle),0.]
        xyz = boards.OLD + np.outer(u,boards.SOURCE[0]) + np.outer(old[:,2]-e.RAIL[2],boards.UP)
        dest = xyz @ m[:3,:3] + m[3,:3]
        error = np.max(np.abs(dest-e.points(e.FIXED)))
        print("boards.pose point discrepancy",error,"m")
        assert error < 1.e-7
    return views


def gap(rows):
    """Intersect all four frame corners with the nominal rail at all shutters."""
    # bh::barrierLine("T2_INNER"), see raised_probe.cpp. The barrier has
    # no fence between y=-143 and -121; the continuing steel rail is 0.98 m.
    path = np.array([[645.231,-151.5143,3.083415],[641.5143,-141.4385,2.757964],
                     [638.5635,-131.1109,2.428565],[636.4138,-120.5803,2.141433],
                     [635.3676,-113.9815,1.992221]])
    f = np.array([float(row["focal_px"]) for row in rows])
    cross = lambda p,q:p[...,0]*q[...,1]-p[...,1]*q[...,0]
    yhit, clearance = [],[]
    for prefix in c.PREFIXES:
        x,y,z = c.basis(rows,prefix)
        eye = c.vec(rows,prefix+"eye")[0]
        rel, seg = path[:-1]-eye,np.diff(path,axis=0)
        for du,dv in ((-960,-540),(-960,540),(960,-540),(960,540)):
            ray = (z+(du*x-dv*y)/f[:,None])[:,None,:]
            denom = cross(ray,seg)
            t,w = cross(rel,seg)/denom, cross(rel,ray)/denom
            hit = (t>0)&(w>=0)&(w<=1)
            assert np.all(hit.sum(1)==1)
            yhit.extend((eye[1]+t*ray[:,:,1])[hit])
            clearance.extend((t*ray[:,:,2]-rel[:,2]-w*seg[:,2]-.98)[hit])
    print(f"{len(yhit)} corner rays: nominal fence-line Y {min(yhit):.3f} .."
          f" {max(yhit):.3f} m; minimum rail-top clearance {min(clearance):.3f} m")
    assert min(yhit)>-143 and max(yhit)<-121 and min(clearance)>0


def show(name, values, details=False):
    labels, vals = zip(*values)
    m = np.array(vals)
    d = m[:,2]-m[:,1]
    stats = np.percentile(m,[50,90,100],axis=0).T
    line = "   ".join("%5.1f %5.1f %5.1f" % tuple(q) for q in stats)
    print(f" {name:9} {len(m):3}  {line}   {sum(d<0):3} improved over zoom")
    if details:
        print("   worst",labels[m[:,2].argmax()],"mean",m.mean(axis=0).round(1),
              "rms",np.sqrt(np.mean(m*m,axis=0)).round(1))
        for label,row in values:
            print(f"   {label:<38} {np.round(row,1)}")


def landmarks(views, details):
    assert sha256((c.HERE/"raised-reserved.csv").read_bytes()).hexdigest() == (
        "719b2fc8a919fa9fb16c562c5ad03857124577e16f6ce9161bbfd67bda2f31b8")
    fresh = a.read(c.HERE/"raised-reserved.csv")
    prior = a.read(c.HERE/"reserved.csv")
    legacy = [x for x in a.read(c.HERE.parent/"withheld.csv") if r.START<=x[0]<r.STOP]
    used = a.read(c.HERE/"training.csv")+prior+legacy
    assert {x[0] for x in fresh}==RESERVED and not RESERVED & ({x[0] for x in used}|MANUAL_TITLE)
    print("Original, zoom, raised. Median / p90 / max px (wb_pct: %).")
    for label,obs in (("fresh",fresh),("fresh early",[x for x in fresh if x[0]<=841]),
                      ("fresh late",[x for x in fresh if x[0]>841]),
                      ("previous",prior),("legacy S4",legacy),("fresh + previous",fresh+prior)):
        print(label)
        for name,values in a.evaluate(views,obs).items():
            show(name,values,details and label in ("fresh","legacy S4"))
    show("T2 words", list(a.boards(views)),details)
    print("Stress check, OG / dry zoom JPEG / zoom projection / raised projection / last two errors")
    for n,car,feat,u,v,x,y in CAR_CHECK:
        p = np.array([view.mark(n,car,feat) for view in views[1:]])
        print(n,car,feat,(u,v),(x,y),p.round(1).tolist(),np.linalg.norm(p-[u,v],axis=1).round(1))


def boards(views, rendered):
    pts = e.points(e.FIXED)
    for label,data in (("fit",e.FIT),("check",e.CHECK)):
        errors = []
        print("Manual S4 art", label, "RMS px, title width px (original / zoom / raised), OG width")
        for n,refs in data.items():
            if n>=960:
                continue
            p = np.array([v.px(n,pts) for v in views])
            distances = [(f"f{n} {e.NAMES[i]}",np.linalg.norm(p[:,i]-pt,axis=1))
                         for i,pt in enumerate(refs) if pt is not None]
            errors.extend(distances)
            rms = np.sqrt(np.mean(np.array([d for _,d in distances])**2,axis=0))
            print(n,rms.round(1),(p[:,4,0]-p[:,3,0]).round(1),refs[4][0]-refs[3][0])
        show(label,errors)
    if rendered:
        from PIL import Image
    print("Stationary Edition: title start OG, zoom, raised; optional actual fullcheck zoom start")
    for n,refs in sorted({**e.FIT,**e.CHECK}.items()):
        p = np.array([v.px(n,pts[3]) for v in views[1:]])
        print(n,refs[3],p.round(1).tolist(),end="")
        if rendered and n in FULL:
            rgb = np.asarray(Image.open(rendered/f"{n:06d}.jpg")).astype(np.int16)
            assert rgb.shape==(1080,1920,3)
            x,y = p[0].round().astype(int)
            right = int(views[1].px(n,pts[4])[0])
            R,G,B = rgb.transpose(2,0,1)
            m = (R>=135)&(G>=150)&(B>=165)&(B-R>=15)
            m[:y-22]=0; m[y+22:]=0; m[:,:x-20]=0; m[:,right+20:]=0
            u = np.where(m.sum(0)>=5)[0][0]
            rows = np.where(m[:,u:u+20].sum(1)>=3)[0]
            read = np.array([u,.5*(rows.min()+rows.max())])
            print("  actual",read,"dist to zoom",round(float(np.linalg.norm(read-p[0])),2),end="")
        print()


def scan(views, clip):
    """Same original-ink segmentation as edition_check. Compare one stationary board."""
    import cv2
    cv2.setNumThreads(1)
    digest = sha256()
    with clip.open("rb") as f:
        for chunk in iter(lambda: f.read(1<<20),b""):
            digest.update(chunk)
    assert digest.hexdigest()=="05b2245a7a96882042c54d95d857d08ed4e3c09c7e12cc167abe00eb85098946"
    point = e.points(e.FIXED)[3]
    for start,stop in ((720,858),(960,1070)):
        cmd = ["ffmpeg","-v","error","-threads","1","-ss",str(start/50),"-i",str(clip),
               "-an","-frames:v",str(stop-start+1),"-vf","crop=1920:410:0:0",
               "-f","rawvideo","-pix_fmt","rgb24","-threads","1","-"]
        samples = []
        with subprocess.Popen(cmd,stdout=subprocess.PIPE) as p:
            for n in range(start,stop+1):
                rgb = np.frombuffer(p.stdout.read(1920*410*3),np.uint8).reshape(410,1920,3)
                R,G,B = rgb.transpose(2,0,1)
                ink = cv2.inRange(rgb,(125,158,180),(255,255,255))
                ink &= cv2.compare(cv2.subtract(B,R),12,cv2.CMP_GT)
                ink &= cv2.compare(B,G,cv2.CMP_GE)
                joined = cv2.morphologyEx(ink,cv2.MORPH_CLOSE,np.ones((7,25),np.uint8))
                stats = cv2.connectedComponentsWithStats(joined)[2]
                groups = [(x,y,w,h) for x,y,w,h,_ in stats if x>0 and w>=150 and
                          18<=h<=48 and w>=4*h and bool(x+w>=1896)==bool(n>=960)]
                if len(groups)!=1:
                    raise ValueError(f"unexpected title groups f{n}: {groups}")
                x,y,w,h = groups[0]
                glyph = np.where(ink[y:y+h,x:x+20])[0]
                uv = [x, y+(glyph.min()+glyph.max())*.5]
                samples.append([v.px(n,point)-uv for v in views])
            if p.wait()!=0:
                raise RuntimeError("reference decoder failed")
        frames = np.arange(start,stop+1)
        for label,keep in (("all",np.ones(len(frames),bool)),
                           ("non-manual",~np.isin(frames,list(MANUAL_TITLE)))):
            delta = np.array(samples)[keep]
            print("title",start,stop,label, "Original, zoom, raised. Median / p90 / max px.")
            for name,err in (("norm",np.linalg.norm(delta,axis=2)),("abs U",abs(delta[:,:,0])),
                             ("abs V",abs(delta[:,:,1]))):
                show(name,list(zip(frames[keep],err)))
            print("  raised signed du,dv range",delta[:,2].min(0).round(1),delta[:,2].max(0).round(1))
            print("  worst raised f",frames[keep][np.linalg.norm(delta[:,2],axis=1).argmax()])


if __name__=="__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--cache",type=Path,default=a.CACHE)
    cli.add_argument("--details",action="store_true")
    cli.add_argument("--timing",action="store_true")
    cli.add_argument("--usd",action="store_true",help="USD roundtrip in a private temporary directory")
    cli.add_argument("--rendered",type=Path,help="fullcheck01-1 directory of actual zoom JPEGs")
    cli.add_argument("--clip",type=Path,help="supplied reference clip; requires FFmpeg + OpenCV")
    args = cli.parse_args()
    views = cameras(args.cache,args.usd)
    landmarks(views,args.details)
    boards(views,args.rendered)
    if args.clip:
        scan(views,args.clip)
    if args.timing:
        for name,v in zip(("zoom","raised"),views[1:]):
            print(name)
            a.v.timing(v)
