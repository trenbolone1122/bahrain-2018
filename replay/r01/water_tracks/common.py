"""Road-fixed metric chart for the film solver. No networking or GPU imports."""
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0,str(ROOT))
from replay.r01.track.water import depth_mm

DS, DD = .05, .025
NR, NC = 31600, 1120
STRIDE = 5
RACE = "b042619bc462776bc6583934c7edb4cd128731f8b7f0f931b94bed2a543475ab"
FIELD = "a5e433f3fc4a6900d493a02474b271459d79385e03a33f7d8bb8cd0025cf3337"
ROAD = ROOT / "setup/targets/road.npz"
CAM = ROOT / "setup/targets/cameras.csv"
CAR = (44,14,31,27,10,20,28,55,9,18,8,2,35,11)
CORNER = ("FL","FR","RL","RR")
COUNT = 56
HZ = 120
UP = np.array([0,0,1],np.float32)


def check(ok, reason):
    if not ok:
        raise ValueError(reason)


def sha(path):
    with Path(path).open("rb") as f:
        h=hashlib.sha256()
        for block in iter(lambda:f.read(1024*256),b""):
            h.update(block)
    return h.hexdigest()


def write(path, value):
    Path(path).write_text(json.dumps(value,indent=2,allow_nan=False)+"\n")


def unit(v):
    return v/np.maximum(np.linalg.norm(v,axis=-1,keepdims=True),1.e-10)


def timing():
    with CAM.open(newline="") as f:
        rows=list(csv.DictReader(f))
    t=np.array([float(r["time"]) for r in rows])
    cuts=[i for i,r in enumerate(rows) if i and r["shot"]!=rows[i-1]["shot"]]
    half=np.array([float(r["shutter"])*.5 for r in rows])
    check(len(t)==1094 and cuts==[306,492,720,960] and
          np.max(abs(t-(np.arange(1094)-np.where(np.arange(1094)<306,167.5,162.))/50))<1e-7,
          "Changed race clock")
    return t,half,cuts


def chart(exe):
    raw=subprocess.check_output([exe,"rows"])
    rows=np.frombuffer(raw,dtype="<f4").reshape(NR,6)
    check(np.isfinite(rows).all() and rows[:,4:].min()>3,"Invalid Sakhir road frame")
    return rows


def pieces(exe,ids):
    raw=subprocess.check_output([exe,"pieces"], input=np.asarray(ids,"<i4").tobytes())
    return np.frombuffer(raw,dtype="<f4").reshape(len(ids),4,6)


def floor_grid(rows):
    """Area Jacobian, asphalt mask and source depth. No painted tire trails."""
    dv=(np.arange(NC,dtype=np.float32)+.5)*DD-14.
    baseline=np.empty((len(rows),NC),np.float32)
    area=np.empty_like(baseline)
    deriv=np.gradient(rows[:,:4].astype(np.float64),axis=0).astype(np.float32)
    for i in range(0,len(rows),256):
        sl=slice(i,i+256)
        x,y,lx,ly,right,left=rows[sl].T[:,:,None]
        dx,dy,dlx,dly=deriv[sl].T[:,:,None]
        xx,yy=x+lx*dv,y+ly*dv
        # determinant of the two chart vectors: exact projected area, not
        # ds*dd on an inner radius. Exclude paint edge and apron/kerb.
        jac=DD*((dx+dlx*dv)*ly-(dy+dly*dv)*lx)
        ok=(dv > .11-right)&(dv<left-.11)&(jac>DS*DD*.15)
        area[sl]=np.where(ok,jac,0.)
        baseline[sl]=np.where(ok,depth_mm(xx,yy),0.)
    check(np.isfinite(baseline).all() and baseline.min()>=0. and baseline.max()<=1.25,
          "Bad source water field")
    return baseline,area


def atlas(rows,xyz):
    """Nearest *actual* centreline, with the original lateral basis."""
    from scipy.spatial import cKDTree
    p=xyz.reshape(-1,3)[:,:2].astype(np.float64)
    _,i=cKDTree(rows[:,:2]).query(p)
    axis=rows[i,2:4]
    d=np.einsum("ij,ij->i",p-rows[i,:2],axis)/(axis*axis).sum(1)
    return i.reshape(xyz.shape[:-1]),np.floor((d+14.)/DD).astype(np.int32).reshape(xyz.shape[:-1])
