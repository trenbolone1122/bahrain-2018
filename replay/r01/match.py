"""Compare source and OVRTX exposures on a common 50Hz display clock.

Only scalars are retained from the reference. This tool never authors pixels
in the race scene. Car windows are projections, NOT manual object masks.
"""
import argparse
import csv
import itertools
import json
from pathlib import Path
import sys
import cv2
import numpy as np

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
sys.path.insert(0,str(ROOT/'setup/targets'))
from validate import View

cv2.setNumThreads(1)
FPS=50
BOX=np.array(list(itertools.product([-4.43,1.19],[-1.02,1.02],[.02,1.11])))


def luma(a):
    return ((a[...,0].astype(np.int32)*54+a[...,1].astype(np.int32)*183+
             a[...,2].astype(np.int32)*19+128)//256).astype(np.uint8)


def bounds(view,n,car):
    def at(key):
        return view.points[key][n,view.index[car]]
    p=at('root')
    world=p+BOX@np.array([at('forward')-p,p-at('rightward'),at('up')-p])
    if np.any((world-view.eye[n])@view.z[n]<.5):return None
    screen=view.px(n,world)
    x,y=np.floor(screen.min(0)).astype(int)
    u,v=np.ceil(screen.max(0)).astype(int)
    x,y,u,v=max(0,x),max(0,y),min(1920,u),min(1080,v)
    return (x,y,u,v) if u-x>5 and v-y>5 else None


def percent(a,ps):
    if a.size==0:return [-1]*len(ps)
    h=np.bincount(a.ravel(),minlength=256).cumsum()
    return [int(k) for k in np.searchsorted(h,np.asarray(ps)*len(a)/100.)]


def analyse(im,v,n):
    assert im.shape==(1080,1920,3)
    rgb=im[::5,::5,::-1].copy()
    y=luma(rgb)
    # Ignore broadcaster logo and outside border in every version.
    valid=np.ones(y.shape,bool)
    valid[:4,:]=False;valid[-4:,:]=False;valid[:,:4]=False;valid[:,-4:]=False
    valid[182:,:73]=False
    row={'frame':n,'shot':v.shot[n],'picture_s':round(n/FPS,4),'event_s':round(v.time[n],6)}
    row.update(zip(('p2','p10','p50','p90','p99','p999'),percent(y[valid],[2,10,50,90,99,99.9])))
    row['white_pct']=round(float((y[valid]>=249).mean()*100),4)
    row['black_pct']=round(float((y[valid]<12).mean()*100),4)
    row['display_mean']=round(float(y[valid].mean()),2)
    row['rgb_spread']=round(float((rgb.max(-1)-rgb.min(-1))[valid].mean()),2)
    row['asphalt_samples']=0
    road=valid.copy()
    road[:49,:]=False;road[:,0:48]=False;road[:,330:]=False
    for car in (44,14,31,27):
        xy=bounds(v,n,car)
        data=[-1]*8
        if xy:
            x,t,u,b=xy
            road[max(0,t//5-5):b//5+6,max(0,x//5-5):u//5+6]=False
            patch=im[t:b:3,x:u:3,::-1]
            L=luma(patch)
            data=[x,t,u,b,*percent(L.ravel(),[5,50,95]),percent((patch.max(-1)-patch.min(-1)).ravel(),[95])[0]]
        for k,val in zip(('x0','y0','x1','y1','p05','p50','p95','chroma95'),data):
            row[f'c{car}_{k}']=val
    # Robust road-tone candidate; it is not a segmentation ground truth.
    road&=((rgb.max(-1)-rgb.min(-1))<17)&(y>19)&(y<174)
    row['asphalt_samples']=int(road.sum())
    row.update(zip(('road10','road50','road90'),percent(y[road],[10,50,90])))
    for i,k in enumerate(('roadR','roadG','roadB')):
        row[k]=percent(rgb[...,i][road],[50])[0]
    return row


def write(rows,path):
    with path.open('x',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    for shot,seq in itertools.groupby(rows,key=lambda r:r['shot']):
        items=list(seq)
        print(shot,len(items),'frames',json.dumps({k:round(float(np.median([r[k] for r in items])),2)
            for k in ('p2','p50','p99','white_pct','display_mean','road10','road50','road90','roadR','roadG','roadB','rgb_spread')}),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--video',type=Path)
    p.add_argument('--frames',type=Path)
    p.add_argument('--cache',type=Path,default=ROOT/'setup/records/physfit02/projection.npz')
    p.add_argument('--out',type=Path,required=True)
    a=p.parse_args()
    v=View(ROOT/'setup/targets',a.cache)
    if bool(a.frames)==bool(a.video):raise ValueError('Select one input')
    rows=[]
    if a.video:
        cap=cv2.VideoCapture(str(a.video))
        assert cap.isOpened() and abs(cap.get(cv2.CAP_PROP_FPS)-FPS)<1e-6
        for n in range(len(v.time)):
            ok,im=cap.read()
            if not ok:raise RuntimeError(f'Decode stopped at {n}')
            rows.append(analyse(im,v,n))
        cap.release()
    else:
        for file in sorted(a.frames.glob('[0-9][0-9][0-9][0-9][0-9][0-9].*')):
            if file.suffix.lower() in ('.png','.jpg','.jpeg'):
                rows.append(analyse(cv2.imread(str(file)),v,int(file.stem)))
    if not rows:raise RuntimeError('No frames')
    write(rows,a.out)
