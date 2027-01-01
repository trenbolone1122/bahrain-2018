"""A local spray-intensity probe at the actual moving onboard camera, not telemetry."""
from pathlib import Path
import os,hashlib,json,io,concurrent.futures as cf
import numpy as np
from scipy.ndimage import gaussian_filter1d
job=Path(os.environ['BH_JOB']);jobs=job.parent;out=job/'return'
def read(p):return json.loads(p.read_text())
def sha(p):
    with p.open('rb') as h:return hashlib.file_digest(h,'sha256').hexdigest()
base=jobs/'bhxbase21-ride'
assert read(base/'result.json')['ok']
with np.load(base/'camera.npz',allow_pickle=False) as c:
    clocks=c['time'];eyes=c['views'][:,:,0].mean(1)
    aim=c['views'][:,:,3].mean(1);focal=c['views'][:,:,4,0]
assert len(eyes)==len(clocks)==439 and np.ptp(focal)<.01
velocity=np.gradient(eyes,clocks,axis=0)
sources={};pointers=[]
for name in ('bhxwater21-3','bhxwater21-4'):
    root=jobs/name
    assert read(root/'result.json')['ok']
    side=read(root/'return/world.json')
    assert side['scene']==base.name and side['device']['is_cuda']
    sources[name]=sha(root/'return/world.json')
    pointers.extend((root,f) for f in side['frames'])
assert [f['frame'] for root,f in pointers]==list(range(439))
def near(item):
    root,r=item;n=r['frame'];p=root/'samples'/f'{n:04d}.npz'
    buf=p.read_bytes();assert hashlib.sha256(buf).hexdigest()==r['sha256']
    with np.load(io.BytesIO(buf),allow_pickle=False) as z:
        a=z['p']-eyes[n];ix=np.flatnonzero((a*a).sum(1)<12.25)
        a=a[ix];v=z['v'][ix]-velocity[n];area=z['extinction'][ix];liquid=z['litres'][ix]
    forward=aim[n];approach=-(v@forward)
    t=np.clip(-np.sum(a*v,axis=1)/np.maximum(.01,np.sum(v*v,axis=1)),-.010,.010)
    off=a+t[:,None]*v
    r2=np.sum(off*off,axis=1)
    active=approach>0.
    weight=active*np.exp(-r2/(2*.25**2))
    rate=float(np.sum(area*weight*approach)/(2.*np.pi*.25**2))
    return dict(frame=n,time=float(clocks[n]),water=r['sha256'],near_250mm=int(np.count_nonzero(active&(r2<.25**2))),
        near_50mm=int(np.count_nonzero(active&(r2<.05**2))),relative_speed_m_s=float(np.linalg.norm(velocity[n])),
        intensity=rate,weighted_ml=float(np.sum(liquid*weight)*1000))
first=near(pointers[0]);print('FIRST UNIT PASS',first,flush=True)
with cf.ThreadPoolExecutor(max_workers=6) as executor:
    result=[first]
    for k,row in enumerate(executor.map(near,pointers[1:]),1):
        result.append(row)
        if not k%60:print('KEEP lens probe',k,flush=True)
v=np.array([s['intensity'] for s in result]);assert len(v)==439 and np.isfinite(v).all()
s=gaussian_filter1d(v,2.4);q=max(1.e-5,float(np.percentile(s,90)))
for a,z in zip(result,s):a['optical_driver']=float(np.sqrt(min(1.,max(0.,z/q))))
np.savez(job/'driver.npz',time=clocks,driver=np.array([r['optical_driver'] for r in result],dtype='f4'))
doc=dict(camera_npz=sha(base/'camera.npz'),sources=sources,views=439,focal_px=float(focal.mean()),
    peak=float(v.max()),positive=int(np.sum(v>0.)),in_50mm=sum(r['near_50mm'] for r in result),
    in_250mm=sum(r['near_250mm'] for r in result),driver_sha256=sha(job/'driver.npz'),samples=result,
    description='Proximity-weighted incoming Warp packet flux within the shutter neighbourhood, sampled against the existing camera trajectory. The near field sets a wetting envelope. A proxy for the cover water load, not bead-by-bead impact measurement or a surface-fluid solve.')
(out/'lens.json').write_text(json.dumps(doc,indent=1))
print('VERIFIED cover driver',doc['positive'],doc['in_50mm'],doc['in_250mm'],doc['peak'],doc['focal_px'],flush=True)
