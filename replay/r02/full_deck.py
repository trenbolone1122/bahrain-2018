"""Build a world-space height check for wet pavement from the actual triangle surface."""
from pathlib import Path
import os,json,hashlib
import numpy as np
from scipy.ndimage import maximum_filter
job=Path(os.environ['BH_JOB'])
p=Path('setup/targets/road.npz')
with np.load(p,allow_pickle=False) as a:v=a['points'][a['indices']].astype('f8')
scale=8.
origin=np.floor(v.min((0,1))[:2])-2.
xy=(v[:,:,:2]-origin)*scale
field=np.full(np.ceil(xy.max((0,1))+16).astype(int),-100.,'f4')
for tri,z in zip(xy,v[:,:,2]):
    a,b,c=tri;s=b-a;t=c-a
    det=s[0]*t[1]-s[1]*t[0]
    if abs(det)<1.e-9:continue
    x,y=np.ceil(tri.min(0)).astype(int);X,Y=np.floor(tri.max(0)).astype(int)+1
    if X<=x or Y<=y:continue
    dx=np.arange(x,X)[:,None]-a[0];dy=np.arange(y,Y)[None,:]-a[1]
    u=(dx*t[1]-dy*t[0])/det
    w=(s[0]*dy-s[1]*dx)/det
    inside=(u>=-1.e-6)&(w>=-1.e-6)&(u+w<=1.000001)
    patch=field[x:X,y:Y]
    h=z[0]+u*(z[1]-z[0])+w*(z[2]-z[0])
    patch[inside]=np.maximum(patch[inside],h[inside])
field=np.where(field<-90,maximum_filter(field,size=3),field)
assert np.isfinite(field).all() and (field>-90).sum()>500000
xy=np.rint(xy.mean(1)).astype(int)
valid=field[xy[:,0],xy[:,1]]
error=np.abs(valid-v[:,:,2].mean(1))
assert np.median(error)<.01 and np.percentile(error,90)<.08
apron=json.loads((job/'options.json').read_text()).get('apron',False)
if apron:
    import subprocess as sp,tempfile
    with tempfile.TemporaryDirectory() as td:
        exe=Path(td)/'ground'
        sp.run(['g++','-std=c++17','-O3','-ffp-contract=off','-Iapex','replay/r02/ground_lookup.cpp','-o',exe],check=True)
        full=np.frombuffer(sp.check_output([exe]),'f4').reshape(6001,3881).copy()
    # Preserve the collision mesh on track. Cover the outside asphalt, gravel,
    # verges and pit decks with the same Bh::ground profile as the scene.
    y=np.rint((np.arange(full.shape[1])*.25-900.-origin[1])*scale).astype(int)
    x=np.rint((np.arange(full.shape[0])*.25-640.-origin[0])*scale).astype(int)
    yy=np.flatnonzero((y>=0)&(y<field.shape[1]))
    xx=np.flatnonzero((x>=0)&(x<field.shape[0]))
    a=np.ix_(xx,yy);on=field[np.ix_(x[xx],y[yy])]
    full[a]=np.where(on<-90,full[a],on)
    assert np.isfinite(full).all() and full.min()>-2. and full.max()<30.
    field=full;scale=4.;origin=np.array([-640.,-900.])
np.savez_compressed(job/'height.npz',field=field,origin=origin,scale=scale)
summary={'surface_sha256':hashlib.sha256(p.read_bytes()).hexdigest(),'triangles':len(v),'median_error_m':float(np.median(error)),
    'p90_error_m':float(np.percentile(error,90)),'height_sha256':hashlib.sha256((job/'height.npz').read_bytes()).hexdigest()}
if apron:
    summary.update(apron='bh::ground from the original track header',spacing_m=.25,track_sha256=hashlib.sha256(Path('apex/bh_track.h').read_bytes()).hexdigest())
(job/'return/deck.json').write_text(json.dumps(summary,indent=2))
print('VERIFIED deck',summary,flush=True)
