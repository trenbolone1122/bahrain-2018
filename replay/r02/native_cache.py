"""Freeze only 3D water data for the OVRTX scene. Never read a rendered pixel."""
from pathlib import Path
import os,csv,hashlib,json,shutil
import numpy as np
import warp as wp
from lit_kernels import shower
def load(p):return json.loads(p.read_text())
def digest(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def export(groups,optics,device):
    job=Path(os.environ['BH_JOB']);jobs=job.parent;out=job/'return'
    cfg=load(job/'options.json')
    scene=jobs/cfg['scene']
    data=job/'samples';data.mkdir()
    records={};motion={};dev=device.device
    for name in ('primary','traffic'):
        with (out/(name+'-frames.csv')).open() as fp:
            motion[name]={int(r['frame']):r['trajectory_sha256'] for r in csv.DictReader(fp)}
    for i in range(5):
        d=jobs/(cfg['matching']+'-'+str(i))
        assert load(d/'result.json')['ok']
        for r in load(d/'return/sensor.json')['frames']:records[r['frame']]=r
    assert dev.is_cuda and sorted(records)==list(range(800,960))
    N=1580000
    count=wp.zeros(1,dtype=wp.int32,device=dev)
    cloud=[wp.empty(N,dtype=k,device=dev) for k in (wp.vec3,wp.vec3,wp.vec4,wp.int32)]
    manifest=[];current=-1
    for n in cfg['frames']:
        rec=records[n]
        assert all(motion[k][n]==rec['motion'][k] for k in motion)
        base=720+48*((n-720)//48)
        if current!=base:
            with np.load(scene/f'pose{base:04d}.npz',allow_pickle=False) as a:views=a['views']
            current=base
        vc=views[8*(n-base):8*(n-base+1)]
        assert hashlib.sha256(vc.tobytes()).hexdigest()==rec['view_sha256']
        c=wp.array(np.ascontiguousarray(vc),dtype=wp.vec3,device=dev)
        count.zero_()
        wp.launch(shower,dim=N,inputs=[(n-800)/50.,c,count,*cloud],device=dev)
        num=int(count.numpy()[0]);assert num==rec['counts'][2]>0
        p,v,r,s=[x[:num].numpy() for x in cloud]
        order=np.argsort(s)
        x={'rain_p':p[order],'rain_v':v[order],'rain_d':r[order,0],'rain_id':s[order]}
        parts=[]
        for group,(dia,seeds) in zip(groups,optics):
            off,p,v,active,ext,kind,age,life,lit,origin,axis,normal,flow=group
            sl=slice(off[n],off[n+1]);a=active[sl]
            parts.append((p[sl],v[sl],dia[a],lit[a],kind[a],seeds[a],age[sl],life[a],ext[a]))
        for k,arr in zip(('p','v','diameter','litres','kind','id','age','lifetime','extinction'),zip(*parts)):
            x[k]=np.concatenate(arr)
        assert [int((x['kind']==a).sum()) for a in [0,1]]==rec['counts'][:2]
        assert len(np.unique(x['id']))==len(x['id']) and min(x['diameter'])>0 and np.all(x['litres']>0)
        assert all(np.isfinite(a).all() for a in x.values())
        path=data/f'{n:04d}.npz'
        local=Path('/tmp')/(job.name+'.npz')
        np.savez(local,**x)
        if not manifest:
            with np.load(local,allow_pickle=False) as a:assert all(np.array_equal(a[k],val) for k,val in x.items())
            print('FIRST UNIT PASS',dev.name,n,rec['counts'],flush=True)
        sig=digest(local);shutil.copyfile(local,path)
        manifest.append(dict(frame=n,sha256=sig,motion=rec['motion'],counts=rec['counts'],litres=float(x['litres'].sum(dtype='f8'))))
        if len(manifest)%20==0:print('KEEP world data',n,flush=True)
    (out/'world.json').write_text(json.dumps(dict(frames=manifest,device=device.info,hz=240,source=cfg['matching'],shower_sha256=digest(Path('replay/r02/lit_kernels.py')),fields=list(x)),indent=2))
    print('VERIFIED',len(manifest),'world-space frames; trajectory hashes matched',flush=True)
