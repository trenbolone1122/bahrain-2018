"""GPU atmospheric trajectories only, plus the identical 240 Hz contact-patch simulation."""
from pathlib import Path
import csv,json,os,io,shutil,hashlib
import numpy as np
import warp as wp
from lit_kernels import shower, pixel
from native_cache import digest,load

@wp.kernel
def storm(secs:float,view:wp.array2d(dtype=wp.vec3),tiles:wp.array(dtype=wp.vec2i),
          far:float,near:float,extra:float,w:float,h:float,cap:int,
          count:wp.array(dtype=int),pos:wp.array(dtype=wp.vec3),vel:wp.array(dtype=wp.vec3),
          props:wp.array(dtype=wp.vec4),seeds:wp.array(dtype=int)):
    # Fixed 16 m squares, density matched to the earlier world-space shower.
    i=wp.tid()
    tile=tiles[i//6860]
    seed=((tile[0]+140)*320+tile[1]+140)*6860+i%6860
    rng=wp.rand_init(180408,seed)
    x=16.0*(float(tile[0])+wp.randf(rng))
    y=16.0*(float(tile[1])+wp.randf(rng))
    z=36.*wp.randf(rng)
    u=wp.randf(rng)
    d=.00062+.00264*u*u
    fall=wp.sqrt(9.81*d/.00045)
    wind=wp.vec3(1.13+.35*wp.sin(.062*y),-.88+.52*wp.sin(.072*x+.051*y),-fall)
    zz=z+secs*wind[2]; zz=zz-36.*wp.floor(zz/36.)-3.
    p=wp.vec3(x+secs*wind[0],y+secs*wind[1],zz)
    delta=p-view[3,0]
    depth=wp.dot(delta,view[3,3])
    if depth<near or depth>far:return
    scale=view[3,4][0]/depth
    if wp.abs(wp.dot(delta,view[3,1]))*scale>w*.5+extra:return
    if wp.abs(wp.dot(delta,view[3,2]))*scale>h*.5+extra:return
    j=wp.atomic_add(count,0,1)
    if j>=cap:return
    pos[j]=p
    vel[j]=wind
    props[j]=wp.vec4(d,1.,2.,1.)
    seeds[j]=seed+500000000

def export(groups,optics,device):
    job=Path(os.environ['BH_JOB']);jobs=job.parent;out=job/'return';cfg=load(job/'options.json')
    base=jobs/cfg['scene'];dev=device.device
    assert dev.is_cuda and load(base/'result.json')['ok']
    cam=load(base/'return/weather.json')
    assert cam['clock_sha256']==digest(base/'camera.npz') and cam['view']==cfg['view']
    with np.load(base/'camera.npz',allow_pickle=False) as a:
        views,clock,tc,race,w,h=[a[k] for k in ('views','time','tc','race','width','height')]
    w=int(w);h=int(h);ride=w>1920
    table=list(csv.DictReader(Path('setup/targets/cameras.csv').open()))
    ref={}
    if not ride and cfg['frames'][-1]>=800 and cfg['frames'][0]<=959:
        # In a fresh workspace use the measured trajectory hashes, not a
        # second render of the obsolete comparison just to get its records.
        saved=None
        if cfg.get('reference_sha256'):
            control=Path('production/water/records/reference.json')
            assert digest(control)==cfg['reference_sha256']
            saved=load(control)
        for k in range(5):
            d=jobs/(cfg['matching']+'-'+str(k))
            if saved is None:
                assert load(d/'result.json')['ok']
                rows=load(d/'return/sensor.json')['frames']
            else:
                section=saved[d.name]
                assert section['receipt']['name']==d.name and section['receipt']['ok']
                rows=section['samples']
            for row in rows:
                assert row['frame'] not in ref
                ref[row['frame']]=row
        assert sorted(ref)==list(range(800,960))
    motion={}
    for g in ('primary','traffic'):
        with (out/(g+'-frames.csv')).open() as f:
            motion[g]={int(r['frame']):r['trajectory_sha256'] for r in csv.DictReader(f)}
    data=job/'samples';data.mkdir()
    N=1580000;count=wp.zeros(1,dtype=wp.int32,device=dev)
    cloud=[wp.empty(N,dtype=k,device=dev) for k in (wp.vec3,wp.vec3,wp.vec4,wp.int32)]
    tiles=np.stack(np.meshgrid(np.arange(-45,89),np.arange(-85,41)),axis=-1).reshape(-1,2).astype('i4')
    centre=np.column_stack((tiles*16.+8.,np.full(len(tiles),15.)))
    manifest=[];verified=0
    for n in cfg['frames']:
        view=views[n];v=wp.array(np.ascontiguousarray(view),dtype=wp.vec3,device=dev)
        count.zero_();t=float(clock[n]-12.76)
        if not ride and 720<=n<960:
            wp.launch(shower,dim=N,inputs=[(n-800)/50.,v,count,*cloud],device=dev)
        else:
            far=63. if ride else float(max(112,min(820,float(table[n]['focus'])+62)))
            near=2.35 if ride else float(np.clip(view[3,4,0]/1500,3,20))
            r=centre-view[3,0];z=r@view[3,3]
            pad=24.+1.95*abs(t);extra=120. if not ride else 210.
            keep=(z>-pad)&(z<far+pad)
            for idx,sz in [(1,w),(2,h)]:
                keep&=np.abs(r@view[3,idx])<pad+(z+pad)*(.5*sz+extra)/view[3,4,0]
            ids=wp.array(np.ascontiguousarray(tiles[keep]),dtype=wp.vec2i,device=dev)
            wp.launch(storm,dim=int(keep.sum())*6860,inputs=[t,v,ids,far,near,extra,float(w),float(h),N,count,*cloud],device=dev)
        n_rain=int(count.numpy()[0]);assert 0<n_rain<N,(n,n_rain)
        p,v,r,s=[a[:n_rain].numpy() for a in cloud]
        order=np.argsort(s)
        x=dict(rain_p=p[order],rain_v=v[order],rain_d=r[order,0],rain_id=s[order])
        parts=[]
        for group,(dia,seeds) in zip(groups,optics):
            off,p,v,active,ext,kind,age,life,lit,origin,axis,normal,flow=group
            sl=slice(off[n],off[n+1]);a=active[sl]
            parts.append((p[sl],v[sl],dia[a],lit[a],kind[a],seeds[a],age[sl],life[a],ext[a]))
        for k,arr in zip(('p','v','diameter','litres','kind','id','age','lifetime','extinction'),zip(*parts)):
            x[k]=np.concatenate(arr)
        counts=[int((x['kind']==a).sum()) for a in (0,1)]+[n_rain]
        assert all(np.isfinite(r).all() for r in x.values()) and np.all(x['litres']>0.)
        assert len(np.unique(x['id']))==len(x['id']) and np.all(x['diameter']>0)
        match={k:motion[k][n] for k in motion}
        if n in ref:
            assert match==ref[n]['motion'],(n,match,ref[n]['motion'])
            assert ref[n]['counts'][:2]==counts[:2]
            verified+=1
        path=data/f'{n:04d}.npz';local=Path('/tmp')/(job.name+'.npz')
        np.savez(local,**x)
        if not manifest:
            with np.load(local,allow_pickle=False) as a:assert all(np.array_equal(a[k],val) for k,val in x.items())
            print('FIRST UNIT PASS WORLD',dev.name,n,counts,flush=True)
        sig=digest(local);shutil.copyfile(local,path)
        manifest.append(dict(frame=n,output=n+(1061 if ride else 0),time=float(clock[n]),sha256=sig,
            counts=counts,motion=match,litres=float(x['litres'].sum(dtype='f8'))))
        if len(manifest)%48==0:print('KEEP particle cache',n,flush=True)
    (out/'world.json').write_text(json.dumps(dict(frames=manifest,device=device.info,hz=240,
        scene=base.name,view=cfg['view'],camera=cam,fields=list(x),matched_side=verified,
        solver=digest(Path(__file__)),shower=digest(Path('replay/r02/lit_kernels.py')),
        model='Contact-patch spray at 240 Hz with prescribed upwash and triangle-road impacts. Falling rain uses a stable seeded atmosphere with terminal velocity and wind, not a rain gauge or CFD.'),indent=1))
    print('VERIFIED world cache',len(manifest),'matched side',verified,flush=True)
