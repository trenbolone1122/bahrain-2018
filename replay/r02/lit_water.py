"""Side-only sensor delivery, on the same worker as the water kernels.

The existing OVRTX linear colour is an immutable input. This is not a
filter applied to a movie or a claim that Warp runs inside OVRTX.
"""
import csv,io,json,hashlib,os,subprocess as sp
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
from collections import deque
import numpy as np
import warp as wp
from PIL import Image
from scipy.ndimage import uniform_filter
from wet_response import job,jobs,out,read,sha,idx,opts,expose,compile_sensor,frames_for,load_manifest,combine
from plume_image import resolve_film,trace_of
from wake_response import airborne
import plume_field as field
import lit_kernels as drops

RAIN=1580000
CHIP=(1080,1920)
def csvrows(p):
    with p.open() as f:return list(csv.DictReader(f))
def hashbytes(x):return hashlib.sha256(x).hexdigest()
def sources():
    paths=['replay/r02/'+p+'.py' for p in ('lit_water','lit_kernels','water_side','wake_response','sideflow','plume_field','plume_image','wet_response')]
    paths+=['replay/r01/native_camera.cpp','replay/r01/native_camera.py','replay/r01/lamp_resolve.py','apex/bh_optics.h','apex/bh_response.h','setup/targets/cameras.csv']
    return {s:sha(Path(s)) for s in paths}

class Visibility:
    def __init__(self,device):
        self.dev=device.device
        wp.set_device(self.dev)
        self.road=device.mesh
        self.scene=jobs/opts['scene']
        assert read(self.scene/'result.json')['ok']
        geo=read(self.scene/'return/geometry.json')
        self.clock=np.load(self.scene/'clock.npy',allow_pickle=False)
        self.car=[];self.photo=-1
        for name in geo['order']:
            with np.load(self.scene/(name+'.npz'),allow_pickle=False) as a:
                v=self.up(a['vertices'],wp.vec3);ids=self.up(a['ids'],wp.int32);faces=self.up(a['faces'],wp.int32)
            assert faces.size==3*geo['cars'][name]['triangles']
            self.car.append((v,ids,faces,wp.empty_like(v)))
        self.triangles=sum(s[2].size//3 for s in self.car)
        assert len(self.car)==14 and self.triangles==80597052
        f=jobs/'bhvlight01/return/lamps.npy';a=np.load(f,allow_pickle=False)
        assert a.shape==(1819,10) and read(f.parent.parent/'result.json')['ok']
        self.lamps=self.up(a.astype('f4'),wp.float32);self.lamp_sha=sha(f)
        self.z=wp.empty(CHIP,dtype=wp.float32,device=self.dev)
        self.acc=wp.empty((*CHIP,3),dtype=wp.float32,device=self.dev)
        self.stats=wp.empty(6,dtype=wp.int32,device=self.dev)
        self.cloud=[wp.empty(RAIN,dtype=d,device=self.dev) for d in [wp.vec3,wp.vec3,wp.vec4,wp.int32]]
        self.count=wp.empty(1,dtype=wp.int32,device=self.dev)
        print('GEOMETRY',self.triangles,'LIGHTS',len(a),'DEVICE',self.dev.name,flush=True)
    def up(self,a,dt):return wp.array(np.ascontiguousarray(a),dtype=dt,device=self.dev)
    def launch(self,k,n,args):wp.launch(k,dim=n,inputs=args,device=self.dev)
    def render(self,n,groups,optics,cam):
        start=720+48*((n-720)//48)
        if self.photo!=start:
            with np.load(self.scene/f'pose{start:04d}.npz',allow_pickle=False) as a:
                self.view=a['views'];self.mats=a['mats'];self.vis=a['vis'];self.anchor=a['anchor']
            self.photo=start
        local=n-start;first=8*local
        views=self.view[first:first+8]
        c=self.up(views,wp.vec3)
        timing=(self.clock[n]-n)/50.
        assert np.max(np.abs(timing-(np.arange(8)-3.5)*.001))<1.e-6
        time=self.up(timing.astype('f4'),wp.float32)
        focus=float(cam['focus']);aperture=float(cam['lens_radius'])
        self.acc.zero_();self.stats.zero_();self.count.zero_()
        self.launch(drops.shower,RAIN,[(n-800)/50.,c,self.count,*self.cloud])
        rain=int(self.count.numpy()[0])
        assert 5<rain<RAIN
        buffers=[];counts=[0,0,rain]
        def load(arrays,num,kind):
            weight=wp.zeros(num,dtype=wp.float32,device=self.dev)
            self.launch(drops.power,num,[arrays[0],arrays[2],arrays[3],c,self.lamps,1819,kind,focus,weight])
            buffers.append((arrays,weight,kind,num))
        load(self.cloud,rain,2)
        for data,(dia,seeds) in zip(groups,optics):
            offsets,p,v,active,ext,phase,age,life,vol,*_=data
            sl=slice(offsets[n],offsets[n+1]);ii=active[sl]
            for kind in (0,1):
                sel=np.flatnonzero(phase[ii]==kind)
                a=ii[sel];counts[kind]+=len(a)
                # Lit facets are a sample of existing packet volume, not new water.
                importance=np.sqrt(vol[a]/np.float32(.00019)).clip(.16,1.8)
                props=np.column_stack((dia[a],age[sl][sel],life[a],importance)).astype('f4')
                arr=[self.up(p[sl][sel],wp.vec3),self.up(v[sl][sel],wp.vec3),self.up(props,wp.vec4),self.up(seeds[a],wp.int32)]
                load(arr,len(a),kind)
        for m,view in enumerate(views):
            camera=self.up(view,wp.vec3)
            transform=self.up(self.mats[first+m],wp.mat44)
            self.launch(field.pavement,CHIP,[self.road.id,camera,self.z])
            delta=self.anchor[local]-view[0];depth=delta@view[3]
            xr=np.abs(delta@view[1]);yr=np.abs(delta@view[2])
            keep=self.vis[local]&(depth>-9)&(xr<9+(depth+9)*960/view[4,0])&(yr<9+(depth+9)*540/view[4,0])
            for which in np.flatnonzero(keep):
                vertices,ids,faces,xy=self.car[which]
                self.launch(field.project,vertices.size,[vertices,ids,transform,camera,xy])
                self.launch(field.raster,faces.size//3,[xy,faces,self.z])
            for a,w,kind,num in buffers:
                self.launch(drops.expose,num,[a[0],a[1],a[2],w,a[3],c,time,self.z,m,kind,focus,aperture,(n-800)/50.,self.acc,self.stats])
        stats=self.stats.numpy().tolist()
        highlights=self.acc.numpy()
        assert np.isfinite(highlights).all() and (highlights>=0).all() and min(stats[:3])>0 and sum(stats[3:])>0,(n,stats)
        return highlights,dict(frame=n,counts=counts,visible_subsamples=stats[:3],partially_or_fully_occluded=stats[3:],
             shutter_s=.008,subsamples=8,focus_m=focus,lens_radius_m=aperture,view_sha256=hashbytes(views.tobytes()),glint_sha256=hashbytes(highlights.tobytes()))

def shade(op,cov,acc,ev):
    # Retain the dense core. Recover the narrower contributions of exactly
    # the same parcels without applying their extinction a second time.
    trans,air=airborne(None,op,ev,cov,'rainwake',layers=True)
    mist,fan,fine,glint,phase,young,light,near,thread=np.moveaxis(op,-1,0)
    mass=mist+fan
    fibre=np.clip((fine-mist)/(.38+mist),-.82,1.45)
    rim=np.clip((glint-fan)/(.28+fan),-.88,1.6)
    directed=np.clip((thread-mass)/(.51+mass),-.92,2.4)
    envelope=uniform_filter(mass,9)
    crease=np.clip((mass-envelope)/(.22+envelope),-.7,.72)
    edge=mass/(.074+mass)
    illumination=np.clip((phase-mist)/(.55+mist),-.36,.36)
    ratio=(.064*fibre+.083*rim+.052*directed+.11*crease+.27*illumination)*edge
    air*=np.maximum(.68,1.+ratio)[:,:,None]
    # Bright returns from individual facets are desaturated reflections of
    # the circuit lamps. Compress only the additional specular response.
    fan_l,mist_l,rain_l=np.moveaxis(acc,-1,0)
    veil=.28+.72*np.sqrt(trans)
    sparkle=veil*(fan_l*1.04+mist_l*1.1)
    rain=rain_l*(.72+.28*trans)
    luminous=1.42*(1.-np.exp(-(sparkle+rain)/1.42))
    air+=luminous[:,:,None]*np.array([.972,1.,1.038],dtype='f4')/ev
    assert np.isfinite(air).all() and air.min()>=0
    return trans,air,dict(specular_pixels=int((sparkle>.028).sum()),rain_pixels=int((rain>.015).sum()),
        p999_added=float(np.percentile(luminous,99.9)),mean_added=float(luminous.mean()))

def develop(groups,optics,checks,device):
    frames=opts['frames'];pilot=opts['preview']
    code=sources()
    if not pilot:
        base=jobs/opts['approved_test']
        assert read(base/'result.json')['ok'] and read(base/'return/sensor.json')['code']==code
    original={};motion={};matched={}
    for group in ('primary','traffic'):
        motion[group]={int(r['frame']):r['trajectory_sha256'] for r in csvrows(out/(group+'-frames.csv'))}
    for i in range(5):
        root=jobs/(opts['base']+'-'+str(i));assert read(root/'result.json')['ok']
        meta=read(root/'return/optical.json');assert meta['source']==checks
        for rec in meta['frames']:
            n=rec['frame'];original[n]=(root/'fields'/f'{n:06d}.npz',rec)
        for group in motion:
            for rec in csvrows(root/'return'/(group+'-frames.csv')):
                n=int(rec['frame'])
                if n in motion[group]:
                    assert rec['trajectory_sha256']==motion[group][n],(group,n)
                    matched.setdefault(n,[]).append(group)
    assert all(len(matched[n])==2 for n in frames)
    print('VERIFIED matching v14 trajectories',len(frames),flush=True)
    rows=csvrows(jobs/'nybhwetfilm03/return/frames.csv')
    cameras=csvrows(Path('setup/targets/cameras.csv'))
    traces={};lamps={}
    for n in frames:
        row=rows[n]
        assert row['shot']=='S4' and int(row['frame'])==n and int(cameras[n]['frame'])==n
        w=row['worker'];l=row['lamp_worker']
        if w not in traces:traces[w]=trace_of(jobs/w)
        if l and l not in lamps:lamps[l]=load_manifest(jobs/l)
    local=Path('/tmp')/(job.name+'-optics');local.mkdir()
    exe=compile_sensor(local); sensor=job/'sensor';sensor.mkdir()
    engine=Visibility(device)
    def finish(acc,record):
        n=record['frame'];row=rows[n];ev=float(row['exposure'])
        assert ev==frames_for(n,1920,32,False)[-1]
        path,source=original[n]
        assert sum(record['counts'][:2])==sum(source['active'])
        raw=path.read_bytes();assert hashbytes(raw)==source['sha256']
        with np.load(io.BytesIO(raw),allow_pickle=False) as a:
            op=a['optical'].astype('f4');cov=a['coverage'].astype('f4')*.125
        trans,scattered,info=shade(op,cov,acc,ev)
        record.update(info,exposure=ev,field_sha256=source['sha256'],motion={g:motion[g][n] for g in motion})
        frame=traces[row['worker']][n];samples=frame['samples']
        assert len(samples)==8 and all(s['converged'] for s in samples)
        def light(h):
            l=row['lamp_worker']
            if l:combine(jobs/l,lamps[l],h,n,record,samples)
            return h
        def save(label,h):
            assert h.shape==(1080,1920,3) and h.dtype==np.float32 and np.isfinite(h).all()
            rgb=sp.check_output([exe,'expose',str(n),str(ev)],input=h.tobytes())
            assert len(rgb)==1920*1080*3
            record[label+'_sha256']=hashbytes(rgb)
            if label=='dry':assert record['dry_sha256']==idx[n]['rgb_sha256']
            im=Image.frombytes('RGB',(1920,1080),rgb)
            if pilot:
                if label=='wet' or (label=='air' and n in (883,947)):
                    im.save(out/(label+str(n)+'.jpg'),quality=98,subsampling=0)
            else:im.save(sensor/(label+str(n)+'.png'),compress_level=1)
        save('air',scattered)
        dryfile=jobs/row['reference_worker']/'evidence'/f'{n:06d}.npy'
        drybytes=dryfile.read_bytes()
        assert hashbytes(drybytes)==row['reference_hdr_sha256']==idx[n]['hdr_sha256']
        dry=np.load(io.BytesIO(drybytes),allow_pickle=False)
        record['dry_hdr_sha256']=row['reference_hdr_sha256']
        if n>=850 or pilot:
            blob=(jobs/row['radiance_file']).read_bytes();assert hashbytes(blob)==row['hdr_sha256']
            wet=np.load(io.BytesIO(blob),allow_pickle=False)
            film=resolve_film(expose(wet,dry,ev,'rain'),wet,dry,cov[:,:,0],cov[:,:,1],ev,'S4')
            record['wet_hdr_sha256']=row['hdr_sha256']
            save('wet',light(film)*trans[:,:,None]+scattered)
        if n<=912:save('dry',light(dry))
        return record
    summary=dict(code=code,device=device.info,heads=1819,lamps_sha256=engine.lamp_sha,vehicle_triangles=engine.triangles,
       source=opts['base'],world_rain_candidates=RAIN,frames=[],populations=['coarse spray','mist','falling rain'],
       method='Original 240 Hz trajectories matched by frame hash. 3D falling rain uses prescribed wind and size-dependent terminal velocity. Lit glints modelled from lamp geometry with no shadow rays; car/road depth at 8 shutter times. Per-frame linear OVRTX input, original C++ camera once per output. Not CFD or measured weather.')
    def commit(rec):
        summary['frames'].append(rec)
        n=rec['frame']
        (sensor/f'{n}.json').write_text(json.dumps(rec))
        print('SAVED SENSOR',n,rec['specular_pixels'],rec['rain_pixels'],rec['mean_added'],flush=True)
        if n==frames[0] or len(summary['frames'])%8==0:
            print('KEEP sensor through',n,flush=True)
    first=frames[0]
    rec=finish(*engine.render(first,groups,optics,cameras[first]))
    assert rec['specular_pixels']>20 and rec['rain_pixels']>20,rec
    commit(rec)
    print('FIRST UNIT PASS',first,rec['visible_subsamples'],rec['partially_or_fully_occluded'],flush=True)
    pending=deque()
    with ThreadPoolExecutor(5) as pool:
        for n in frames[1:]:
            pending.append(pool.submit(finish,*engine.render(n,groups,optics,cameras[n])))
            if len(pending)>=6:commit(pending.popleft().result())
        while pending:commit(pending.popleft().result())
    assert [r['frame'] for r in summary['frames']]==frames
    (out/'sensor.json').write_text(json.dumps(summary,indent=2))
    print('VERIFIED in-worker exposure',len(frames),flush=True)
