"""Read the existing solver caches, not the camera image. No new simulation.

The archive includes every active ID at every wet frame centre. Keep the
stable emitter and sample lanes, and count the separate storm seeds separately.
Requires Python 3.11+ and NumPy. All NPZ readers disallow object arrays.
"""
from pathlib import Path
import argparse, csv, hashlib, io, json, zipfile
import numpy as np

RANGES=(('side','bhxwater21-2',856,960,0,-800),
        ('onboard','bhxwater21-3',0,160,1114,160))
GROUPS=('primary','traffic')

def read(p):return json.loads(p.read_text())
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def dump(o):return json.dumps(o,indent=2,allow_nan=False,ensure_ascii=True)+'\n'
def csvdata(rows):
    f=io.StringIO()
    w=csv.DictWriter(f,list(rows[0]),lineterminator='\n')
    w.writeheader();w.writerows(rows)
    return f.getvalue()
def putarray(z,path,**arrays):
    buf=io.BytesIO()
    np.savez_compressed(buf,**arrays)
    z.writestr(path,buf.getbuffer(),compress_type=zipfile.ZIP_STORED)
def delta(ids):
    out=ids.astype('<i4',copy=True)
    if len(out)>1:out[1:]=np.diff(out)
    return out
def changes(current,previous):
    return (delta(np.setdiff1d(current,previous,assume_unique=True)),
            delta(np.setdiff1d(previous,current,assume_unique=True)))
def sha_vector(x):return hashlib.sha256(x.astype('<i4',copy=False).tobytes()).hexdigest()
def dist(x):
    return dict(min=int(min(x)),mean=float(np.mean(x)),median=float(np.median(x)),peak=int(max(x)),observations=int(sum(x)))
def smoke(p):
    r=read(p/'result.json')
    assert r['ok'] and r['name']==p.name,p
    return r
def details(z,root,folder):
    for name in ('provenance.json','spray.json','wake_probe.json'):
        z.write(root/'return'/name,folder+name)

def inspect(jobs,output):
    film=jobs/'filmwake02'/'fx'
    physics=read(film/'displacement-verified.json')
    assert physics['ok'] and physics['sha256']==sha(film/'displacement.npz')
    check=read(film/'cuda.json')
    assert check['is_cuda'] and check['ok']
    with np.load(film/'displacement.npz',allow_pickle=False) as d:
        assert np.array_equal(d['swept_l']-d['ridge_l'],d['airborne_l'])
        car=d['car'];wheel=d['wheel'];clock=d['time']
        assert len(clock)==2719 and np.allclose(np.diff(clock),1/120)
        summary={'film':dict(hz=120,cars=car.tolist(),corners=wheel.tolist(),samples=len(clock),
            start_s=float(clock[0]),end_s=float(clock[-1]),sha256=physics['sha256'],
            **{k:float(d[k].sum(dtype='f8')) for k in ('available_l','swept_l','ridge_l','airborne_l')}),
            'base_launch':{},'cache':{},'views':{}}
        ledger=[]
        for i,c in enumerate(car):
            for w,label in enumerate(wheel):
                ledger.append(dict(car=int(c),wheel=str(label),group=GROUPS[int(i>=4)],
                    **{k:float(d[k][:,i,w].sum(dtype='f8')) for k in ('available_l','swept_l','ridge_l','airborne_l')},
                    peak_available_depth_mm=float(d['depth_mm'][:,i,w].max())))
    assert len(ledger)==56
    counts=[];stats=[];parents={};total=0
    archive=output/'Bahrain-2018-Water-Simulation.zip'
    with zipfile.ZipFile(archive,'x',compression=zipfile.ZIP_DEFLATED,compresslevel=6,allowZip64=True) as z:
        for name in ('displacement.npz','displacement-verified.json','cuda.json'):
            z.write(film/name,'upstream/film/'+name)
        z.writestr('upstream/wheel-budget.csv',csvdata(ledger))
        for group in GROUPS:
            p=jobs/('nybh'+group+'01');smoke(p)
            origin=read(p/'return/provenance.json');base=read(p/'return/spray.json')
            assert base['status']=='PASS' and base['is_cuda'] and base['integrated_hz']==240
            assert all(base['checks'].values()) and physics['sha256']==origin['water_sha256']
            assert abs(base['water']['represented_l']-physics[group]['airborne_l'])<1.e-5
            summaries={k:base[k] for k in ('emitted','seed','warp_version','device_name','integrated_hz',
                'ground_hits','sampled_particles','order','triangle_count','frames')}
            summaries.update({k:base['water'][k] for k in ('represented_l','missed_intervals','fan_l','mist_l')})
            summary['base_launch'][group]=summaries
            details(z,p,'upstream/'+group+'/')
            if group=='primary':z.write(p/'return/contacts.json','upstream/primary/contacts.json')
            parents[group]=np.zeros(base['emitted'],dtype=bool)
            total=max(total,8*base['emitted'])
        print('PASS input volumes and two launch caches',summary['film'],flush=True)
        all_spray=np.zeros(total,dtype=bool)
        rain_sets=[];all_launch={};perwheel=[];snapshots=[]
        for view,key,lo,stop,ref,disp in RANGES:
            p=jobs/key;smoke(p)
            r=p/'return';world=read(r/'world.json');water=read(r/'water.json')
            assert world['device']['is_cuda'] and water['device']['is_cuda']
            assert world['hz']==water['hz']==240 and water['water_sha256']==physics['sha256']
            assert world['view']==('ride' if view=='onboard' else 'live')
            index={x['frame']:x for x in world['frames']}
            assert all(i in index for i in range(lo,stop))
            selected=[index[i] for i in range(lo,stop)]
            span='cache/'+view+'/'
            z.write(r/'water.json',span+'water.json')
            z.writestr(span+'selected-world.json',dump(dict(world,frames=selected)))
            summary['cache'][view]=dict(device=water['device'],first=water['frames'][0],last=water['frames'][-1],
                hz=water['hz'],groups=water['groups'],world_sha256=sha(r/'world.json'),
                solver_sha256=water['solver_sha256'],export_sha256=world['solver'],shower_sha256=world['shower'])
            src={};active={};columns={}
            for g,group in enumerate(GROUPS):
                with (r/(group+'-frames.csv')).open() as f:src[group]={int(s['frame']):s for s in csv.DictReader(f)}
                with np.load(r/(group+'-births.npz'),allow_pickle=False) as t:birth={k:t[k] for k in t.files}
                orig=read(jobs/('nybh'+group+'01')/'return/provenance.json')
                rep=next(x for x in water['groups'] if x['group']==group)
                assert rep['raw_sha256']==orig['raw_sha256'] and rep['repeat_bitwise'] and rep['probe']==2048
                assert len(birth['source_id'])==rep['parent_packets'] and int(birth['samples'].sum())==rep['samples']
                assert np.all(np.isin(birth['samples'],(1,4))) and np.all(np.diff(birth['source_id'])>0)
                lut=np.zeros(len(parents[group]),'f4');lut[birth['source_id']]=birth['packet_l']/birth['samples']
                mask=np.zeros(len(lut),'u1');mask[birth['source_id']]=birth['samples']
                active[group]=(lut,mask)
                columns[group]=birth
            seen=np.zeros(total,dtype=bool)
            old=np.zeros(0,'i4');oldrain=old.copy();rain_adds=[];rows=[]
            for n in range(lo,stop):
                manifest=index[n];f=p/'samples'/f'{n:04d}.npz';buf=f.read_bytes()
                assert hashlib.sha256(buf).hexdigest()==manifest['sha256'],(view,n)
                with np.load(io.BytesIO(buf),allow_pickle=False) as t:
                    q={k:t[k] for k in t.files}
                ids=q['id'];kind=q['kind'];rain=q['rain_id'];litres=q['litres']
                assert ids.dtype==np.int32 and ids.min()>=0 and ids.max()<total
                assert np.all(np.diff(rain)>0) and len(rain)>0
                assert np.all(np.isfinite(q['p'])) and np.all(np.isfinite(q['v']))
                assert np.all(q['diameter']>0) and np.all(q['rain_d']>0)
                assert np.all(q['age']>=0) and np.max(q['age']-q['lifetime'])<1.e-5
                fan=int((kind==0).sum());mist=int((kind==1).sum())
                assert [fan,mist,len(rain)]==manifest['counts'] and fan+mist==len(ids)
                assert abs(litres.sum(dtype='f8')-manifest['litres'])<1.e-8
                t=n+disp
                assert t in range(56,320)
                un=np.sort(ids);assert np.all(np.diff(un)>0)
                plus,minus=changes(un,old);rp,rm=changes(rain,oldrain)
                putarray(z,'membership/%03d.npz'%t,add=plus,remove=minus,rain_add=rp,rain_remove=rm)
                rain_adds.append(np.cumsum(rp,dtype='i4'))
                seen[ids]=True
                old=un;oldrain=rain
                rec=dict(clip_frame=t,video_s=t/50.,view=view,source_frame=n+ref,stage_frame=n,
                    race_s=manifest['time'],tyre_fan=fan,tyre_mist=mist,tyre_total=len(ids),rain=len(rain),
                    combined=len(ids)+len(rain),active_l=manifest['litres'],
                    fan_l=float(litres[kind==0].sum(dtype='f8')),mist_l=float(litres[kind==1].sum(dtype='f8')),
                    min_diameter_mm=float(q['diameter'].min())*1000,max_diameter_mm=float(q['diameter'].max())*1000,
                    min_rain_mm=float(q['rain_d'].min())*1000,max_rain_mm=float(q['rain_d'].max())*1000,
                    min_fall_m_s=-float(q['rain_v'][:,2].max()),max_fall_m_s=-float(q['rain_v'][:,2].min()),
                    tyre_ids_sha256=sha_vector(un),rain_ids_sha256=sha_vector(rain),world_sha256=manifest['sha256'])
                snap={'frame':np.int32(t)}
                for g,group in enumerate(GROUPS):
                    which=np.flatnonzero(((ids>>2)&1)==g)
                    samples=ids[which];parent=(samples>>3).astype('<i8');lane=(samples&3).astype('<i8')
                    lut,mask=active[group]
                    assert np.all(mask[parent]>lane) and np.array_equal(litres[which],lut[parent])
                    assert np.array_equal(kind[which],(mask[parent]==4).astype(kind.dtype))
                    row=src[group][n]
                    assert len(which)==int(row['active_samples']) and int(kind[which].sum())==int(row['mist_samples'])
                    h=hashlib.sha256()
                    for a in (parent,lane,q['p'][which],q['v'][which]):h.update(a.tobytes())
                    assert h.hexdigest()==row['trajectory_sha256']==manifest['motion'][group],(group,n)
                    assert abs(litres[which].sum(dtype='f8')-float(row['live_litres']))<1.e-8
                    for k in ('active_samples','mist_samples','live_litres','height_p95_m','mean_speed_m_s','trajectory_sha256'):
                        rec[group+'_'+k]=row[k]
                    picked=which[np.linspace(0,len(which)-1,128,dtype=int)]
                    for k in ('id','p','v','kind','diameter','litres','age','lifetime','extinction'):
                        snap[group+'_'+k]=q[k][picked]
                chosen=np.linspace(0,len(rain)-1,64,dtype=int)
                for k in ('rain_id','rain_p','rain_v','rain_d'):snap[k]=q[k][chosen]
                snapshots.append(snap);rows.append(rec)
                if n==lo or len(rows)%32==0:print('PASS',view,n,len(rows),manifest['counts'],flush=True)
            counts.extend(rows)
            unique_rain=np.unique(np.concatenate(rain_adds));rain_sets.append(unique_rain)
            s={key:dist([row[key] for row in rows]) for key in ('tyre_fan','tyre_mist','tyre_total','rain','combined')}
            peak=max(rows,key=lambda x:x['combined'])
            s.update(clip_frames=[rows[0]['clip_frame'],rows[-1]['clip_frame']],frames=len(rows),race_s=[rows[0]['race_s'],rows[-1]['race_s']],
                peak_combined_frame=peak['clip_frame'],unique_rain_seeds=len(unique_rain),unique_spray=int(seen.sum()),
                unique_parents=0,represented_active_sample_l=0.,groups={})
            for g,group in enumerate(GROUPS):
                codes=seen.reshape(-1,8)[:len(parents[group]),4*g:4*g+4]
                pick=np.any(codes,axis=1);parents[group]|=pick
                col=columns[group];ix=col['source_id'];use=pick[ix]
                assert int(use.sum())==int(pick.sum())
                sizes=col['samples'][use];masses=col['packet_l'][use];emitters=col['emitter'][use]
                launches=codes[pick].sum(1)
                assert np.all(launches<=sizes)
                observed=masses.astype('f8')*launches/sizes
                s['unique_parents']+=len(launches);s['represented_active_sample_l']+=float(observed.sum())
                s['groups'][group]=dict(parents=len(launches),fan=int((sizes==1).sum()),mist=int((sizes==4).sum()),
                    trajectories=int(launches.sum()),fan_trajectories=int(launches[sizes==1].sum()),
                    mist_trajectories=int(launches[sizes==4].sum()),parent_l=float(masses.sum(dtype='f8')),
                    represented_active_sample_l=float(observed.sum()))
                for emitter in range(4*len(summary['base_launch'][group]['order'])):
                    hit=emitters==emitter
                    perwheel.append(dict(view=view,group=group,car=summary['base_launch'][group]['order'][emitter//4],
                        corner=str(wheel[emitter%4]),emitter=emitter,unique_parents=int(hit.sum()),
                        trajectories=int(launches[hit].sum()),parent_l=float(masses[hit].sum(dtype='f8')),
                        represented_active_sample_l=float(observed[hit].sum())))
            assert sum(a['trajectories'] for a in s['groups'].values())==s['unique_spray']
            all_spray|=seen;summary['views'][view]=s
            print('CHECKED',view,s['unique_spray'],s['unique_parents'],s['unique_rain_seeds'],flush=True)
        assert len(counts)==264 and [d['clip_frame'] for d in counts]==list(range(56,320))
        assert not np.intersect1d(*rain_sets,assume_unique=True).size
        summary['cut']=dict(wet_centres=len(counts),unique_spray=int(all_spray.sum()),
            unique_parents=int(sum(s.sum() for s in parents.values())),unique_rain_seeds=sum(map(len,rain_sets)),
            **{key:dist([row[key] for row in counts]) for key in ('tyre_fan','tyre_mist','tyre_total','rain','combined')})
        summary['cut']['peak_combined_frame']=max(counts,key=lambda x:x['combined'])['clip_frame']
        summary['cut']['peak_tyre_frame']=max(counts,key=lambda x:x['tyre_total'])['clip_frame']
        z.writestr('frames.csv',csvdata(counts));z.writestr('active-by-wheel.csv',csvdata(perwheel))
        putarray(z,'examples/centre-samples.npz',**{k:np.stack([s[k] for s in snapshots]) for k in snapshots[0]})
        for group,mask in parents.items():
            f=jobs/('nybh'+group+'01')/'fx/droplets.npz'
            prove=read(f.parents[1]/'return/provenance.json')
            assert f.stat().st_size==prove['raw_bytes'] and sha(f)==prove['raw_sha256']
            ids=np.flatnonzero(mask).astype('i4')
            with np.load(f,allow_pickle=False) as a:
                fields={k:a[k][ids] for k in ('emission_ids','source_interval','emitter','emission_kind','birth_s',
                    'lifetime_s','diameter_m','depth_mm','launch_position','launch_velocity','axis','normal','flow','eddy','packet_l')}
                assert np.array_equal(fields['emission_ids'],ids)
                assert a['car'].tolist()==summary['base_launch'][group]['order']
                fields.update(car=a['car'],wheel=a['wheel'])
            putarray(z,'launch/'+group+'.npz',**fields)
            print('CHECKED active launch records',group,len(ids),flush=True)
        z.writestr('summary.json',dump(summary))
    (output/'summary.json').write_text(dump(summary))
    print('VERIFIED',summary['cut'],archive.stat().st_size,flush=True)

if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--jobs',required=True,type=Path)
    cli.add_argument('--out',required=True,type=Path)
    a=cli.parse_args()
    a.out.mkdir(parents=True,exist_ok=True)
    inspect(a.jobs,a.out)
