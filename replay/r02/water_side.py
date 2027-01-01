"""Independent side-pan shards. Restart each packet from its own true birth.

Sub-packet quadrature for atomisation: a core and a fine spray spectrum,
not extra emitted water. Model assumptions, not measured droplet spectra.
"""
import json,os,hashlib,shutil,csv
from pathlib import Path
import numpy as np
from sideflow import Rerun, digest, read
import plume_field

job=Path(os.environ['BH_JOB']); jobs=job.parent; out=job/'return'
opts=read(job/'options.json'); frames=opts['frames']
lo,hi=frames[0],frames[-1]
if opts.get('full'):
    assert opts['native'] and frames==list(range(lo,hi+1)) and 0<=lo<=hi<(439 if opts['view']=='ride' else 1061)
    with np.load(jobs/opts['scene']/'camera.npz',allow_pickle=False) as a:full_clock=a['time']
else:assert (frames==list(range(lo,hi+1)) or (opts.get('lit') and opts.get('preview') and frames==sorted(set(frames)))) and 800<=lo<=hi<960
road=np.load('setup/targets/road.npz',allow_pickle=False)
device=Rerun(road['points'],road['indices'])
film=jobs/'filmwake02/fx/displacement.npz'
film_sha=digest(film)
with np.load(film,allow_pickle=False) as a: t0=a['time'][0]
results=[];checks={};reports=[];optics=[]
def solve(group):
    parent=jobs/('nybh'+group+'01')
    assert read(parent/'result.json')['ok']
    rec=read(parent/'return/provenance.json')
    assert rec['water_sha256']==film_sha and rec['group']==group
    path=Path('/tmp')/(job.name+group+'.npz')
    shutil.copyfile(parent/'fx/droplets.npz',path)
    signature=digest(path); assert signature==rec['raw_sha256']
    checks[parent.name]=signature
    with np.load(path,allow_pickle=False) as a:
        sec=a['t']-t0
        if opts.get('full'):
            if opts['view']=='ride':sec=full_clock-t0
            else:assert np.max(np.abs((sec[:1061]+t0)-full_clock))<1.e-7
        birth=a['birth_s']-t0;life=a['lifetime_s']
        take=np.flatnonzero((birth<=sec[hi]+.011)&(birth+life>=sec[lo]-.011))
        b={k:a[k][take] for k in ['packet_l','emission_kind','diameter_m','depth_mm','launch_position','launch_velocity','axis','normal','flow','eddy','first','emitter']}
        if opts.get('view')=='ride':
            b['first']=np.searchsorted(sec.astype('f4'),birth[take].astype('f4')).astype('i4')
    # The same source ID always has the same four integration samples, even
    # in a neighbour's pre-roll. Preserve momentum, time and total litres.
    mist=b['emission_kind']==1
    reps=np.where(mist,4,1)
    j=np.repeat(np.arange(len(take)),reps)
    lane=np.arange(len(j))-np.repeat(np.cumsum(reps)-reps,reps)
    weight=(b['packet_l'][j]/reps[j]).astype('f4')
    assert np.array_equal(np.add.reduceat(weight,np.cumsum(reps)-reps),b['packet_l'])
    ids=take[j]
    def hashed(q):
        a=(ids*1664525+1013904223+lane*2654435761+q*6326231)&0xffffffff
        a=((a^(a>>16))*2246822519)&0xffffffff
        return ((a^(a>>13))&0xffffff)/16777216.
    dia0=b['diameter_m'][j]
    fine=lane>0
    # Keep one ballistic core and the coarse tyre fans. Sample smaller
    # daughter-drop sizes in the dispersed share of the original mist.
    ratio=np.array([1.,.37,.205,.115])[lane]
    diameter=np.where(fine,np.maximum(.000033,dia0*ratio*(.82+.36*hashed(1))),dia0).astype('f4')
    eddy=b['eddy'][j].copy()
    for k in range(2):
        eddy[fine,k]=(.54*eddy[:,k]+.46*(2.*hashed(2+k)-1.))[fine]
    eddy[fine,2]=(eddy[:,2]+(hashed(4)-.5)*4.6)[fine]
    props=np.column_stack((birth[ids],life[ids],diameter,b['depth_mm'][j])).astype('f4')
    release=[b[k][j] for k in ('launch_position','launch_velocity')]+[props]+[b[k][j] for k in ('axis','normal','flow')]+[eddy]
    probe=np.linspace(0,len(j)-1,2048,dtype=int)
    batch=[x[probe] for x in release]
    first_test=device.integrate(sec,batch)
    repeat=device.integrate(sec,batch)
    assert all(np.isfinite(x).all() and np.array_equal(x,y) for x,y in zip(first_test,repeat))
    assert first_test[1].sum()>0 and np.array_equal(first_test[0],b['first'][j[probe]])
    print('FIRST UNIT PASS',group,device.info,2048,int(first_test[1].sum()),flush=True)
    first,count,impact,pos,vel=device.integrate(sec,release)
    assert np.array_equal(first,b['first'][j]) and np.array_equal(count[probe],first_test[1])
    assert np.isfinite(pos).all() and np.isfinite(vel).all() and np.isfinite(impact).all()
    lifetime=np.where(impact>0.,impact,props[:,1])
    phase=b['emission_kind'][j]; ext=(.003*weight/diameter).astype('f4')
    spans=np.zeros(len(sec)+1,'i8'); active=[]; points=[]; speeds=[]; ages=[]
    stats=[]
    for n in frames:
        ii=np.flatnonzero((first<=n)&(first+count>n)).astype('i4')
        step=n-first[ii]; xyz=pos[ii,step]; v=vel[ii,step]
        age=(sec[n]-props[ii,0].astype('f8')).astype('f4')
        assert len(ii)>0 and age.min()>-1.e-5 and (age-lifetime[ii]).max()<1.e-5
        active.append(ii);points.append(xyz);speeds.append(v);ages.append(age.clip(0))
        spans[n+1]=len(ii)
        h=((xyz-release[0][ii])*release[4][ii]).sum(1)
        finger=hashlib.sha256(ids[ii].tobytes()+lane[ii].tobytes()+xyz.tobytes()+v.tobytes()).hexdigest()
        stats.append([n,len(ii),int(phase[ii].sum()),float(weight[ii].sum(dtype='f8')),float(np.percentile(h,95)),float(np.linalg.norm(v,axis=1).mean()),finger])
    with (out/(group+'-frames.csv')).open('w') as f:
        w=csv.writer(f);w.writerow(['frame','active_samples','mist_samples','live_litres','height_p95_m','mean_speed_m_s','trajectory_sha256']);w.writerows(stats)
    # Distinguish distinct parent births from overlapping pre-roll.
    np.savez_compressed(out/(group+'-births.npz'),source_id=take,packet_l=b['packet_l'],emitter=b['emitter'],samples=reps.astype('u1'),birth_s=birth[take]+t0)
    m=min(16,len(frames)//2)
    ii=np.linspace(0,len(active[m])-1,4096,dtype=int);mid=active[m][ii]
    np.savez_compressed(out/(group+'-check.npz'),frame=frames[m],source_id=ids[mid],sample=lane[mid],position=points[m][ii],velocity=speeds[m][ii],diameter_m=diameter[mid],litres=weight[mid],age_s=ages[m][ii])
    if opts.get('lit') or opts.get('native'):
        optics.append((diameter,(8*ids+lane+(4 if group=='traffic' else 0)).astype('i4')))
    reports.append(dict(group=group,launch_source=parent.name,raw_sha256=signature,parent_packets=len(take),samples=len(j),represented_l=float(weight.sum(dtype='f8')),max_packet_error_l=0.,impact_count_including_preroll=int((impact>0).sum()),active_samples=sum(map(len,active)),probe=2048,repeat_bitwise=True))
    print('VERIFIED CUDA WATER',group,len(take),len(j),sum(map(len,active)),flush=True)
    results.append((np.cumsum(spans),np.concatenate(points),np.concatenate(speeds),np.concatenate(active),ext,phase,np.concatenate(ages),lifetime,weight,release[0],release[3],release[4],release[5]))
for group in ('primary','traffic'):solve(group)
report=dict(device=device.info,frames=frames,hz=240,water_sha256=film_sha,groups=reports,solver_sha256=digest(Path(__file__)),method='Each coarse fan retained. Original mist mass divided equally across four trajectory samples: original core plus three assumed finer diameter bands and correlated eddies. Original birth, velocity, lifetime, carrier flow, road mesh and impact rule. Reconstructed motion; not measured water or CFD. Pre-roll overlaps: deduplicate by group and source_id.')
(out/'water.json').write_text(json.dumps(report,indent=2))
print('KEEP solved through',hi,flush=True)
if opts.get('full'):
    from full_cache import export
    export(results,optics,device)
elif opts.get('native'):
    from native_cache import export
    export(results,optics,device)
elif opts.get('lit'):
    from lit_water import develop
    develop(results,optics,checks,device)
else:plume_field.main((results,checks))
