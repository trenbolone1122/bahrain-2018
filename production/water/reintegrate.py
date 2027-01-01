"""Check the packed launch conditions, optionally re-integrate the archived probes.

Run from this repository with the separate simulation ZIP. The default uses
NumPy only. --device cpu and --device cuda:0 require Warp 1.19.0. These checks
run the trajectory kernel, not the vehicle controller or OVRTX.
"""
import argparse, csv, hashlib, io, json, sys, zipfile
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT / x) for x in ('replay/r02','setup/warpfx/newwake','setup/warpfx')]

def release(base,ids,group,t0):
    # Source IDs address the original unfiltered emission array. The ZIP
    # retains its IDs, not a new zero-based sequence for this excerpt.
    ids=ids.astype('i8')
    parent=ids//8;lane=ids%4;fine=lane>0
    assert np.all(((ids//4)%2)==int(group=='traffic'))
    row=np.searchsorted(base['emission_ids'],parent)
    assert np.array_equal(base['emission_ids'][row],parent)
    mist=base['emission_kind'][row]==1
    assert np.all(~fine|mist)
    def hashed(index):
        v=(parent*1664525+1013904223+lane*2654435761+index*6326231)&0xffffffff
        v=((v^(v>>16))*2246822519)&0xffffffff
        return ((v^(v>>13))&0xffffff)/16777216.
    core=base['diameter_m'][row]
    ratio=np.asarray([1.,.37,.205,.115])[lane]
    d=np.where(fine,np.maximum(.000033,core*ratio*(.82+.36*hashed(1))),core).astype('f4')
    eddy=base['eddy'][row].copy()
    for k in range(2):eddy[fine,k]=(.54*eddy[:,k]+.46*(2.*hashed(2+k)-1.))[fine]
    eddy[fine,2]=(eddy[:,2]+(hashed(4)-.5)*4.6)[fine]
    props=np.column_stack([base['birth_s'][row]-t0,base['lifetime_s'][row],d,base['depth_mm'][row]]).astype('f4')
    parts=[base[k][row] for k in ('launch_position','launch_velocity')]+[props]
    parts.extend(base[k][row] for k in ('axis','normal','flow'))
    parts.append(eddy)
    return parts,(base['packet_l'][row]/np.where(mist,4,1)).astype('f4')

def integrator(device):
    import sideflow
    from solve import WakePass
    from spray import WarpPass
    with np.load(ROOT/'setup/targets/road.npz',allow_pickle=False) as data:
        p,tri=data['points'],data['indices']
    if device=='cuda:0':
        solver=sideflow.Rerun(p,tri)
    elif device=='cpu':
        class HostCheck(WakePass):
            def __init__(self):
                WarpPass.__init__(self,'cpu',p,tri)
                self.wake=sideflow
        solver=HostCheck()
    else:raise ValueError('Set --device cpu or --device cuda:0')
    assert bool(solver.info['is_cuda'])==(device=='cuda:0')
    assert solver.info['warp_version']=='1.19.0' and len(tri)==53544
    return solver

def run(path,device):
    check=integrator(device) if device else None
    report={'mode':device or 'inputs-only','rows':0,'groups':[],
            'kernel_sha256':hashlib.sha256((ROOT/'replay/r02/sideflow.py').read_bytes()).hexdigest()}
    if check:report['device']=check.info
    with zipfile.ZipFile(path) as z:
        rows=list(csv.DictReader(io.StringIO(z.read('frames.csv').decode())))
        assert [int(r['clip_frame']) for r in rows]==list(range(56,320))
        clock=np.array([float(r['race_s']) for r in rows])
        t0=json.loads(z.read('summary.json'))['film']['start_s']
        def arrays(name):
            with np.load(io.BytesIO(z.read(name)),allow_pickle=False) as f:return {k:f[k] for k in f.files}
        saved=arrays('examples/centre-samples.npz')
        assert np.array_equal(saved['frame'],np.arange(56,320))
        for group in ('primary','traffic'):
            base=arrays('launch/'+group+'.npz')
            for view,cols in (('side',slice(0,104)),('onboard',slice(104,None))):
                def field(name):return saved[group+'_'+name][cols]
                timeline=clock[cols]-t0
                ids,inverse=np.unique(field('id').ravel(),return_inverse=True)
                idx=inverse.reshape(field('id').shape)
                launch,weight=release(base,ids,group,t0)
                assert np.array_equal(weight[idx],field('litres'))
                assert np.array_equal(launch[2][idx,2],field('diameter'))
                age=(timeline[:,None]-launch[2][idx,0].astype('f8')).astype('f4').clip(0)
                assert np.allclose(age,field('age'),rtol=0,atol=2.e-6)
                sample=dict(view=view,group=group,unique=int(len(ids)),observations=int(idx.size))
                if check:
                    first,count,impact,pos,vel=check.integrate(timeline,launch)
                    offsets=np.arange(len(timeline))[:,None]-first[idx]
                    live=(offsets>=0)&(offsets<count[idx])
                    sample['absent']=int(np.count_nonzero(~live))
                    a,b=idx[live],offsets[live]
                    for field_key,units,array in [('p','m',pos),('v','m_s',vel)]:
                        error=np.linalg.norm(array[a,b]-field(field_key)[live],axis=1)
                        assert np.isfinite(error).all()
                        sample['max_'+units]=float(error.max())
                        sample['p99_'+units]=float(np.percentile(error,99))
                report['groups'].append(sample);report['rows']+=idx.size
                print('PROBE',sample,flush=True)
    assert report['rows']==67584
    return report

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('archive',type=Path)
    ap.add_argument('--device',choices=['cpu','cuda:0'])
    ap.add_argument('--out',type=Path)
    opt=ap.parse_args()
    result=run(opt.archive,opt.device)
    if opt.out:
        with opt.out.open('x') as f:json.dump(result,f,indent=2,allow_nan=False)
    print(json.dumps(result))
