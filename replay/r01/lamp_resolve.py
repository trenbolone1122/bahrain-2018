"""Recombine only OVRTX linear inputs, before the original camera response."""
import hashlib, json, os, tempfile
from pathlib import Path
import numpy as np

def load_manifest(worker):
    log=worker/'evidence/render.jsonl'
    events=[json.loads(x) for x in log.read_text().splitlines() if x.endswith('}')]
    assert any(e['event']=='host' and 'RTX PRO 6000' in e['devices'][0] for e in events)
    assert any(e['event']=='renderer' and e['enable_pathtracing'] and not e['enable_realtimepathtracing'] for e in events)
    assert any(e['event']=='open' and e['mode']=='PathTracing' and e['bounces']==0 and
               e['spp']==32 and e['aov']=='HdrColor' for e in events)
    assert any(e['event']=='first_frame_passed' for e in events)
    return {e['frame']:e for e in events if e['event']=='frame'}

def combine(worker,meta,hdr,n,rec,base_samples=None):
    event=meta[n]
    assert len(event['samples'])==8 and all(s['converged'] for s in event['samples'])
    if base_samples is not None:
        assert [s['t_s'] for s in event['samples']]==[s['t_s'] for s in base_samples]
    target=worker/'evidence'/f'{n:06d}.npz'
    assert hashlib.sha256(target.read_bytes()).hexdigest()==event['sha256']
    with np.load(target,allow_pickle=False) as z:
        assert np.array_equal(z['shape'],hdr.shape) and z['frame'].item()==n
        ids=z['indices']
        rgb=z['rgb']
    assert len(ids)==event['nonzero'] and np.all(np.diff(ids)>0)
    assert hdr.flags.c_contiguous and np.isfinite(rgb).all() and np.all(rgb>=0)
    assert len(ids)==0 or ids[0]>=0 and ids[-1]<hdr.shape[0]*hdr.shape[1]
    rec.update(lamp_worker=worker.name,lamp_sha256=event['sha256'],lamp_pixels=len(ids),
               peak_lamp_radiance=event['peak'])
    hdr.reshape(-1,3)[ids]+=rgb
    return hdr

def complete_manifest(jobs,workers,records,archive,prefixes=None):
    """No blank stand-ins. Check the full gate, exposure clocks and evidence."""
    def read(p):return json.loads(p.read_text())
    faces=read(jobs/'lampfaces01/return/faces.json')
    gate=read(jobs/'lampgate01/return/frustum.json')
    need=set()
    for name,part in gate.items():
        assert part['source']==faces[name]['sha256']
        assert hashlib.sha256((jobs/'lampfaces01'/faces[name]['layer']).read_bytes()).hexdigest()==part['source']
        assert [r['frame'] for r in part['frames']]==list(range(1061 if name=='live' else 439))
        need.update(r['frame']+(1114 if name=='ride' else 0) for r in part['frames'] if max(r['counts'])>0)
    assert len(need)==1120 and not need.intersection(range(575,720))
    for name,file in [('lampfaces01','faces.json'),('lampgate01','frustum.json'),('lampproof01','measurement.json')]:
        assert read(jobs/name/'result.json')['ok']
        archive.write(jobs/name/'return'/file,name+'/'+file)
        archive.write(jobs/name/'result.json',name+'/receipt.json')
    base_events={}
    for name in set(r['job'] for r in records.values()):
        path=jobs/name/'evidence/render.jsonl'
        events=[json.loads(s) for s in path.read_text().splitlines()]
        base_events[name]={e['frame']:e['samples'] for e in events if e['event']=='frame'}
    by_source={}
    for name in workers:
        worker=jobs/name
        limit=(prefixes or {}).get(name)
        if limit is None:assert read(worker/'result.json')['ok']
        else:assert (name,limit)==('lamprushride01',242)
        cfg=read(worker/'options.json')
        assert cfg['faces']=='lampfaces01'
        kind=cfg.get('camera','live')
        info=faces[kind]
        events=[json.loads(line) for line in (worker/'evidence/render.jsonl').read_text().splitlines()]
        if limit is None:assert events[-1]['event']=='finished'
        assert next(x['scene_hash'] for x in events if x['event']=='primary_only')==info['sha256']
        op=next(x for x in events if x['event']=='open')
        assert op['camera']==info['camera'] and op['size']==([2688,1512] if kind=='ride' else [1920,1080])
        assert not op['denoise'] and op['fps']==50
        meta=load_manifest(worker)
        if limit is None:
            assert list(meta)==cfg['frames'] and len(meta)==events[-1]['count']
        else:
            meta={n:ev for n,ev in meta.items() if n<=limit}
            assert list(meta)==list(range(147,limit+1))==cfg['frames'][:len(meta)]
            archive.writestr(name+'/partition.json',json.dumps(dict(first=147,last=limit,frames=len(meta),
                note='Only the committed and checked prefix of this worker is used. Later frames were assigned to three separate render workers; the original job was not run to completion.')))
        for k,event in meta.items():
            source=k+(1114 if kind=='ride' else 0)
            assert source in need and source not in by_source,(name,k)
            rec=records[source]
            assert rec['stage']==k and rec['source']==source
            samples=base_events[rec['job']][k]
            assert len(samples)==8 and all(x['converged'] for x in samples)
            assert [s['t_s'] for s in samples]==[s['t_s'] for s in event['samples']]
            by_source[source]=(worker,meta,k,samples)
        for f in ['result.json','options.json','evidence/render.jsonl','evidence/render-product.usda']:
            archive.write(worker/f,name+'/'+Path(f).name)
    assert set(by_source)==need
    return by_source

if __name__=='__main__':
    from native_camera import compile_sensor
    from compare_live import camera
    job=Path(os.environ['BH_JOB']); jobs=job.parent
    cfg=json.loads((job/'options.json').read_text())
    worker=jobs/cfg['lamp']
    base=jobs/cfg.get('base','masterlive01a')
    keys=load_manifest(worker)
    lines=(base/'evidence/render.jsonl').read_text().splitlines()
    frames={e['frame']:e for e in (json.loads(v) for v in lines if v.endswith('}')) if e['event']=='frame'}
    records=[]
    with tempfile.TemporaryDirectory() as d:
        exe=compile_sensor(Path(d))
        for n in cfg['frames']:
            ref=n+(1114 if cfg.get('ride') else 0)
            p=base/'evidence'/f'{n:06d}.npy'
            hdr=np.load(p,allow_pickle=False)
            rec=dict(base=base.name,source=ref,hdr_sha256=hashlib.sha256(p.read_bytes()).hexdigest())
            prior={}
            before=camera(exe,ref,hdr,prior,jobs)
            if ref==0:assert prior['rgb_sha256']=='cafa6f31aa3a00147fa0321d68a4094b150fc4ce95ce5ea75c778319f5aa3b3b'
            rec['base_rgb_sha256']=prior['rgb_sha256']
            combine(worker,keys,hdr,n,rec,frames[n]['samples'])
            final=camera(exe,ref,hdr,rec,jobs)
            assert rec['rgb_sha256']!=prior['rgb_sha256']
            rec['unchanged_pixels']=int(np.all(np.asarray(before)==np.asarray(final),axis=2).sum())
            before.save(job/'return'/f'Before-{ref:04d}.png',compress_level=3)
            final.save(job/'return'/f'Bahrain-Floodlights-{ref:04d}.png',compress_level=3)
            print('Resolved',ref,rec,flush=True)
            records.append(rec)
    (job/'return/measurement.json').write_text(json.dumps(records,indent=2))
