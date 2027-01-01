"""Read real OVRTX journal prefixes and resolve selected frames at the saved checkpoint."""
from pathlib import Path
from datetime import datetime, timezone, timedelta
import os, json, zipfile, tempfile, hashlib, csv, io
import numpy as np
from native_camera import compile_sensor
from compare_live import camera
from lamp_resolve import combine,load_manifest
job=Path(os.environ['BH_JOB'])
jobs=job.parent; out=job/'return'
read=lambda p:json.loads(p.read_text())
cfg=read(job/'options.json')
clock=datetime.now(timezone(timedelta(hours=5,minutes=30))).isoformat(timespec='seconds')
table=io.StringIO()
summary=csv.writer(table)
summary.writerow(['Worker','Pass','Stage frame (first)','Stage frame (last)','Recorded frames','Seconds per frame over last 8 intervals','Device','OVRTX','App','Call'])
shots={}
archive=out/'Bahrain-Render-Checkpoint.zip'
base=set(); lamps=set()
with zipfile.ZipFile(archive,'w',compression=zipfile.ZIP_DEFLATED) as z:
    with zipfile.ZipFile(jobs/'valuescut06/return/Bahrain-OVRTX-Render-Records.zip') as old:
        cache=json.loads(old.read('comparison.json'))['frames']
        reused={int(n):dict(worker=v['job'],stage=v['stage'],rgb_sha256=v['rgb_sha256']) for n,v in cache.items()}
        assert len(reused)==92
        z.writestr('reused-base.json',json.dumps(reused,indent=2))
        base.update(reused)
    for name,ids in cfg['calls'].items():
        folder=jobs/name; e=folder/'evidence'
        prefix=(e/'render.jsonl').read_bytes()
        if not prefix.endswith(b'\n'):prefix=prefix[:prefix.rfind(b'\n')+1]
        rows=[json.loads(row) for row in prefix.splitlines()]
        host=next(r for r in rows if r['event']=='host')
        op=next(r for r in rows if r['event']=='open')
        assert op['mode']=='PathTracing' and op['aov']=='HdrColor' and op['spp']==32
        assert 'RTX PRO 6000' in host['devices'][0]
        opt=read(folder/'options.json')
        expected=opt['ranges'][opt['lane']] if 'ranges' in opt else opt['frames']
        light=name.startswith('lamp')
        offset=1114 if opt.get('overscan') or opt.get('camera')=='ride' else 0
        frames=[r for r in rows if r['event']=='frame']
        assert frames and [r['frame'] for r in frames]==expected[:len(frames)]
        for row in frames:
            n=row['frame']
            assert len(row['samples'])==8 and all(s['converged'] for s in row['samples'])
            if (name=='masterlive01a' and n>367) or (name=='masterride01-0' and n>189):continue
            dest=lamps if light else base
            assert n+offset not in dest
            dest.add(n+offset)
        shots[name]={r['frame']:r for r in frames}
        k=min(8,len(frames)-1)
        pace=round((frames[-1]['elapsed_s']-frames[-k-1]['elapsed_s'])/k,3) if k else ''
        summary.writerow([name,'Lamp' if light else 'Base',frames[0]['frame'],frames[-1]['frame'],len(frames),
                          pace,host['devices'][0],host['packages']['ovrtx'],ids[0],ids[1]])
        z.writestr(name+'/render.jsonl',prefix)
        z.write(folder/'options.json',name+'/options.json')
        z.write(folder/'result.json',name+'/status-at-checkpoint.json')
        if (e/'render-product.usda').exists():z.write(e/'render-product.usda',name+'/render-product.usda')
    count=dict(timestamp_IST=clock,base_frames_saved=len(base),base_total=1500,reused_included=92,
               lamp_frames_saved=len(lamps),lamp_total=1120,streams=len(shots))
    z.writestr('checkpoint.json',json.dumps(count,indent=2))
    (out/'checkpoint.json').write_text(json.dumps(count,indent=2))
    z.writestr('progress.csv',table.getvalue())
    (out/'progress.csv').write_text(table.getvalue())
    z.writestr('README.md',f"""# Bahrain 2018 | Render checkpoint

Captured at {clock} on the production volume. This is an in-progress snapshot, not the finished film. The raw render.jsonl files are unedited complete-line prefixes of worker journals. The last committed frame can trail the live counter because a batch is saved every 16 frames. Check convergence and shutter times in the individual frame events. The progress table uses actual elapsed seconds between the last eight available frame intervals, including any checkpoint overhead.

Base frames saved: {len(base)}/1500 including 92 earlier approved base exposures. Lamp passes saved: {len(lamps)}/1120. These counts are separate, not additive. The lamps use zero-bounce primary visibility at the original shutter times. Their linear light is combined with the base exposure before the original camera response. Frames outside the lamp frustum do not require this pass.

The stream count includes the completed opening lamp batch. It is not a simultaneous GPU count. Each worker starts with an incomplete status file; ok=false without an error or exit code is normal until the worker returns. The long-running first exterior and first cockpit jobs are partitioned at frames 367 and 189, respectively. Each source is counted at most once. The onboard camera uses local frame numbers 0-438, corresponding to edit frames 1061-1499 and source frames 1114-1552.

The app and call identifiers are from the launch receipts. This archive contains project run records, not independent certification. No reference-video pixels are used for the included stills.
""")
    with tempfile.TemporaryDirectory() as temp:
        exe=compile_sensor(Path(temp))
        proof=[]
        for worker,light,n,source,edit in [('masterride01-0','lamprushride01',147,1261,1208),
                                          ('masterlivefast01-1','lamprushlive01',767,767,767),
                                          ('masterlive01c',None,565,565,565)]:
            p=jobs/worker/'evidence'/f'{n:06}.npy'
            raw=np.load(p,allow_pickle=False)
            rec=dict(worker=worker,stage=n,source=source,edit=edit,linear_sha256=hashlib.sha256(p.read_bytes()).hexdigest())
            if light:
                combine(jobs/light,load_manifest(jobs/light),raw,n,rec,shots[worker][n]['samples'])
            if source==565:assert not max(read(jobs/'lampgate01/return/frustum.json')['live']['frames'][565]['counts'])
            im=camera(exe,source,raw,rec,jobs)
            filename=f'Bahrain-Checkpoint-{edit:04d}.png'
            im.save(out/filename,compress_level=3)
            z.write(out/filename,filename)
            proof.append(rec)
        z.writestr('stills.json',json.dumps(proof,indent=2))
print('Verified checkpoint',count,flush=True)
