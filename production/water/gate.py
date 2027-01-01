"""Verify the exact 264 wet frame clocks against dry OVRTX and both Warp caches."""
from pathlib import Path
import csv, hashlib, json, os
import numpy as np
from run import shots, job_ok, DRY, load, digest

job=Path(os.environ['BH_JOB'])
dry=job_ok(DRY)
with (dry/'frame-index.csv').open() as f:rows=list(csv.DictReader(f))
assert len(rows)==1500
data={};times={}
for part in load(dry/'return/verification.json')['sections']:
    shift=1061 if part['view']=='ride' else 0
    if not any(part['start']+shift<b and part['stop']+shift>a for a,b in [(856,960),(1061,1221)]):continue
    d=job_ok(part['name'])
    with (d/'return/render.jsonl').open() as lines:
        for e in map(json.loads,lines):
            if e['event']!='frame':continue
            assert len(e['samples'])==8 and all(t['converged'] for t in e['samples'])
            times[shift+e['frame']]=[t['t_s'] for t in e['samples']]
for p in shots():
    o=p['options'];stage=job_ok(o['base']);cache=job_ok(o['cache'])
    weather=load(stage/'return/weather.json')
    assert weather['root']==digest(stage/'wet.usda') and weather['clock_sha256']==digest(stage/'camera.npz')
    assert weather['verified'] and weather['wheels']==16 and weather['halo']
    source=load(cache/'return/world.json')
    assert source['hz']==240 and source['device']['is_cuda'] and source['scene']==stage.name
    records={x['output']:x for x in source['frames']}
    group=data.setdefault(cache.name,{})
    with np.load(stage/'camera.npz',allow_pickle=False) as z:
        tc,clock,shutter=z['tc'],z['time'],z['shutter']
    for i,j in zip(range(p['first'],p['stop']),o['frames'],strict=True):
        s=records[i];ref=rows[i]
        assert i==int(ref['output']) and j==s['frame']==int(ref['stage'])
        assert abs(s['time']-clock[j])<1.e-8 and abs(s['time']-float(ref['race_s']))<1.e-8
        assert shutter[j]==float(ref['shutter_s']) and np.max(np.abs(np.array(times[i])*50-tc[j]))<1.e-8
        assert len(s['motion'])==2 and min(s['counts'])>0 and str(j) not in group
        assert s['sha256']==digest(cache/'samples'/f'{j:04d}.npz')
        group[str(j)]=s['sha256']
assert [len(q) for q in data.values()]==[104,160]
n=sum(map(len,data.values()))
(job/'return/preflight.json').write_text(json.dumps(dict(water=data,checked=n,shutter_pairs=n*8),indent=2))
print('VERIFIED',n,'wet frames and',n*8,'shutter times')
