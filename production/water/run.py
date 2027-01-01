"""Run one native wet production step on a configured Linux host.

No login, network, scheduler or device is touched by plan/check. Each run uses
a new job directory. A receipt is successful only after the subprocess exits
cleanly. The large source stages and matching dry exposures are external.
"""
from pathlib import Path
import argparse, csv, hashlib, json, os, shutil, subprocess as sp, sys, time

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
RECORDS=HERE/'records'
JOBS=Path('/work/jobs')
GATE='bhxclipgate'
EDIT='bhxduo'
DRY='bhqdryfinish02'
SIDE='bhxlook35-fine'
RIDE='bhxlook30-lens'

def load(path):return json.loads(path.read_text())
def digest(path):
    with path.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def job_ok(key):
    d=JOBS/key
    status=load(d/'result.json')
    if not status.get('ok') or status['name']!=key:raise RuntimeError('Unverified input: '+key)
    return d

def shots():
    # Same contiguous boundaries as the delivered cut. Fresh shots are
    # rendered with the fixed projection throughout, including the pilot.
    parts=[]
    for key,lo,hi in (('side',856,960),('onboard',0,160)):
        ride=key=='onboard'
        boundaries=([0,5,19,33,47,61,75,89,97,103,118,122,141,160] if ride else
                    [856,876,897,918,939,960])
        assert (boundaries[0],boundaries[-1])==(lo,hi)
        shift=1061 if ride else 0
        for a,b in zip(boundaries,boundaries[1:]):
            cfg=dict(fullrender=True,preview=False,deck='bhxdeck24',clip_gate=GATE,
                base='bhxbase21-'+('ride' if ride else 'live'),cache='bhxwater21-'+('3' if ride else '2'),
                frames=list(range(a,b)),pilot=RIDE if ride else SIDE)
            parts.append(dict(key=f'bhx-{key}-{a:04d}',first=a+shift,stop=b+shift,options=cfg))
    assert [n for r in parts for n in range(r['first'],r['stop'])]==[*range(856,960),*range(1061,1221)]
    return parts

def graph():
    cfg=load(RECORDS/'setup.json')
    specs={}
    def add(key,worker,profile,script,options,*args):
        assert key not in specs and (ROOT/script).is_file(),script
        specs[key]=(worker,profile,script,options,args)
    for group in ('primary','traffic'):
        add('nybh'+group+'01','CUDA','usd','replay/r02/prepare.py',{},group)
    for suffix in ('02','04'):
        add('nybhwetstage'+suffix,'USD','usd','replay/r02/prepare.py',{},'wetstage')
    for key,original in cfg.items():
        options=dict(original)
        if key.startswith('bhq'):
            add(key,'USD','usd','replay/r03/'+options['script']+'.py',options)
        elif key.startswith('bhxlook'):
            add(key,'RTX','rtx','replay/r02/full_trace.py',options)
        elif key=='bhxplates37':
            add(key,'CPU','usd','replay/r02/short_edit.py',options)
        else:
            target=options['task']
            if target=='native_stage' and 'skins' in options:target='parcel_skin'
            cuda=target=='water_side'
            if cuda and options['view']=='live':
                options['reference_sha256']='7bc62631439901e9eb32d8ed87e7d2b84cd4793686a76b79c23f6b4722c69dd8'
                assert digest(RECORDS/'reference.json')==options['reference_sha256']
            add(key,'CUDA' if cuda else 'USD','sim' if cuda else 'usd','replay/r02/'+target+'.py',options)
    add(GATE,'CPU','usd','production/water/gate.py',{})
    parts=shots()
    for part in parts:add(part['key'],'RTX','rtx','replay/r02/full_trace.py',part['options'])
    add(EDIT,'CPU','usd','replay/r02/short_edit.py',dict(short_edit=True,dryplates='bhxplates37',parts=parts))
    return specs

def plan(specs):
    print('50 fps | 000-159: side slider | 160-319: wet onboard | 6.400 seconds')
    print('Requires the approved dry scene, cameras, exposure files, lamp AOVs and motion caches.')
    for name,(kind,profile,script,cfg,args) in specs.items():
        ids=cfg.get('frames')
        extent=(f' [{ids[0]}:{ids[-1]+1})' if ids else '')
        print(f'{name:23s} {kind:4s}  {script}'+extent)
    print('Plan only. No workers started.')

def run(name,spec):
    if not __debug__:raise RuntimeError('Run with assertions enabled')
    kind,profile,script,cfg,args=spec
    if ROOT!=Path('/src') or not JOBS.is_dir():
        raise SystemExit('Mount this source at /src and the prepared job tree at /work/jobs.')
    exe=Path('/env')/profile/'bin/python'
    if not exe.is_file():raise SystemExit('Missing isolated environment: '+profile)
    if not (ROOT/'frame-index.csv').is_file() or digest(ROOT/'frame-index.csv')!=digest(ROOT/'production/records/frame-index.csv'):
        raise SystemExit('Bind production/records/frame-index.csv at /src/frame-index.csv.')
    d=JOBS/name
    if d.exists():raise FileExistsError('Refusing to replace '+str(d))
    receipt={'name':name,'ok':False,'state':'preparing','profile':profile,'script':script}
    if kind in ('CUDA','RTX'):
        if os.environ.get('BH_NVIDIA_AUTHORIZED')!='1':raise SystemExit('GPU runtime is not enabled.')
        info=sp.check_output(['nvidia-smi','--query-gpu=name,driver_version,memory.total,uuid',
                              '--format=csv,noheader'],text=True).strip()
        if len(info.splitlines())!=1 or 'RTX PRO 6000' not in info:
            raise RuntimeError('Expose one RTX PRO 6000 per worker')
        receipt.update(gpu=info.split(', GPU-')[0],device_tag=hashlib.sha256(info.encode()).hexdigest()[:12])
    if name==EDIT:
        for part in cfg['parts']:job_ok(part['key'])
    if cfg.get('clip_gate'):
        job_ok(GATE);job_ok(cfg['pilot'])
    if name in ('bhxplates37',GATE,EDIT):
        base=job_ok(DRY)
        cert=load(base/'return/verification.json')
        assert cert['verified'] and cert['sha256']==load(RECORDS/'edit.json')['dry_sha256']
    d.mkdir();(d/'return').mkdir()
    start=time.monotonic()
    def save(status):
        receipt.update(state=status,seconds=round(time.monotonic()-start,3))
        temp=d/'status.tmp';temp.write_text(json.dumps(receipt,indent=2))
        temp.replace(d/'result.json')
    (d/'options.json').write_text(json.dumps(cfg,indent=2))
    save('started')
    paths=['','replay/r02','replay/r03','replay/r01','setup/renderer','cars']
    # The water kernels import setup/warpfx/kernels.py. Never put a different
    # solver's kernels.py ahead of this one on the simulation process path.
    if kind=='CUDA':paths+=['setup/warpfx/newwake','setup/warpfx']
    env=dict(os.environ,BH_JOB=str(d),BH_MASTER='1',WHEEL_Z='-.14',APEX_FULL_TRACK='1',
             NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED='1',PYTHONDONTWRITEBYTECODE='1',
             PYTHONPATH=os.pathsep.join(str(ROOT/k) for k in paths),
             PXR_WORK_THREAD_LIMIT='8',OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='4')
    try:
        with (d/'runner.log').open('w') as f:
            process=sp.Popen([str(exe),'-Bu',script,*args],cwd=ROOT,env=env,
                             stdout=sp.PIPE,stderr=sp.STDOUT,text=True,errors='replace')
            for line in process.stdout:
                f.write(line);f.flush()
                if line.startswith(('STAGE','FIRST UNIT','VERIFIED','PASS','CAMERA','ENCODE')):
                    print(line.rstrip()[:360],flush=True)
            status=process.wait()
        receipt['code']=status
        if status:raise RuntimeError('Worker failed. See '+str(d/'runner.log'))
        if kind=='RTX':
            trace=load(d/'return/native.json')
            assert trace['frames'] and all(all(e['converged'] for e in r['samples']) for r in trace['frames'])
        receipt['ok']=True;save('complete')
    except BaseException:
        save('failed');raise
    print('Complete:',d)

def collect(name):
    d=job_ok(name);out=ROOT/'out/native-tests'/name;out.mkdir(exist_ok=True,parents=True)
    for a,b in [(d/'result.json','receipt.json')]+[(p,p.name) for p in (d/'return').iterdir() if p.is_file()]:
        target=out/b
        if target.exists() and digest(target)!=digest(a):raise FileExistsError(target)
        if not target.exists():shutil.copyfile(a,target)
        assert digest(a)==digest(target)
    print('Collected:',out)

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('action',nargs='?',default='plan',choices=['plan','check','run','collect'])
    ap.add_argument('name',nargs='?')
    opt=ap.parse_args()
    specs=graph()
    if opt.action=='plan':plan(specs)
    elif opt.action=='check':
        sp.run([sys.executable,'-B',str(HERE/'verify.py')],check=True)
    elif opt.name not in specs:ap.error('Choose one job name from plan')
    elif opt.action=='collect':collect(opt.name)
    else:run(opt.name,specs[opt.name])
