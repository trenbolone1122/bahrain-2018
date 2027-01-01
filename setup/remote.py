"""Detached workers. Store every large output and a small receipt in the project volume."""
import os
from pathlib import Path
import modal
here=Path(__file__).resolve().parent
root=here.parent
def apex_source(name):
    if os.environ.get('BH_LOCK01')!='1':
        return root/'apex'/name
    import hashlib,json
    manifest=json.loads((here/'locked_sources.json').read_text())
    spec=manifest[name]
    src=root/spec['path']
    if hashlib.sha256(src.read_bytes()).hexdigest()!=spec['sha256']:
        raise ValueError('Nonproduction source: '+name)
    return src
profile=os.environ.get('BH_PROFILE','usd')
accel=os.environ.get('BH_ACCEL','cpu')
assert profile in ('usd','rtx','sim','joint','full','model','fx')
assert accel in ('cpu','rtx')
app=modal.App("job-bahrain-"+profile+"-"+accel)
volume=modal.Volume.from_name("bahrain-ovrtx-work",create_if_missing=True)
sets={'full':['usd','rtx','sim','joint'],'model':['usd','rtx'],'fx':['usd','sim','joint']}
profiles=sets.get(profile,[profile])
if profile!='usd' and os.environ.get("BH_NVIDIA_AUTHORIZED")!="1":
    raise RuntimeError("NVIDIA software authorization required")
env={"NVIDIA_DRIVER_CAPABILITIES":"all","NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED":"1",
     "BH_ENVS":"/env","BH_PYTHON":"/usr/bin/python3.12","PYTHONDONTWRITEBYTECODE":"1",
     "BH_PROFILE":profile,"BH_ACCEL":accel,"BH_NVIDIA_AUTHORIZED":"1" if profile!='usd' else '0',
     "OMP_NUM_THREADS":"4","OPENBLAS_NUM_THREADS":"1","WHEEL_Z":"-.14","APEX_FULL_TRACK":"1"}
image=(modal.Image.from_registry(os.environ["BH_RUN_IMAGE"],
       setup_dockerfile_commands=["ENTRYPOINT []","CMD []"])
       .env({"BH_RUN_IMAGE":os.environ["BH_RUN_IMAGE"]}).env(env))
for file in ['install.sh','roots.txt']+[p+'.txt' for p in profiles]:
    image=image.add_local_file(here/file,'/pins/'+file,copy=True)
image=image.run_commands("bash /pins/install.sh "+" ".join(profiles))
if 'rtx' in profiles and accel=='rtx':
    image=(image.add_local_file(here/'optix_weights.sh','/pins/optix_weights.sh',copy=True)
           .run_commands('bash /pins/optix_weights.sh'))
for d in ['setup','replay','cars']:
    image=image.add_local_dir(root/d,'/src/'+d,ignore=['**/__pycache__/**','**/*.pyc','records/**','**/*.mp4','**/*.log','**/build/**'])
if os.environ.get('BH_CABIN')=='1':
    assert os.environ.get('BH_GEOMETRY')!='1' and os.environ.get('BH_CLOUD')!='1'
    for name in ('scene.h','scene.cpp','wheel_mount.h','driver_head.h','pilot.cpp','pilot_rig.h',
                 'wrist_lab/pilot_sleeve.h','glove_cuff.h','cockpit.cpp','cockpit_parts.h',
                 'livery_art.h','bh_camera.h','optix_api.h','bh_motion.h','bh_motion.cpp','bh_track.h'):
        image=image.add_local_file(apex_source(name),'/src/apex/'+name)
if os.environ.get('BH_SENSOR')=='1':
    names=['bh_optics.h','bh_response.h','shading.cuh','river_ripple.cuh','bh_onboard.h','optix_device.cu']
    if os.environ.get('BH_VALUE_PORT')=='1':
        assert os.environ.get('BH_LOCK01')=='1'
        names.extend(['bh_director.cpp','bh_camera.cpp','bh_light.cpp'])
    if os.environ.get('BH_CABIN')!='1' and os.environ.get('BH_CLOUD')!='1':
        names.extend(['scene.h','optix_api.h','bh_camera.h'])
    for name in names:
        image=image.add_local_file(apex_source(name),'/src/apex/'+name)
    image=image.add_local_file(root/'queue_plan.py','/src/queue_plan.py')
if os.environ.get('BH_CLOUD')=='1':
    for name in ('scene.h','scene.cpp','optix_api.h','bh_camera.h','bh_track.h','bh_motion.h','bh_motion.cpp',
                 'bh_sparks.h','bh_sparks.cpp','bh_smoke.cpp'):
        image=image.add_local_file(apex_source(name),'/src/apex/'+name)
if os.environ.get('BH_GEOMETRY')=='1':
    image=image.add_local_dir(root/'apex','/src/apex',ignore=['build/**','assets/**','sound/**','**/__pycache__/**'])
    image=image.add_local_file(root/'analysis/bh_body_bake.cpp','/src/analysis/bh_body_bake.cpp')
    for tex in ('road','verge_grass','pilot_gloves','body_airbox_v3'):
        image=image.add_local_file(root/'apex/assets'/(tex+'.ppm'),'/src/apex/assets/'+tex+'.ppm')
if os.environ.get('BH_MIX')=='1':
    for file in ('data/bahrain_soft.wav','rain/bts3.wav'):
        image=image.add_local_file(root/file,'/src/'+file)
if os.environ.get('BH_HELMET')=='1':
    assert profile=='usd' and accel=='cpu'
    for n in (44,14,27,31,10,20,28,55,9,18,8,2,35,11):
        image=image.add_local_file(root/'build/helmets'/(str(n)+'.bin'),'/shells/'+str(n)+'.bin')
if os.environ.get('BH_COMPARE')=='1':
    assert profile=='usd' and accel=='cpu'
    image=image.add_local_file(root/'reference/clip.mp4','/comparison/broadcast.mp4')
    image=image.add_local_file(root/'data/bahrain_soft.wav','/comparison/race.wav')
    image=image.add_local_file('/usr/share/fonts/truetype/lato/Lato-Bold.ttf','/comparison/Lato-Bold.ttf')
if os.environ.get('BH_MASTER_SOUND')=='1':
    assert profile=='usd' and accel=='cpu' and os.environ.get('BH_COMPARE')!='1'
    image=image.add_local_file(root/'data/bahrain_soft.wav','/sound/race.wav')

@app.function(image=image,volumes={"/work":volume},gpu="RTX-PRO-6000" if accel=="rtx" else None,
              cpu=int(os.environ.get('BH_CPU','4')),memory=int(os.environ.get('BH_RAM','16384')),
              timeout=int(os.environ.get('BH_TIMEOUT','2600')),scaledown_window=2,retries=0,
              max_containers=4,allow_pickle=False)
def execute(name:str,task:str,opts:dict):
    import subprocess as sp, time,json,shutil,traceback
    from pathlib import Path
    start=time.monotonic()
    if task in ('master-finish','race-chunk'):
        # A warm CPU container may still see a volume snapshot from an older section.
        volume.reload()
    path=Path('/work/jobs')/name
    path.mkdir(exist_ok=False,parents=True)
    out=path/'return'
    out.mkdir()
    rec=dict(name=name,task=task,ok=False,receipt='jobs/'+name+'/result.json',volume='bahrain-ovrtx-work')
    def flush():
        rec["seconds"]=round(time.monotonic()-start,3)
        (path/'result.json').write_text(json.dumps(rec,indent=2))
        volume.commit()
    try:
        if os.environ['BH_ACCEL']=='rtx':
            gpu=sp.check_output(['nvidia-smi','--query-gpu=name,driver_version,memory.total','--format=csv,noheader'],text=True)
            rec['gpu']=gpu.strip()
            print('ACCELERATOR',gpu,flush=True)
            if gpu.count('RTX PRO 6000')!=1:raise RuntimeError("Expected one RTX PRO 6000 per worker")
            if os.environ['BH_PROFILE'] in ('rtx','model','full'):
                if '620.70.10' not in gpu: raise RuntimeError('Driver changed: match weights to installed driver')
                weights=Path('/usr/share/nvidia/nvoptix.bin')
                if not weights.is_file() or weights.stat().st_size<1024:
                    raise RuntimeError('Missing or truncated denoiser data')
                rec['weights_sha256']=sp.check_output(['sha256sum',weights],text=True).split()[0]
        for versions in Path('/env').glob('*/versions.txt'):
            shutil.copyfile(versions,out/(versions.parent.name+'-versions.txt'))
        flush()
        (path/'options.json').write_text(json.dumps(opts))
        env=dict(os.environ,BH_JOB=str(path),BH_OUT=str(out),BH_TASK=task,BH_WORK='/work',XDG_RUNTIME_DIR='/tmp')
        with open(path/'runner.log','w') as log:
            proc=sp.Popen(['/usr/bin/python3','-u','setup/jobs.py'],cwd='/src',stdout=sp.PIPE,stderr=sp.STDOUT,
                         env=env,text=True,errors='replace',bufsize=1)
            for line in proc.stdout:
                log.write(line);log.flush()
                if line.startswith('SOURCE FRAME CHECKPOINT '):
                    volume.commit()
                if len(line)<800:print(line.rstrip(),flush=True)
            rec['code']=proc.wait()
        if rec['code']:raise RuntimeError('stage exit '+str(rec['code']))
        rec['ok']=True
    except Exception:
        rec['error']=traceback.format_exc()[-1200:]
    flush()
    rec['assets']={'receipt.json':(path/'result.json').read_bytes()}
    if (path/'runner.log').exists():
        with (path/'runner.log').open('rb') as f:
            f.seek(max(0,(path/'runner.log').stat().st_size-60000))
            rec['assets']['runner.log']=f.read()
    for f in out.iterdir():
        if f.is_file() and not f.is_symlink() and f.stat().st_size<=350_000_000:
            rec['assets'][f.name]=f.read_bytes()
    return rec

@app.function(image=image,volumes={"/work":volume},cpu=.25,memory=1536,timeout=35000,
              retries=0,max_containers=1,scaledown_window=2,allow_pickle=False)
def after_jobs(name:str,task:str,opts:dict,predecessors:list):
    """Wait without a GPU. Only a successful committed run releases its successor."""
    import time,json,re
    from pathlib import Path
    assert predecessors and task in ('full-light','master-finish','master-opening','lamp-camera','lamp-still','race-chunk')
    if task=='master-opening':
        assert predecessors==['masterlive01a']+([opts['lamp']] if opts.get('lamp') else []) and opts['count'] in (48,180)
    if task=='lamp-camera':
        assert len(predecessors)==1 and opts['faces']=='lampfaces01'
        assert predecessors[0] in ('masterwarp01','masterride01-0','masterride01-1','masterlive01a','lampride16a','lampride16b','lampopening01','lamprushlive00','lamprushlive01','lamprushlive02')
    if task=='lamp-still':
        assert predecessors==[opts['lamp']] and opts['frames']==[0]
    if task=='full-light':
        assert predecessors in (['masterwarp01'],['masterwarp01','lampopening01']) and opts.get('master')
    assert all(re.fullmatch('[a-z0-9-]+',x) for x in predecessors)
    jobs=Path('/work/jobs')
    audit=jobs/(name+('-afterlamps' if task=='full-light' and len(predecessors)>1 else '-queue'))
    audit.mkdir(exist_ok=False)
    def report(state,**more):
        item=dict(name=name,task=task,state=state,after=predecessors,**more)
        (audit/'result.json').write_text(json.dumps(item,indent=2))
        volume.commit()
        print('DEPENDENCY',item,flush=True)
    try:
        report('waiting')
        start=time.monotonic()
        last_pending=None
        retried={}
        while True:
            volume.reload()
            pending=[]
            for tag in list(predecessors):
                status=jobs/tag/'result.json'
                if not status.is_file():
                    pending.append(tag)
                    continue
                result=json.loads(status.read_text())
                if task in ('race-chunk','master-finish') and tag in opts.get('checkpoints',{}):
                    # Check the committed image AND its real journal entry.
                    index=opts['checkpoints'][tag]
                    suffix='npz' if tag.startswith('lamp') else 'npy'
                    path=jobs/tag/'evidence'
                    if (path/f'{index:06d}.{suffix}').is_file() and (path/'render.jsonl').is_file():
                        rows=(path/'render.jsonl').read_text().splitlines()
                        if any('"event":"frame"' in x and f'"frame":{index},' in x for x in rows):continue
                if task=='lamp-still' and (jobs/tag/'evidence/000000.npz').is_file():
                    rows=(jobs/tag/'evidence/render.jsonl').read_text().splitlines()
                    if any('"event":"frame"' in x and '"frame":0,' in x for x in rows):
                        continue
                if task=='master-opening' and not result.get('error'):
                    idx=opts['count']-1
                    suffix='npy' if tag=='masterlive01a' else 'npz'
                    if (jobs/tag/'evidence'/f"{idx:06d}.{suffix}").is_file():
                        rows=(jobs/tag/'evidence/render.jsonl').read_text().splitlines()
                        if any('"event":"frame"' in x and f'"frame":{idx},' in x for x in rows):
                            continue
                if result.get('ok'):
                    assert result['name']==tag and result['code']==0
                    continue
                if 'error' in result or 'code' in result:
                    if (task=='master-finish' and opts.get('retry_sections') and
                        tag in opts['parts'] and tag not in retried.values() and
                        result.get('task')=='race-chunk' and os.environ['BH_ACCEL']=='cpu'):
                        # One fresh read and encode with unchanged inputs and validation.
                        # Keep the original failure and the replacement under different IDs.
                        section=json.loads((jobs/tag/'options.json').read_text())
                        key=name+'-part-'+tag.rsplit('-',1)[-1]
                        assert not (jobs/key).exists() and 0<=section['range'][0]<section['range'][1]<=1500
                        replacement=execute.spawn(key,'race-chunk',section)
                        opts['parts'][opts['parts'].index(tag)]=key
                        predecessors[predecessors.index(tag)]=key
                        retried[tag]=key
                        pending.append(key)
                        report('section-retry',previous=tag,replacement=key,call_id=replacement.object_id)
                        continue
                    raise RuntimeError('Failed predecessor '+tag)
                pending.append(tag)
            if task=='master-finish' and last_pending!=pending:
                print('PENDING',len(pending),pending,flush=True)
                last_pending=pending
            if not pending:break
            if time.monotonic()-start>24600:raise TimeoutError(str(pending))
            time.sleep(10 if task in ('lamp-camera','lamp-still','full-light','master-finish','race-chunk') else 35)
        if task=='full-light':time.sleep(5)
        c=execute.spawn(name,task,opts)
        report('started',call_id=c.object_id)
        r=c.get(timeout=23500)
        report('complete' if r.get('ok') else 'failed',call_id=c.object_id)
        return r
    except Exception as e:
        report('error',reason=str(e)[:700])
        raise

@app.function(image=image,volumes={"/work":volume},cpu=.5,memory=2048,timeout=10000,
              retries=0,max_containers=1,scaledown_window=2,allow_pickle=False)
def schedule_parts(name:str,items:list):
    import json,time
    from pathlib import Path
    assert os.environ['BH_ACCEL']=='cpu' and 1<=len(items)<=30
    jobs=Path('/work/jobs')
    audit=jobs/name
    audit.mkdir(exist_ok=False)
    start=time.monotonic()
    todo={i['name']:i for i in items}
    sent={}
    assert len(todo)==len(items)
    def report():
        (audit/'result.json').write_text(json.dumps(dict(waiting=list(todo),started=sent),indent=2))
        volume.commit()
    report()
    while todo:
        volume.reload()
        assert time.monotonic()-start<8700
        for key,opt in list(todo.items()):
            ready=True
            for tag,index in opt['checkpoints'].items():
                worker=jobs/tag
                suffix='npz' if tag.startswith('lamp') else 'npy'
                if not (worker/'evidence'/f'{index:06d}.{suffix}').is_file():
                    ready=False
                    break
                log=worker/'evidence/render.jsonl'
                if not log.is_file() or not any('"event":"frame"' in x and f'"frame":{index},' in x for x in log.read_text().splitlines()):
                    ready=False
                    break
            if not ready:continue
            assert not (jobs/key).exists()
            call=execute.spawn(key,'race-chunk',opt)
            sent[key]=call.object_id
            del todo[key]
            print('SECTION',key,opt['range'],call.object_id,flush=True)
            report()
        if todo:time.sleep(15)
    while True:
        volume.reload()
        unresolved=[]
        for key in sent:
            status=jobs/key/'result.json'
            if not status.is_file():unresolved.append(key);continue
            rec=json.loads(status.read_text())
            if 'error' in rec:print('SECTION FAILED',key,flush=True)
            elif not rec.get('ok'):unresolved.append(key)
        if not unresolved:break
        assert time.monotonic()-start<9400
        time.sleep(15)
    print('Section calls returned',len(sent),flush=True)
    return sent

@app.local_entrypoint()
def main(task:str,run:str,options:str="{}",lanes:int=1,after:str=""):
    import json,re
    assert re.fullmatch("[a-z0-9-]+",run) and 1<=lanes<=4
    for i in range(lanes):
        name=run+("-"+str(i) if lanes>1 else "")
        suffix='-afterlamps' if run=='masterlive01b' and after=='masterwarp01,lampopening01' else ''
        flag=here/'records'/(name+suffix+'.call')
        flag.parent.mkdir(exist_ok=True,parents=True)
        with flag.open('x') as f:
            args=(name,task,dict(json.loads(options),lane=i,lanes=lanes))
            if task=='schedule-parts':
                assert not after and lanes==1 and accel=='cpu'
                c=schedule_parts.spawn(name,args[2]['items'])
            else:
                c=after_jobs.spawn(*args,after.split(',')) if after else execute.spawn(*args)
            f.write(c.object_id)
        print("Submitted",name,c.object_id,flush=True)
