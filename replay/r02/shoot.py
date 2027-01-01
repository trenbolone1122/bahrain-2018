"""Detached OVRTX 0.7 stages. Input stages are independent of the original dry volume jobs."""
import os,modal
from pathlib import Path
HERE=Path(__file__).resolve().parent
ROOT=HERE.parent.parent
STORE=os.environ.get('BH_VOLUME','bahrain-ovrtx-work')
vol=modal.Volume.from_name(STORE)
def build_image(rtx,native_water=False):
    p='rtx' if rtx else 'usd'
    env={"BH_RUN_IMAGE":os.environ["BH_RUN_IMAGE"],"BH_VOLUME":STORE,
         "NVIDIA_DRIVER_CAPABILITIES":"all","NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED":"1",
         "BH_ENVS":"/env","BH_PYTHON":"/usr/bin/python3.12","PYTHONDONTWRITEBYTECODE":"1",
         "BH_PROFILE":p,"BH_ACCEL":p if rtx else 'cpu',"BH_NVIDIA_AUTHORIZED":"1" if rtx else '0',
         "OMP_NUM_THREADS":"4","OPENBLAS_NUM_THREADS":"1","WHEEL_Z":"-.14","APEX_FULL_TRACK":"1"}
    im=modal.Image.from_registry(os.environ["BH_RUN_IMAGE"],setup_dockerfile_commands=["ENTRYPOINT []","CMD []"]).env(env)
    for f in ['install.sh','roots.txt',p+'.txt']:im=im.add_local_file(ROOT/'setup'/f,'/pins/'+f,copy=True)
    im=im.run_commands('bash /pins/install.sh '+p)
    if rtx:im=im.add_local_file(ROOT/'setup/optix_weights.sh','/pins/optix_weights.sh',copy=True).run_commands('bash /pins/optix_weights.sh')
    if native_water:
        im=im.run_commands('uv pip install --no-cache --python /env/rtx/bin/python scipy==1.15.3')
    if native_water=='feature':
        im=im.add_local_file(ROOT/'setup/usd.txt','/pins/usd.txt',copy=True).run_commands('bash /pins/install.sh usd')
    for d in ['setup/renderer','replay/r02']:
        im=im.add_local_dir(ROOT/d,'/src/'+d,ignore=['**/__pycache__/**','**/*.pyc','records/**','**/*.call'])
    for name in ('bh_optics.h','bh_response.h','shading.cuh','river_ripple.cuh','bh_onboard.h','optix_device.cu','scene.h','optix_api.h','bh_camera.h'):
        im=im.add_local_file(ROOT/'apex'/name,'/src/apex/'+name)
    for name in ['queue_plan.py','replay/r01/native_camera.cpp','replay/r01/native_camera.py','replay/r01/lamp_resolve.py','setup/targets/cameras.csv','rain/cover.h']:
        im=im.add_local_file(ROOT/name,'/src/'+name)
    im=im.add_local_file(ROOT/'production/records/frame-index.csv','/src/frame-index.csv')
    return im
cpuimage=build_image(False)

def do_job(name,options,gpu):
    import os,subprocess as sp,traceback,json,hashlib,time
    from pathlib import Path
    vol.reload()
    d=Path('/work/jobs')/name
    d.mkdir(exist_ok=False)
    out=d/'return';out.mkdir()
    start=time.time()
    rec=dict(name=name,ok=False,volume=STORE,receipt='jobs/'+name+'/result.json',started=start)
    (d/'options.json').write_text(json.dumps(options))
    def commit(state):
        rec.update(state=state,seconds=round(time.time()-start,3))
        (d/'result.json').write_text(json.dumps(rec,indent=2))
        vol.commit()
    try:
        if gpu:
            info=sp.check_output(['nvidia-smi','--query-gpu=name,driver_version,memory.total,uuid','--format=csv,noheader'],text=True).strip()
            assert 'RTX PRO 6000' in info and '620.70.10' in info and len(info.splitlines())==1,info
            assert Path('/usr/share/nvidia/nvoptix.bin').stat().st_size>1024
            rec.update(gpu=info.split(', GPU-')[0],device_tag=hashlib.sha256(info.encode()).hexdigest()[:12])
            print(name,rec['gpu'],rec['device_tag'],flush=True)
        commit('started')
        env=dict(os.environ,BH_JOB=str(d),BH_MASTER='1',PYTHONPATH='/src:/src/replay/r01:/src/setup/renderer',PXR_WORK_THREAD_LIMIT='8',XDG_RUNTIME_DIR='/tmp')
        python='/env/rtx/bin/python' if gpu else '/env/usd/bin/python'
        if gpu:assert options.get('fullrender') and not options.get('preview')
        else:assert options.get('short_edit')
        cmd=[python,'-Bu','replay/r02/'+('full_trace.py' if gpu else 'short_edit.py')]
        with (d/'runner.log').open('w') as log:
            stats=None
            if gpu and options.get('fullrender'):
                stats=sp.Popen(['nvidia-smi','--query-gpu=timestamp,memory.used,memory.free,utilization.gpu',
                                '--format=csv,noheader,nounits','-l','15','-f',str(d/'gpu.csv')])
            proc=sp.Popen(cmd,cwd='/src',env=env,stdout=sp.PIPE,stderr=sp.STDOUT,text=True,errors='replace')
            tail=''
            for line in proc.stdout:
                log.write(line);log.flush();tail=(tail+line)[-2500:]
                if line.startswith(('SOURCE FRAME CHECKPOINT','STAGE','PASS','CAMERA','ENCODE','VERIFIED','PROFILE','FATAL','Traceback','Error','NATIVE','{"event":"open','{"event":"first_step','{"event":"renderer','{"event":"warmed','{"event":"sequence')):
                    print(name,line.rstrip()[:300],flush=True)
                if line.startswith('SOURCE FRAME CHECKPOINT'):
                    rec['last_checkpoint']=int(line.split()[-1]);commit('rendering')
                if options.get('fullrender') and line.startswith('CAMERA verified'):
                    n=int(line.split()[2])
                    rec['latest_sensor']=n if options.get('preview') else n-1
                    if n%8==7:commit('rendering')
                if options.get('fullrender') and line.startswith('SOURCE FRAME CHECKPOINT'):
                    rec['latest_sensor']=int(line.split()[-1])+(1061 if options.get('base','').endswith('-ride') else 0)
            rec['code']=proc.wait()
            if stats:
                stats.terminate();stats.wait(timeout=10)
                if (d/'gpu.csv').is_file():
                    readings=(d/'gpu.csv').read_text().splitlines()
                    (out/'gpu.csv').write_text('\n'.join(readings))
                    memory=[int(v.split(',')[1]) for v in readings if v.count(',')==3 and v.split(',')[1].strip().isdigit()]
                    if memory:
                        rec['peak_vram_mib']=max(memory)
                        print('PROFILE',name,'GPU memory MiB',min(memory),max(memory),flush=True)
                if rec['code']:
                    e=d/'evidence/render-ovrtx.log' if options.get('preview') else d/'packet/evidence/render-ovrtx.log'
                    if e.is_file():
                        last=[s[:350] for s in e.read_text(errors='replace').splitlines() if '[error]' in s.lower() or 'out of memory' in s.lower()]
                        print('FATAL',name,last[-4:],flush=True)
                        (out/'errors.txt').write_text('\n'.join(last[-40:]))
            if rec['code']:raise RuntimeError(tail)
        rec['ok']=True
    except Exception:
        rec['error']=traceback.format_exc()[-2700:]
        print(name,rec['error'],flush=True)
    commit('complete' if rec['ok'] else 'failed')
    print('RESULT',name,rec['state'],rec['seconds'],flush=True)
    rec['assets']={'receipt.json':(d/'result.json').read_bytes()}
    for p in out.iterdir():
        if p.is_file() and p.stat().st_size<350000000 and (not gpu or options['preview'] or options.get('inspect')):
            rec['assets'][p.name]=p.read_bytes()
    return rec
