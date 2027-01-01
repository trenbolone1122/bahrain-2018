"""One 320-frame side-slider / wet onboard edit. No other camera ranges."""
from pathlib import Path
import sys,modal
HERE=Path(__file__).resolve().parent if modal.is_local() else Path('/src/replay/r02')
sys.path.insert(0,str(HERE))
from shoot import build_image,do_job,vol,STORE,ROOT,cpuimage
app=modal.App('job-bahrain-side-and-onboard')
rtx=build_image(True,native_water='feature')
post=cpuimage
for asset in ('title.rgba','grip.rgba','wet_line.cpp','bts3.wav'):
    post=post.add_local_file(ROOT/'rain'/asset,'/src/rain/'+asset)

@app.function(image=rtx,gpu='RTX-PRO-6000',cpu=10,memory=104448,volumes={'/work':vol},max_containers=5,
              timeout=7600,retries=0,scaledown_window=4,allow_pickle=False)
def shoot(key:str,opts:dict):
    r=opts['frames']
    if opts['base']=='bhxbase21-ride':
        assert min(r)>=0 and max(r)<160 and opts['pilot']=='bhxlook30-lens'
    else:
        assert opts['base']=='bhxbase21-live' and min(r)>=856 and max(r)<960
    return do_job(key,opts,True)

@app.function(image=post,volumes={'/work':vol},cpu=12,memory=40960,timeout=1900,max_containers=2,
              retries=0,scaledown_window=5,allow_pickle=False)
def finish(key:str,opts:dict):
    assert opts['short_edit']
    return do_job(key,opts,False)

@app.function(image=post,volumes={'/work':vol},cpu=.5,memory=4096,timeout=19400,max_containers=1,
              retries=0,scaledown_window=5,allow_pickle=False)
def track(key:str,opts:dict):
    import time,json,traceback
    from pathlib import Path
    vol.reload();jobs=Path('/work/jobs');plan=opts['parts']
    state=jobs/(key+'control');state.mkdir(exist_ok=True)
    def read(p):return json.loads(p.read_text())
    def save(s):
        record.update(state=s,updated=time.time())
        (state/'result.json').write_text(json.dumps(record,indent=1))
        vol.commit()
    if (state/'result.json').is_file():
        record=read(state/'result.json');assert record['opts']==opts
    else:record=dict(name=key+'control',volume=STORE,receipt='jobs/'+key+'control/result.json',ok=False,opts=opts,started=time.time())
    try:
        assert [n for a in plan for n in range(a['first'],a['stop'])]==list(range(856,960))+list(range(1061,1221))
        assert read(jobs/opts['dryplates']/'result.json')['ok']
        assert len(set(a['key'] for a in plan))==len(plan)
        save('waiting');last=None
        while 'assembly' not in record:
            vol.reload();done=[];failed=[];current=[];frames=[0,0];devices=set()
            for part in plan:
                p=jobs/part['key']/'result.json'
                try:r=read(p)
                except (OSError,json.JSONDecodeError):
                    continue
                if r.get('device_tag'):devices.add(r['device_tag'])
                if r['ok']:
                    done.append(part['key']);progress=part['stop']-part['first']
                elif r['state']=='failed':
                    failed.append(part['key']);progress=0
                else:
                    current.append(part['key'])
                    progress=max(0,min(part['stop'],r.get('latest_sensor',-1)+1)-part['first'])
                frames[int(part['first']>=1061)]+=progress
            now=tuple([len(done),*frames,tuple(failed),tuple(current)])
            if now!=last:
                record.update(done=done,side=frames[0],onboard=frames[1],running=current,failed=failed,devices=sorted(devices))
                print('TWO VIEWS side',frames[0],'/104 onboard',frames[1],'/160 wet only. Sections',len(done),'/',len(plan),'started',len(current),'failed',failed,flush=True)
                save('tracking');last=now
            if failed:raise RuntimeError('Check exact sections: '+str(failed))
            if len(done)==len(plan):
                assert frames==[104,160] and not (jobs/key).exists()
                record['assembly']=finish.spawn(key,opts).object_id
                print('TWO VIEWS ASSEMBLY',record['assembly'],flush=True)
                save('assembling');break
            if time.time()-record['started']>16100:raise TimeoutError(now)
            time.sleep(24)
        ans=modal.FunctionCall.from_id(record['assembly']).get(timeout=1970)
        record['ok']=ans['ok'];save('complete' if ans['ok'] else 'failed')
        print('TWO VIEWS RESULT',ans['state'],flush=True)
        return ans
    except Exception:
        record['error']=traceback.format_exc()[-1800:];save('failed')
        print('TWO VIEWS FAILED',record['error'],flush=True)
        return record


@app.local_entrypoint()
def main(action:str='plan',edit:str='bhxduo'):
    """Requires the checked asset volume and freshly matched pilots. No legacy packets."""
    import json,os,importlib.util
    if action not in ('plan','render'):raise ValueError('Choose plan or render')
    if edit!='bhxduo':raise ValueError('Use a separate volume for a new run')
    path=ROOT/'production/water/run.py'
    spec=importlib.util.spec_from_file_location('cut_plan',path)
    plan=importlib.util.module_from_spec(spec);spec.loader.exec_module(plan)
    parts=plan.shots()
    if action=='plan':
        print(json.dumps(parts,indent=2));return
    if os.environ.get('BH_NVIDIA_AUTHORIZED')!='1':raise RuntimeError('GPU runtime is not enabled')
    receipts=ROOT/'out/native-tests'
    for name in ('bhxplates37','bhxclipgate','bhxlook30-lens','bhxlook35-fine'):
        r=json.loads((receipts/name/'receipt.json').read_text())
        assert r['ok'] and r['name']==name
    directory=HERE/'records';directory.mkdir(exist_ok=True)
    def submit(fn,name,params):
        with (directory/(name+'.call')).open('x') as f:
            call=fn.spawn(name,params)
            f.write(call.object_id);print('SUBMITTED',name,call.object_id,flush=True)
            return call.object_id
    assert all(not (directory/(k+'.call')).exists() for k in [edit]+[r['key'] for r in parts])
    def weight(p):
        return (p['stop']-p['first'])*(1.7 if p['first']>=1061 else 1.)
    with (directory/(edit+'.json')).open('x') as f:
        for part in sorted(parts,key=weight,reverse=True):
            part['call']=submit(shoot,part['key'],part['options'])
        cfg=dict(short_edit=True,dryplates='bhxplates37',parts=parts)
        json.dump(cfg,f,indent=2)
    submit(track,edit,cfg)
