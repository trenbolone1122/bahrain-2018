"""Task entry in the managed Linux job. Each SDK runs in a separate process."""
from pathlib import Path
import json,os,sys,subprocess as sp,shutil,time
job=Path(os.environ['BH_JOB']);out=Path(os.environ['BH_OUT']);task=os.environ['BH_TASK']
work=Path(os.environ['BH_WORK']);opt=json.loads((job/'options.json').read_text())
envs=Path(os.environ['BH_ENVS'])
def run(cmd,cwd=None,**env):
    print('START',*cmd,flush=True);t=time.monotonic()
    sp.run(cmd,check=True,cwd=cwd,env={**os.environ,**env})
    print('DONE',cmd[0],round(time.monotonic()-t,2),flush=True)
def py(profile,*args,**kwargs):
    exe=envs/profile/'bin/python'
    run([exe,'-u',*map(str,args)],**kwargs)
def check():
    for profile,modules in [('usd','from pxr import Usd; print(Usd.GetVersion())'),
                            ('rtx','import ovrtx,ovstage;print(ovrtx.__file__,ovstage.__file__)'),
                            ('sim','import ovphysx,ovstage,warp;print(ovphysx.__version__,warp.__version__)'),
                            ('joint','import newton,warp;print(newton.__file__,warp.__version__)')]:
        if (envs/profile).exists():py(profile,'-c',modules)
if task=='probe':
    check()
    if (envs/'usd').exists():py('usd','setup/demo.py','--fixture','--out',out/'fixture.usdc')
    if os.environ.get('BH_ACCEL')=='rtx':
        if (envs/'sim').exists():py('sim','setup/warpfx/smoke.py','--device','cuda:0','--out',out/'warp.json')
        if (envs/'rtx').exists():
            run(['bash','-lc','vulkaninfo 2>/dev/null | grep -E "VK_KHR_(ray_tracing_pipeline|acceleration_structure|deferred_host_operations|buffer_device_address)" | head -12'])
            py('rtx','setup/renderer/ovrender.py','smoke','--out',job/'evidence')
elif task=='denoise':
    check()
    py('rtx','setup/validate_pt.py')
elif task=='demo-fx':
    check()
    source=work/'jobs/physdemo01/demo.npz'
    fx=job/'fx'
    py('sim','setup/warpfx/spray.py',source,'--demo','--device','cuda:0','--out',fx)
    py('usd','setup/warpfx/mesh.py',fx/'droplets.npz','--out',fx/'spray.usdc')
    py('usd','setup/demo.py','--cache',source,'--out',job/'rig.usdc','--spray',fx/'spray.usdc')
    for f in [fx/'contacts.json',fx/'spray.json',fx/'mesh.json',job/'rig.json',job/'rig.usdc']:
        shutil.copyfile(f,out/f.name)
    if (fx/'spray.usdc').stat().st_size<10000000:shutil.copyfile(fx/'spray.usdc',out/'spray.usdc')
elif task=='race-contacts':
    source=work/'jobs'/opt['fit']
    if not json.loads((source/'result.json').read_text())['ok']:raise ValueError('Not a passed vehicle solve')
    check()
    try:
        py('sim','setup/warpfx/spray.py',source/'race.npz','--device','cuda:0',
           '--out',job/'fx','--dry-only','--strict')
    finally:
        report=job/'fx/contacts.json'
        if report.exists():shutil.copyfile(report,out/report.name)
elif task=='newton-example':
    check()
    py('joint','-c','import warp as wp; wp.init(); d=wp.get_device("cuda:0"); assert d.is_cuda; print("Newton solver device", d, d.name)')
    py('joint','-m','newton.examples.basic.example_basic_joints','--solver','xpbd','--viewer','null',
       '--device','cuda:0','--num-frames','100','--test')
    (out/'joints.json').write_text(json.dumps(dict(status='PASS',example='example_basic_joints',
         solver='XPBD',device='cuda:0',viewer='null',frames=100,test=True),indent=2))
elif task=='joint-verify':
    check()
    py('joint','setup/newton_link/verify_joints.py','--device','cuda:0','--also-cpu','--out',out/'newton_joints.json')
elif task=='bench-link':
    check()
    py('joint','setup/bench_link.py','--source',work/'jobs/physdemo01/demo.npz',
       '--device','cuda:0','--out',job/'bench.npz')
    for name in ('bench.npz','bench.json'):
        shutil.copyfile(job/name,out/name)
elif task=='demo-links':
    check()
    source=work/'jobs/physdemo01/demo.npz'
    py('joint','setup/newton_link/solve_cache.py','--physx',source,'--device','cuda:0',
       '--out',job/'demo_links.npz','--report',out/'newton_demo.json')
    shutil.copyfile(job/'demo_links.npz',out/'demo_links.npz')
elif task=='demo-assembly':
    check()
    base=work/'jobs'
    fx=base/opt['fx']/'fx/spray.usdc'
    link=base/opt['links']/'demo_links.npz'
    shutil.copyfile(fx,job/'spray.usdc')
    py('usd','setup/demo.py','--cache',base/'physdemo01/demo.npz','--out',job/'assembly.usdc',
        '--spray',job/'spray.usdc','--linkage',link,
        '--start',str(opt.get('start',2)), '--stop',str(opt.get('stop',2.4)))
    for f in ['assembly.usdc','assembly.json']:shutil.copyfile(job/f,out/f)
elif task=='split-preview':
    check()
    source=(Path('/src/setup/rig_check/rig.usdc') if opt['source']=='rig-check'
            else work/'jobs'/opt['source']/opt['scene'])
    py('rtx','setup/renderer/shard.py','render','--stage',source,'--out',job/'tiles',
       '--return-dir',out,'--lane',opt['lane'],'--count',opt['lanes'],
       '--start',opt['start'],'--end',opt['end'],'--spp',opt.get('spp',16))
elif task=='demo-preview':
    check()
    source=work/'jobs'/opt['source']/opt.get('scene','assembly.usdc')
    py('rtx','setup/renderer/ovrender.py','render','--out',job/'evidence','--stage',source,
       '--width','1920','--height','1080','--frames',opt.get('frames','100,120'),'--spp','16',
       '--spi','16','--subframes','3','--shutter','.0095','--denoise','--format','jpg','--quality','94',
       '--cache','/tmp/bh-shaders','--ev',str(opt.get('ev',0)))
elif task=='renderer':
    check()
    py('rtx','setup/renderer/ovrender.py',opt.get('mode','smoke'),'--out',job/'evidence')
elif task=='dynamics':
    check()
    py('sim','setup/physx/run.py','smoke','--out',job/'demo.npz')
elif task=='physfit':
    py('sim','setup/physx/run.py','race','--targets','setup/targets/chassis.csv',
       '--road','setup/targets/road.npz','--out',job/'race.npz',*opt.get('args',[]))
elif task=='car-rig':
    check()
    archive=work/'model/cars'
    assert json.loads((work/'jobs/carmodel01/result.json').read_text())['ok']
    if any(archive.glob('*/car.usd')):
        raise RuntimeError('Refusing to replace an existing car rig')
    py('usd','cars/build.py','--rig-only','--no-studio','--directory',archive,
       PXR_WORK_THREAD_LIMIT='6')
    for path in archive.glob('*/car.usd'):
        shutil.copyfile(path,out/(path.parent.name+'-rig.usd'))
    if len(list(out.glob('*-rig.usd')))!=4:raise RuntimeError('Expected four rig layers')
elif task=='full-author':
    py('usd','setup/full_probe.py',PXR_WORK_THREAD_LIMIT='8')
elif task=='relook':
    previous=work/'jobs'/opt['source']
    assert json.loads((previous/'result.json').read_text())['ok']
    destination=work/'replay/r01/track'/opt['look']
    if destination.exists():raise RuntimeError("New look name required")
    py('usd','replay/r01/track/look.py','--track',work/'replay/r01/track/Sakhir.usda',
       '--out',destination,'--pilots',previous,'--shot-dir',job,PXR_WORK_THREAD_LIMIT='8')
    assert (job/'dry.usdc').is_file() and (job/'wet.usdc').is_file()
    shutil.copyfile(previous/'return/probe.json',out/'probe.json')
    for f in destination.glob('*.json'):
        if f.stat().st_size<300000:shutil.copyfile(f,out/f.name)
    if opt.get('match'):
        py('usd','setup/match_layer.py',PXR_WORK_THREAD_LIMIT='8')
elif task=='match-stage':
    py('usd','setup/match_layer.py',PXR_WORK_THREAD_LIMIT='8')
elif task=='paint-study':
    source=work/'jobs'/opt['source']
    assert json.loads((source/'result.json').read_text())['ok']
    pictures=json.loads((source/'return/probe.json').read_text())
    for entry in pictures:
        dest=job/(entry['weather']+'-paint.usda')
        py('usd','cars/look.py',source/entry['path'],dest,'--silver-metal',opt.get('metal',.78),
           '--strength',opt.get('strength',1.),PXR_WORK_THREAD_LIMIT='8')
        if '__modal/' in dest.read_text() or '@/work/' in dest.read_text():
            raise RuntimeError('Non-portable worker path in paint layer')
        py('usd','-c',"""from pxr import Usd,UsdGeom
import sys
s=Usd.Stage.Open(sys.argv[1])
assert s and not s.GetCompositionErrors()
assert UsdGeom.Camera.Get(s,'/World/ShotCam') and s.GetPrimAtPath('/World/Track')
assert len(s.GetPrimAtPath('/World/Cars').GetChildren())==4
assert s.GetPrimAtPath('/World/ShotCam').GetAttribute('focalLength').GetNumTimeSamples()>3200
print('Validated camera, track and all four cars on reopen:',sys.argv[1],len(s.GetUsedLayers()))""",dest,
           PXR_WORK_THREAD_LIMIT='8')
        entry['path']=dest.name
        shutil.copyfile(dest,out/dest.name)
    (out/'probe.json').write_text(json.dumps(pictures,indent=2))
elif task=='motion-stage':
    spray=opt.get('spray','warpthin01')
    if spray not in ('warprace01','warpthin01'):raise ValueError('Unverified Warp source')
    required=['physfit02','linksrace01','warprace01','carverify01','paritystage01',spray]
    if opt.get('incidents'):
        if not opt.get('traffic'):raise ValueError("Dry field events require their cars")
        required.append('incidents01')
    if opt.get('traffic'):
        traffic=json.loads((work/'replay/r01/traffic/result.json').read_text())
        if not traffic.get('ok') or traffic.get('phase')!='verified':raise ValueError('Traffic not verified')
    for runname in dict.fromkeys(required):
        rec=json.loads((work/'jobs'/runname/'result.json').read_text())
        if not rec.get('ok'): raise ValueError(runname+': still pending or failed validation')
    cli=['replay/r01/compose.py','--manifest',work/'model/cars/manifest.json',
         '--physics',work/'jobs/physfit02/race.npz','--links',work/'jobs/linksrace01/race_links.npz',
         '--spray',work/'jobs'/spray/'fx/spray.usdc','--cameras',work/'jobs/paritystage01/lenses.csv',
         '--track',work/'replay/r01/track/look01/SakhirPilot.usda','--out',job/'scene']
    if opt.get('traffic'):cli += ['--traffic',work/'replay/r01/traffic/Traffic.usda']
    if opt.get('incidents'):cli += ['--incidents',work/'replay/r01/incidents/incidents.usdc']
    py('usd',*cli,PXR_WORK_THREAD_LIMIT='8')
    py('usd',*cli,'--verify-only',PXR_WORK_THREAD_LIMIT='8')
    shutil.copyfile(job/'scene/composition.json',out/'composition.json')
    shutil.copyfile(work/'model/cars/manifest.json',out/'manifest.json')
    shutil.copyfile(work/'jobs/paritystage01/lenses.csv',out/'lenses.csv')
    for weather in ('dry','wet'):
        shutil.copyfile(job/'scene'/(weather+'.usda'),out/(weather+'.usda'))
    records=[dict(path='scene/'+weather+'.usda',weather=weather,frames=list(range(1094)),studio_linkage=False)
             for weather in ('dry','wet')]
    (out/'probe.json').write_text(json.dumps(records,indent=2))
elif task=='peek-reviews':
    assert os.environ['BH_ACCEL']=='cpu'
    info={}
    for name in opt['names']:
        assert name in ('mistcheck01','veilcheck01') or (name.startswith('wakepreview01-') and name[-1] in '012')
        src=work/'jobs'/name/'evidence'
        frames=sorted(x for x in src.glob('*.jpg') if x.stem.isdigit())
        info[name]=dict(count=len(frames))
        if not frames:continue
        for x in frames:
            if x==frames[0] or x==frames[-1] or int(x.stem) in opt.get('review',[]):
                if x.stat().st_size>60000:shutil.copyfile(x,out/(name+'-'+x.name))
        info[name].update(first=frames[0].name,last=frames[-1].name)
    (out/'progress.json').write_text(json.dumps(info,indent=2))
    print(info,flush=True)
elif task=='wake-veil':
    # Keep the exact liquid budget, emission clocks, impact positions and fan.
    # Rebuild only the apparent area of airborne microdroplets in the two layers.
    assert os.environ['BH_ACCEL']=='cpu' and os.environ['BH_PROFILE']=='usd'
    assert opt['source'] in ['warpwake01','fieldwake01']
    base=work/'jobs'/opt['source']
    assert json.loads((base/'result.json').read_text())['ok']
    mod=Path('/src/setup/warpfx/newwake')
    env={'PYTHONPATH':str(mod)+':'+str(mod.parent)+':/src','PXR_WORK_THREAD_LIMIT':'6'}
    traffic=['--traffic'] if opt['source']=='fieldwake01' else []
    fx=Path('/tmp/veil')
    fx.mkdir()
    py('usd',mod/'author.py',base/'fx/droplets.npz','--out',fx/'spray.usdc',
       '--grains',3,'--filaments',4,'--max-gb',16,'--veil','--veil-rgb',.5,.54,.6,*traffic,**env)
    dst=job/'fx'
    dst.mkdir()
    for name in ['spray.usdc','spray.film.json']:
        shutil.copyfile(fx/name,dst/name)
        assert (dst/name).stat().st_size==(fx/name).stat().st_size
    py('usd',mod/'author.py',dst/'spray.usdc','--verify-only','--veil',*traffic,**env)
    shutil.copyfile(dst/'spray.film.json',out/'spray.film.json')
elif task=='veil-stage':
    assert os.environ['BH_ACCEL']=='cpu'
    original=work/'jobs/miststage01'
    assert json.loads((original/'result.json').read_text())['ok']
    settings=json.loads((original/'options.json').read_text())
    assert settings.pop('mist_optics')['alpha']==.5
    settings['wakes'].update(primary='mainveil01',field='fieldveil01')
    (job/'options.json').write_text(json.dumps(settings))
    py('usd','replay/r01/finish_stage.py',PXR_WORK_THREAD_LIMIT='8')
elif task=='finish-stage':
    py('usd','replay/r01/finish_stage.py',PXR_WORK_THREAD_LIMIT='8')
elif task=='field-wake':
    import hashlib
    assert os.environ['BH_PROFILE']=='fx' and os.environ['BH_ACCEL']=='rtx'
    prior=work/'jobs'/opt['film']
    complete=json.loads((prior/'result.json').read_text())['ok']
    gate=prior/'fx/displacement-verified.json'
    if gate.exists():
        manifest=json.loads(gate.read_text())
        assert manifest['ok'] and manifest['sha256']==hashlib.sha256((prior/'fx/displacement.npz').read_bytes()).hexdigest()
        shutil.copyfile(gate,out/gate.name)
    elif not complete:
        raise RuntimeError('The 14-car water budget has not been verified')
    fx=Path('/tmp/field-wake')
    fx.mkdir()
    mod=Path('/src/setup/warpfx/newwake')
    env={'PYTHONPATH':str(mod)+':'+str(mod.parent)+':/src','PXR_WORK_THREAD_LIMIT':'8'}
    py('sim',mod/'solve.py','--traffic','--film',prior/'fx/displacement.npz',
       '--out',fx,'--packets',opt['packets'],**env)
    py('usd',mod/'author.py',fx/'droplets.npz','--out',fx/'spray.usdc','--traffic',
       '--grains',opt['grains'],'--filaments',opt['filaments'],'--max-gb',opt['max_gb'],**env)
    dst=job/'fx'
    dst.mkdir()
    for item in sorted(fx.iterdir()):
        if item.is_file():
            copy=dst/item.name
            shutil.copyfile(item,copy)
            assert copy.stat().st_size==item.stat().st_size
            if item.suffix=='.json' and item.stat().st_size<500000:
                shutil.copyfile(item,out/item.name)
    py('usd',mod/'author.py',dst/'spray.usdc','--traffic','--verify-only',**env)
    py('usd','-c',"""from pxr import Usd,UsdGeom
import sys,numpy as np
s=Usd.Stage.Open(sys.argv[1])
assert s and not s.GetCompositionErrors() and s.GetTimeCodesPerSecond()==50
for part in ('Fan','Mist'):
    p=UsdGeom.Mesh.Get(s,'/World/TrafficSpray/'+part).GetPointsAttr()
    assert p.GetNumTimeSamples()==1096
    for f in (0,305.499999,305.5,333,640,844,985,1093):
        x=np.asarray(p.Get(f))
        assert x.size>0 and np.isfinite(x).all()
    print(part,p.GetNumTimeSamples(),len(x))""",dst/'spray.usdc',**env)
elif task=='car-verify':
    archive=work/'model/cars'
    if not json.loads((work/'jobs/carrig01/result.json').read_text())['ok']:
        raise RuntimeError('Rigs not ready')
    py('usd','cars/verify.py','--directory',archive,PXR_WORK_THREAD_LIMIT='8')
    shutil.copyfile(archive/'verification.json',out/'verification.json')
    if opt.get('studio'):
        py('usd','cars/build.py','--studio-only','--directory',archive,PXR_WORK_THREAD_LIMIT='8')
        if len(list(archive.glob('*/studio*.usda')))!=12:raise RuntimeError('Expected twelve studios')
elif task=='chip-detail':
    assert os.environ['BH_ACCEL']=='cpu'
    py('usd','replay/r01/incidents/author.py','--physics',work/'jobs/physfit02/race.npz',
       '--with-traffic','--out',job/'all.usdc',BH_ALL_CHIPS='yes',PXR_WORK_THREAD_LIMIT='6')
    py('usd','replay/r01/incidents/full_density.py',PXR_WORK_THREAD_LIMIT='6')
    shutil.copyfile(job/'all.json',out/'all.json')
elif task=='plume-probe':
    assert os.environ['BH_ACCEL']=='cpu'
    for n in opt['frames']:
        assert isinstance(n,int) and 574<=n<=640
        p=work/'jobs/depth31a/field'/f'{n:06}.npz'
        if p.exists():shutil.copyfile(p,out/p.name)
    for runname in ('clear31a-0','clear31a-1','chipcheck01'):
        logs=work/'jobs'/runname/'evidence/render.jsonl'
        if logs.exists():shutil.copyfile(logs,out/(runname+'.jsonl'))
elif task=='smoke-scatter':
    assert os.environ['BH_ACCEL']=='cpu'
    py('usd','replay/r01/incidents/scatter.py')
    if opt.get('clip'):
        run(['ffmpeg','-nostdin','-loglevel','error','-n','-framerate','50','-start_number','586',
             '-i',str(job/'m%06d.png'),'-frames:v','16','-an','-vf','scale=in_range=full:out_range=tv:out_color_matrix=bt709',
             '-c:v','libx264','-threads','4','-crf','13','-pix_fmt','yuv420p','-colorspace','bt709',
             '-color_primaries','bt709','-color_trc','bt709','-movflags','+faststart',str(out/'braking.mp4')])
elif task=='smoke-depth':
    assert os.environ['BH_ACCEL']=='rtx' and os.environ['BH_PROFILE']=='fx'
    py('usd','replay/r01/incidents/cloud_input.py',PXR_WORK_THREAD_LIMIT='8')
    py('sim','replay/r01/incidents/cloud_trace.py')
elif task=='race-only':
    assert os.environ['BH_ACCEL']=='cpu'
    py('usd','replay/r01/race_only.py',PXR_WORK_THREAD_LIMIT='8')
elif task=='onboard-chips':
    assert os.environ['BH_ACCEL']=='cpu' and os.environ['BH_PROFILE']=='usd'
    py('usd','replay/r01/incidents/onboard.py',PXR_WORK_THREAD_LIMIT='6')
elif task=='original-trackside':
    assert os.environ['BH_ACCEL']=='cpu' and os.environ['BH_PROFILE']=='usd'
    py('usd','replay/r01/incidents/trackside.py',PXR_WORK_THREAD_LIMIT='8')
elif task=='native-onboard':
    assert os.environ['BH_ACCEL']=='cpu' and os.environ['BH_PROFILE']=='usd'
    py('usd','replay/r01/native_camera.py','assemble',PXR_WORK_THREAD_LIMIT='6')
elif task=='instruments':
    assert os.environ['BH_ACCEL']=='cpu' and os.environ['BH_PROFILE']=='usd'
    base=work/'jobs/cabinfit03'
    assert json.loads((base/'result.json').read_text())['ok']
    py('usd','cars/instruments.py',base/'onboard.usdc',job/'onboard.usdc',
       '--clock',base/'return/onboard.csv','--report',out/'instruments.json',
       '--readings',out/'readings.csv',PXR_WORK_THREAD_LIMIT='8')
    assert (job/'onboard.usdc').is_file() and len((out/'readings.csv').read_text().splitlines())==440
    for f in ['probe.json','onboard.csv']:shutil.copyfile(base/'return'/f,out/f)
elif task=='cabin-fit':
    assert os.environ['BH_ACCEL']=='cpu' and os.environ['BH_PROFILE']=='usd'
    base=work/'jobs/raceonly01'
    assert json.loads((base/'result.json').read_text())['ok']
    source=json.loads((base/'return/probe.json').read_text())
    assert len(source)==1 and source[0]['frames']==list(range(439))
    assert source[0]['camera']=='/World/Cars/W09_44/ReplayCam'
    assert source[0]['weather']=='dry'
    dest=job/'onboard.usdc'
    py('usd','cars/cabin.py',base/'onboard.usda',dest,'--report',out/'cabin.json',
       PXR_WORK_THREAD_LIMIT='8')
    assert dest.is_file() and (out/'cabin.json').is_file()
    py('usd','-c',"""import sys
from pxr import Usd,UsdGeom
s=Usd.Stage.Open(sys.argv[1])
assert s and not s.GetCompositionErrors()
assert s.GetTimeCodesPerSecond()==50 and s.GetEndTimeCode()==438
assert UsdGeom.Camera.Get(s,'/World/Cars/W09_44/ReplayCam')
assert s.GetPrimAtPath('/World/Cars/W09_44/Cockpit/Halo')
assert not s.GetPrimAtPath('/World/Spray') and not s.GetPrimAtPath('/World/WaterTracks')
print('Reopened dry replay with camera and halo',len(s.GetUsedLayers()))""",dest,PXR_WORK_THREAD_LIMIT='8')
    source[0]['path']=dest.name
    shutil.copyfile(base/'return/onboard.csv',out/'onboard.csv')
    (out/'probe.json').write_text(json.dumps(source))
elif task=='value-units':
    py('rtx','setup/renderer/ovrender.py','render','--out',job/'evidence','--stage',
       'setup/renderer/units.usda','--frames','0,1,2','--linear','--width','256','--height','256',
       '--spp','128','--spi','16','--bounces','1','--no-denoise')
    py('rtx','-c',"""import numpy as np, json, math, sys
from pathlib import Path
p=Path(sys.argv[1]); v=[]
for n in range(3):
    a=np.load(p/'evidence'/f'{n:06}.npy',allow_pickle=False)
    v.append(a[104:152,104:152].mean(axis=(0,1),dtype='f8').tolist())
y=0.5/math.sqrt(1.25)
data=dict(values=v,diffuse_analytic=.5*4*y*math.atan(y)/math.pi)
print(data,flush=True)
(p/'return/units.json').write_text(json.dumps(data))""",job)
elif task=='value-port':
    assert os.environ['BH_ACCEL']=='cpu' and os.environ['BH_PROFILE']=='usd'
    py('usd','replay/r01/value_port.py',PXR_WORK_THREAD_LIMIT='8')
elif task=='value-bind':
    assert os.environ['BH_ACCEL']=='cpu' and os.environ['BH_PROFILE']=='usd'
    py('usd','replay/r01/value_bind.py',PXR_WORK_THREAD_LIMIT='8')
elif task=='track-coat':
    assert os.environ['BH_ACCEL']=='cpu' and os.environ['BH_PROFILE']=='usd'
    py('usd','cars/track_coat.py',PXR_WORK_THREAD_LIMIT='8')
elif task=='coat-baseline':
    assert os.environ['BH_ACCEL']=='cpu' and os.environ['BH_PROFILE']=='usd'
    prior=work/'jobs/bhpairlive01-0'
    assert json.loads((prior/'result.json').read_text())['ok']
    assert opt['frames']==[387,392,404]
    ev=job/'evidence'
    ev.mkdir()
    for n in opt['frames']:
        src=prior/'evidence'/f'{n:06}.npy'
        assert src.is_file()
        (ev/src.name).symlink_to(src)
    py('usd','replay/r01/native_camera.py','trackside')
    py('usd','-c',"""from pxr import Usd, UsdLux, UsdGeom
import sys,collections
mask=Usd.StagePopulationMask(['/World/Track/Floodlights/Lights','/World/Bounce','/World/Traffic/Car_10/Looks'])
st=Usd.Stage.OpenMasked(sys.argv[1],mask)
assert not st.GetCompositionErrors()
heads=[p for p in Usd.PrimRange(st.GetPrimAtPath('/World/Track/Floodlights/Lights')) if p.IsA(UsdLux.RectLight)]
for key in ['inputs:intensity','inputs:specular','inputs:diffuse','inputs:shaping:focus','inputs:width','inputs:height','visibleInPrimaryRay','ghostFactor']:
    print(key,collections.Counter(p.GetAttribute(key).Get() for p in heads).most_common(5))
for p in Usd.PrimRange(st.GetPrimAtPath('/World/Bounce')):
    if p.IsA(UsdLux.RectLight):print(p.GetName(),[p.GetAttribute(k).Get() for k in ['inputs:intensity','inputs:specular','inputs:diffuse','ghostFactor']])
""",prior/'outside.usda',PXR_WORK_THREAD_LIMIT='4')
elif task=='source-caches':
    assert os.environ['BH_ACCEL']=='cpu' and os.environ['BH_PROFILE']=='usd'
    py('usd','setup/cache_handoff.py')
elif task=='production-snapshot':
    assert os.environ['BH_ACCEL']=='cpu' and os.environ['BH_PROFILE']=='usd'
    py('usd','replay/r01/snapshot.py',OMP_NUM_THREADS='1')
elif task=='lamp-frustum':
    assert os.environ['BH_ACCEL']=='cpu' and os.environ['BH_PROFILE']=='usd'
    py('usd','replay/r01/track/lamp_gate.py',PXR_WORK_THREAD_LIMIT='6',OPENBLAS_NUM_THREADS='1')
elif task=='lamp-camera':
    assert os.environ['BH_ACCEL']=='rtx' and os.environ['BH_PROFILE']=='rtx'
    py('rtx','setup/renderer/lamp_render.py',PXR_WORK_THREAD_LIMIT='8')
elif task=='lamp-still':
    assert os.environ['BH_ACCEL']=='cpu' and os.environ['BH_PROFILE']=='usd'
    py('usd','replay/r01/lamp_resolve.py',OMP_NUM_THREADS='1')
elif task=='lamp-stage':
    assert os.environ['BH_ACCEL']=='cpu' and os.environ['BH_PROFILE']=='usd'
    py('usd','replay/r01/track/lamp_faces.py',PXR_WORK_THREAD_LIMIT='8')
elif task=='master-opening':
    assert os.environ['BH_ACCEL']=='cpu' and os.environ['BH_PROFILE']=='usd'
    py('usd','replay/r01/master_opening.py',OMP_NUM_THREADS='1')
elif task in ('master-finish','master-sanity','race-chunk'):
    assert os.environ['BH_ACCEL']=='cpu' and os.environ['BH_PROFILE']=='usd'
    py('usd','replay/r01/master_finish.py',OMP_NUM_THREADS='1')
elif task=='master-stage':
    assert os.environ['BH_ACCEL']=='cpu'
    py('usd','replay/r01/incidents/master_stage.py',PXR_WORK_THREAD_LIMIT='8')
elif task=='contact-fit':
    assert os.environ['BH_ACCEL']=='cpu'
    py('usd','replay/r01/incidents/contact_fit.py',PXR_WORK_THREAD_LIMIT='8')
elif task=='line-surface':
    assert os.environ['BH_ACCEL']=='cpu'
    py('usd','replay/r01/road_material.py',PXR_WORK_THREAD_LIMIT='8')
elif task=='terrain-diffuse':
    assert os.environ['BH_ACCEL']=='cpu' and os.environ['BH_PROFILE']=='usd'
    py('usd','replay/r01/crest/terrain_light.py',PXR_WORK_THREAD_LIMIT='8')
elif task=='verge-dry-review':
    assert os.environ['BH_ACCEL']=='cpu' and os.environ['BH_PROFILE']=='usd'
    py('usd','replay/r01/crest/verge.py',PXR_WORK_THREAD_LIMIT='8')
elif task=='crest-dry-review':
    assert os.environ['BH_ACCEL']=='cpu' and os.environ['BH_PROFILE']=='usd'
    py('usd','replay/r01/crest/dry_review.py',PXR_WORK_THREAD_LIMIT='8')
elif task=='line-fit':
    assert os.environ['BH_ACCEL']=='cpu'
    py('usd','replay/r01/line_fit.py',PXR_WORK_THREAD_LIMIT='8',OMP_NUM_THREADS='12')
elif task=='track-helmets':
    assert os.environ['BH_ACCEL']=='cpu'
    py('usd','replay/r01/helmet_stage.py',PXR_WORK_THREAD_LIMIT='8')
elif task=='track-seat':
    assert os.environ['BH_ACCEL']=='cpu'
    py('usd','replay/r01/track_seat.py',PXR_WORK_THREAD_LIMIT='8')
elif task=='value-still':
    assert os.environ['BH_ACCEL']=='cpu'
    prior=work/'jobs'/opt['name']
    assert prior.name.startswith('valueslive') and json.loads((prior/'options.json').read_text())['source'] in ('ogstraightvalues03','ogstraightvalues04','ogstraightvalues05','ogstraightvalues06','ogstraightvalues09','ogstraightvalues10')
    (job/'evidence').mkdir()
    for n in opt['frames']:
        target=prior/'evidence'/f'{n:06}.npy'
        assert target.is_file()
        (job/'evidence'/target.name).symlink_to(target)
    py('usd','replay/r01/native_camera.py','trackside')
elif task=='paired-demo':
    assert os.environ['BH_ACCEL']=='cpu' and os.environ['BH_PROFILE']=='usd'
    py('usd','replay/r01/compare_live.py')
elif task=='full-light':
    info=work/'jobs'/opt['source']
    assert json.loads((info/'result.json').read_text())['ok']
    for_review=json.loads((info/'return/probe.json').read_text())
    lane=opt['lane']
    pick=for_review[opt['assign'][lane] if 'assign' in opt else lane]
    frame_ids=opt['ranges'][lane] if 'ranges' in opt else opt['frames']
    assert set(frame_ids)<=set(pick['frames'])
    extra=[]
    render_stage=info/pick['path']
    width,height=1920,1080
    port=opt['source'].startswith('ogstraightvalues')
    if port:
        assert opt.get('trackside_optics') and not pick.get('camera') and pick['weather']=='dry'
        extra+=['--bounces','8']
    if opt.get('trackside_optics') and not port:
        assert not pick.get('camera') and pick['weather']=='dry' and opt['source'].startswith('ogstraight')
        assert (work/'jobs/ogscene01/air.exr').is_file()
        gate=job/'outside.usda'
        gate.write_text('''#usda 1.0
(
    defaultPrim = "World"
    metersPerUnit = 1
    upAxis = "Z"
    timeCodesPerSecond = 50
    framesPerSecond = 50
    startTimeCode = 0
    endTimeCode = 1060
    subLayers = [@%s@]
)
over "World" {
    over "Track" {
        over "Night" {
            asset inputs:texture:file = @../ogscene01/air.exr@
            uniform token[] xformOpOrder = []
        }
    }
}
'''%os.path.relpath(render_stage,job))
        if opt.get('coat_sensor'):
            assert opt['source']=='ogstraightcoat02' and frame_ids==[387,392,404]
            assert not opt.get('overscan') and not opt.get('demo')
            # Preserve the native glossy signal while limiting isolated bright
            # outliers. No change to any light, exposure, transform or AOV.
            with gate.open('a') as stage:
                stage.write('''
over "Render" {
    over "Camera" {
        float omni:rtx:pt:fireflyFilter:maxUnexposedIntensityPerSample = 16000
        float omni:rtx:pt:denoising:blendFactor = 0.25
    }
}
''')
            shutil.copyfile(gate,out/'coat-filter.usda')
        render_stage=gate
    if opt.get('overscan'):
        assert opt.get('native_optics') and pick['weather']=='dry' and not opt.get('bare')
        assert pick['camera']=='/World/Cars/W09_44/ReplayCam'
        width,height=2688,1512
        gate=job/'overscan.usda'
        gate.write_text('''#usda 1.0
(
    defaultPrim = "World"
    metersPerUnit = 1
    upAxis = "Z"
    timeCodesPerSecond = 50
    framesPerSecond = 50
    startTimeCode = 0
    endTimeCode = 438
    subLayers = [@%s@]
)
over "World" {
    over "Track" {
        over "Night" {
            uniform token[] xformOpOrder = []
        }
    }
    over "Cars" {
        over "W09_44" {
            over "ReplayCam" {
                float horizontalAperture = 0.1344
                float verticalAperture = 0.0756
            }
        }
    }
}
'''%os.path.relpath(render_stage,job))
        render_stage=gate
    if opt.get('bare'):
        assert pick['weather']=='dry' and opt['source']=='roadwear01'
        bare=job/'clear.usda'
        shutil.copyfile('replay/r01/incidents/SmokeOff.usda',job/'SmokeOff.usda')
        bare.write_text('#usda 1.0\n(\n    defaultPrim = "World"\n    metersPerUnit = 1\n'
                        '    upAxis = "Z"\n    timeCodesPerSecond = 50\n    framesPerSecond = 50\n'
                        '    subLayers = [@./SmokeOff.usda@, @../roadwear01/dry.usda@]\n)\n')
        render_stage=bare
    if pick.get('camera'):extra+=['--camera',pick['camera']]
    timeline=info/pick['timeline'] if pick.get('timeline') else 'setup/targets/cameras.csv'
    if opt.get('schedule'):extra+=['--schedule',json.dumps(opt['schedule'])]
    if opt.get('linear') or opt.get('native_optics') or opt.get('trackside_optics'):extra+=['--linear']
    checks=bool(opt.get('demo') or opt.get('master'))
    if opt.get('master'):
        assert not opt.get('demo') and (opt['source']=='raceonboard01' or opt['source'].startswith('ogstraightvaluesmaster'))
        assert bool(opt.get('overscan'))==(opt['source']=='raceonboard01')
        assert frame_ids==sorted(set(frame_ids)) and len(frame_ids)>0
    if checks:
        assert port or opt['source'] in ('ogstraightprod01','raceonboard01')
        assert pick['weather']=='dry' and opt.get('spp')==32 and opt.get('subframes')==8
        assert opt.get('native_optics') or opt.get('trackside_optics')
    py('rtx','setup/renderer/ovrender.py','render','--out',job/'evidence',
       '--stage',render_stage,'--frames',','.join(str(f) for f in frame_ids),
       '--timeline',timeline,'--width',str(width),'--height',str(height),
       '--spp',opt.get('spp',16),'--spi',min(16,opt.get('spp',16)),'--subframes',opt.get('subframes',3),
       '--denoise','--format','jpg','--quality',97,'--cache','/tmp/bh-shaders',
       '--ev',opt.get('ev',0),*extra,PXR_WORK_THREAD_LIMIT='8',BH_SOURCE_AIR='1' if port else '0',
       BH_MASTER='1' if opt.get('master') else '0')
    shutil.copyfile(job/'evidence/render.jsonl',out/'render.jsonl')
    if checks:
        journal=[json.loads(s) for s in (out/'render.jsonl').read_text().splitlines()]
        assert journal[-1]['event']=='finished'
        assert any(e['event']=='renderer' and e['enable_pathtracing'] and e['active_cuda_gpus']=='0' for e in journal)
        assert any(e['event']=='open' and e['mode']=='PathTracing' and e['aov']=='HdrColor' for e in journal)
        rows=[e for e in journal if e['event']=='frame']
        assert [r['frame'] for r in rows]==frame_ids
        assert all(len(r['samples'])==8 and all(s['converged'] for s in r['samples']) for r in rows)
        assert all((job/'evidence'/f'{n:06d}.npy').is_file() for n in frame_ids)
        print('VALIDATED OVRTX HDR',len(frame_ids),frame_ids[0],frame_ids[-1],flush=True)
    elif opt.get('native_optics'):
        assert pick['camera']=='/World/Cars/W09_44/ReplayCam' and opt['frames']==frame_ids
        py('rtx','replay/r01/native_camera.py','expose')
    if opt.get('trackside_optics') and not checks:
        assert opt['frames']==frame_ids
        py('rtx','replay/r01/native_camera.py','trackside')
    if opt.get('review_motion'):
        py('rtx','replay/r01/review_motion.py',job)
elif task=='gpu-physics':
    check()
    py('sim','setup/warpfx/smoke.py','--device','cuda:0','--out',out/'warp.json')
    py('sim','setup/physx/run.py','sphere','--device','cuda','--out',job/'sphere_cuda.npz')
else:
    raise ValueError('Unknown task '+task)
for p in (job/'evidence').glob('**/*'):
    if (opt.get('overscan') or opt.get('trackside_optics')) and p.suffix.lower()=='.jpg' and p.stem.isdigit():continue
    if opt.get('review_motion') and p.suffix.lower()=='.jpg' and p.stem.isdigit() and int(p.stem) not in opt['stills']:
        continue
    if p.is_file() and p.suffix.lower() in ('.png','.jpg','.json','.log','.txt','.usda') and p.stat().st_size<2500000:
        shutil.copyfile(p,out/p.name)
