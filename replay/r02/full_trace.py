"""Native OVRTX water at all eight shutter times. No synthetic spray layer at the sensor."""
import csv,hashlib,io,json,os,subprocess as sp,tempfile,sys
from pathlib import Path
from argparse import Namespace
import numpy as np
from PIL import Image
from native_camera import frames_for,compile_sensor
from lamp_resolve import load_manifest,combine
from wet_response import job,jobs,out,idx,opts,expose,sha,read
from ground_response import Deck,finish
import ovrender
def digest(b):return hashlib.sha256(b).hexdigest()
def csvrows(f):
    with f.open() as fp:return list(csv.DictReader(fp))
def names():
    return (['replay/r02/'+s+'.py' for s in ('native_stage','water_facets','water_volume','full_base','full_cache','full_trace','wet_response','plume_image','water_side','sideflow','ground_response')]
      +['setup/renderer/ovrender.py','setup/renderer/source_air.py','replay/r01/native_camera.cpp','replay/r01/native_camera.py','replay/r01/lamp_resolve.py','apex/bh_optics.h','apex/bh_response.h','setup/targets/cameras.csv',
      'replay/r02/cover_motion.py','replay/r02/cover_optics.py','replay/r02/lens_flux.py','rain/cover.h'])
pilot=opts['preview'];seq=os.environ.get('BH_PACKET')
code={s:sha(Path(s)) for s in names()}
if not pilot and not seq:
    from full_batch import dispatch
    dispatch(job,opts,code)
    sys.exit(0)
if seq:
    target=Path(seq)
    layer=Path(os.environ['BH_NATIVE_STAGE'])
    world=read(layer/'stage.json')
    label=target.name
    out=target;target.mkdir(exist_ok=True,parents=True)
else:
    layer=jobs/opts['source']
    assert read(layer/'result.json')['ok']
    world=read(layer/'return/stage.json')
    label=layer.name;target=job
assert world['usd_sha256']==sha(layer/'water.usdc')
liquid=world['parameters'].get('droplet_fraction',0)>0
assert world['facet_code']==code['replay/r02/'+('water_volume' if liquid else 'water_facets')+'.py'] and world['author_sha256']==code['replay/r02/native_stage.py']
base=jobs/world['base'];weather=read(base/'return/weather.json');ride=weather['view']=='ride'
assert world['stage_sha256']==weather['root']==sha(base/'wet.usda')
assert weather['verified'] and weather['wheels']==16
stage=layer/'all.usda'
cover=world.get('cover')
if cover:
    assert ride and liquid and cover['script']==code['replay/r02/cover_optics.py']
    assert cover['mdl']==sha(layer/'CoverWater.mdl')
    assert cover['paths']==sha(jobs/cover['source']/'paths.npz')
    with np.load(base/'camera.npz',allow_pickle=False) as z:cover_views=z['views']
    cover_marks={}
timeline=jobs/'raceonboard01/return/onboard.csv' if ride else Path('setup/targets/cameras.csv')
rows=csvrows(timeline)
edit=csvrows(jobs/'raceonly01/return/edit.csv')
meta={r['frame']:r for r in world['frames']}
ids=opts.get('pick') or list(meta);assert set(ids)<=set(meta)
assert sorted(set(ids))==ids
offset=1061 if ride else 0
source_offset=1114 if ride else 0
W,H=weather['size']
deck=jobs/opts['deck']
assert read(deck/'result.json')['ok'] and read(deck/'return/deck.json')['height_sha256']==sha(deck/'height.npz')
lane=jobs/'bhxdeck21'
assert read(lane/'result.json')['ok'] and read(lane/'return/deck.json')['height_sha256']==sha(lane/'height.npz')
ground=Deck(deck/'height.npz');paving=Deck(lane/'height.npz')
plan=read(jobs/'bhqdrymaster02control/result.json')['jobs']
guide={}
for segment in plan:
    if segment['view']!=weather['view']:continue
    if not set(ids).intersection(range(segment['start'],segment['stop'])):continue
    work=jobs/segment['name']
    assert segment['stage']==weather['dry']
    status=read(work/'result.json');assert 'RTX PRO 6000' in status['gpu']
    info=work/'return/frames.json'
    recs={r['stage']:r for r in read(info)} if info.is_file() else {}
    if not pilot:assert status['ok'] and recs
    for n in range(segment['start'],segment['stop']):
        if n in ids:guide[n]=(work,recs.get(n))
assert set(guide)==set(ids)
print('STAGE',label,world['base'],ids[0],ids[-1],len(ids),world['parameters'],flush=True)
os.environ.update(BH_SOURCE_AIR='0' if ride else '1',BH_WET_CUE='1',BH_DECK='1',BH_MASTER='1')
evidence=target/'evidence';evidence.mkdir()
lamps={};records=[];hits={}
def surface(sec,ordinal,wp):
    n=round(sec*50)
    if n not in hits:hits[n]=[np.zeros((H,W),'u1'),0,np.zeros((H,W),'u1')]
    cum=hits[n]
    cum[0]+=ground.hit(wp);cum[1]+=1;cum[2]+=paving.hit(wp)
    if cover:
        view=cover_views[n,cum[1]-1]
        delta=wp[:,:,:3]-view[0];depth=delta@view[3]
        # PtWorldPos may skip a transmitting interface on some builds.
        # Record the measured primary hits separately from authored counts.
        ok=np.abs(depth-cover['distance_m'])<.005
        cover_marks.setdefault(n,[]).append(int(ok.sum()))
    if pilot and ordinal in (2,5,9):
        np.save(evidence/f'surface-{ordinal}.npy',wp,allow_pickle=False)
def timing_sensor(n,shot,linear,samples):
    src=n+source_offset;output=n+offset
    assert shot==edit[output]['shot'] and int(edit[output]['stage_frame'])==n
    assert np.max(np.abs(np.array([r['t_s'] for r in samples])*50.-[r['t'] for r in meta[n]['shutter']]))<1.e-8
    assert len(samples)==8 and all(s['converged'] for s in samples)
    assert linear.shape==(H,W,3) and linear.dtype==np.float32 and np.isfinite(linear).all()
    raw,cnt,drive=hits.pop(n);assert cnt==8
    mask=raw.astype('f4')*.125
    ev=frames_for(src,1920,32,ride)[-1]
    d,old=guide[n]
    p=d/'evidence'/f'{n:06d}.npy';blob=p.read_bytes();sig=digest(blob)
    if old is not None:
        assert old['hdr_sha256']==sig and old['exposure']==ev and old['output']==output and old['source']==src
        assert abs(old['race_s']-float(rows[n]['time']))<1.e-8 and old['shutter_s']==float(rows[n]['shutter'])
    dry=np.load(io.BytesIO(blob),allow_pickle=False)
    assert dry.shape==linear.shape
    rec=dict(frame=n,output=output,source=src,shot=shot,spp=32,bounces=3 if ride else 8,exposure=ev,
        samples=samples,world_sha256=meta[n]['source']['sha256'],motion=meta[n]['source']['motion'],
        race_s=float(rows[n]['time']),shutter_s=float(rows[n]['shutter']),guide_job=d.name,guide_sha256=sig,
        native_linear_sha256=digest(linear.tobytes()),road_coverage=float(mask.mean()),
        render_s=sum(s['render_s'] for s in samples),mask_sha256=digest(raw.tobytes()))
    # Only a ray hitting the road is eligible for the old wet-reflection
    # correction. Never apply the dry/wet brightness limiter to an airborne return.
    rec['contact_mask_sha256']=digest(drive.tobytes())
    if cover:
        rec['cover_surface_hits']=cover_marks.pop(n)
        assert len(rec['cover_surface_hits'])==8
        rec['cover_paths']=[r['cover']['input_sha256'] for r in meta[n]['shutter']]
        rec['cover_beads']=meta[n]['shutter'][3]['cover']['beads']
        print('STAGE LENS hits',n,rec['cover_surface_hits'],rec['cover_beads'],flush=True)
    developed=finish(linear,dry,mask,drive.astype('f4')*.125,ev,shot)
    assert np.array_equal(linear[raw==0],developed[raw==0])
    if pilot:
        np.save(evidence/f'deck-{n:04d}.npy',raw,allow_pickle=False)
        np.save(evidence/f'lane-{n:04d}.npy',drive,allow_pickle=False)
    l=idx[output]['lamp_worker']
    if l:
        if l not in lamps:lamps[l]=load_manifest(jobs/l)
        combine(jobs/l,lamps[l],developed,n,rec,samples)
    rgb=sp.check_output([exe,'gate' if ride else 'expose',str(src),str(ev)],input=developed.tobytes())
    pixels=np.frombuffer(rgb,'u1').reshape(1080,1920,3)
    assert pixels.std()>3
    rec['rgb_sha256']=digest(rgb);rec['mean']=float(pixels.mean())
    rec['white']=float((pixels.min(2)>=249).mean())
    if not np.isfinite(rec['mean']):raise ValueError(rec)
    records.append(rec)
    temp=target/f'frame-{n:04d}.json';temp.write_text(json.dumps(rec))
    if pilot or output in (0,176,230,292,331,400,590,640,750,844,905,947,1000,1061,1151,1279,1349,1499):
        Image.fromarray(pixels).save(out/f'wet-{src:04d}.jpg',quality=98,subsampling=0)
    print('CAMERA verified',output,src,round(rec['render_s'],2),round(rec['mean'],2),round(rec['white'],4),round(rec['road_coverage'],3),flush=True)
    return pixels
def sink(n,pixels):
    dst=target/'sensor';dst.mkdir(exist_ok=True)
    ovrender.save_pixels(dst/f'{n+offset:06d}.png',pixels,100)
with tempfile.TemporaryDirectory() as tmp:
    exe=compile_sensor(Path(tmp))
    args=Namespace(mode='render',stage=stage,camera=weather['camera'],width=W,height=H,frames=ids,
      subframes=8,fps=50.,timeline=timeline,shutter=None,schedule=None,spp=32,spi=16,
      bounces=3 if ride else 8,denoise=True,ev=0.,format='raw',quality=98,overwrite=False,
      cache=Path('/tmp/bh-shaders'),warmup=1,out=evidence,linear=pilot,
      sensor_with_timing=timing_sensor,surface_test=surface)
    try:ovrender.execute(args,sink=sink)
    finally:
        p=evidence/'render-ovrtx.log'
        if p.exists():
            keep=[s[:650] for s in p.read_text(errors='replace').splitlines() if
              any(t in s.lower() for t in ('[error]','airborne','particlefield','gaussian prim loaded','skipping denois','coverwater','lensoptics','lenswater'))]
            (out/'diagnostics.txt').write_text('\n'.join(keep[-160:]))
            for line in keep[-3:]:print('NATIVE log',line[:260],flush=True)
events=[json.loads(x) for x in (evidence/'render.jsonl').read_text().splitlines()]
assert events[-1]['event']=='finished' and any(e['event']=='first_frame_passed' for e in events)
assert any(e['event']=='renderer' and e['enable_pathtracing'] and e['active_cuda_gpus']=='0' and not e['enable_realtimepathtracing'] for e in events)
assert any(e['event']=='open' and e['mode']=='PathTracing' and e['spp']==32 and e['size']==[W,H] and e['denoise'] and e['bounces']==(3 if ride else 8) for e in events)
assert [r['frame'] for r in records]==[r['frame'] for r in events if r['event']=='frame']==ids
assert len(set(r['rgb_sha256'] for r in records))==len(ids) and not hits
assert any('Gaussian prim loaded: /World/Airborne/TyreMist' in s for s in keep)
if liquid:assert any('Gaussian prim loaded: /World/Airborne/LiquidDetail' in s for s in keep)
errors=[s for s in keep if '[error]' in s.lower() and ('airborne' in s.lower() or 'particlefield' in s.lower())]
assert not errors,errors[-3:]
for name in ('render.jsonl','render-product.usda'):(out/name).write_bytes((evidence/name).read_bytes())
report=dict(stage=label,view=weather['view'],stage_sha256=world['usd_sha256'],frames=records,
    scene=world['base'],params=world['parameters'],code=code,cache=world['source'],
    method='Native OVRTX PT at eight shutter positions: geometry for mist, tyre fan, rain and specular water. Pavement-only wet correction by OVRTX world hits. Original atmosphere, OVRTX lamp-face pass and C++ camera.')
if liquid:
    report['method']='OVRTX PT: 3D co-moving liquid scattering, droplet fans, falling rain and mist at eight shutter samples. No directed glint surfaces, emissive dots or added spray image. Original C++ sensor, lamp AOV and pavement response.'
if cover:
    assert not any(('[error]' in s.lower() or 'fail' in s.lower()) and any(k in s.lower() for k in ('coverwater','lensoptics','lenswater')) for s in keep)
    report['cover']=cover
    report['method']+=' Camera-local closed water interfaces with native MDL scattering and an IOR of 1.333. Statistically driven, not a measured bead-impact solve.'
(out/'native.json').write_text(json.dumps(report,indent=1))
print('VERIFIED NATIVE',label,ids[0],ids[-1],len(ids),flush=True)
