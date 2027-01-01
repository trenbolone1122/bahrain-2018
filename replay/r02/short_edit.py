"""Two shots only: the original side slider, then the wet T-camera, 50 Hz."""
from pathlib import Path
import os,io,subprocess as sp,csv,json,hashlib,zipfile,wave
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from PIL import Image
from native_camera import compile_sensor,frames_for
from lamp_resolve import combine,load_manifest
from lens_checkpoint import checked_cover,REFERENCE,RECHECK,PILOT

job=Path(os.environ['BH_JOB']);jobs=job.parent;out=job/'return'
def read(p):return json.loads(p.read_text())
def sha(f):
    with f.open('rb') as stream:return hashlib.file_digest(stream,'sha256').hexdigest()
def digest(blob):return hashlib.sha256(blob).hexdigest()
def rows(f):
    with f.open() as a:return list(csv.DictReader(a))
def run(*args):return sp.check_output(list(map(str,args)))
def call(*args):sp.run(list(map(str,args)),check=True)
def events(p):return [json.loads(s) for s in p.read_text().splitlines()]
def good(d):
    r=read(d/'result.json')
    assert r['ok'] and r['name']==d.name,(d,r.get('error'))
    return r

cfg=read(job/'options.json');dry=jobs/'bhqdryfinish02';good(dry)
approved=read(dry/'return/verification.json')
assert approved['verified'] and approved['sha256']=='a05f8203be7dac005e14fbf1192f829f16e600a46cd740ad7bb932f3529fc408'
dryidx=rows(dry/'frame-index.csv')
assert all(r['shot']=='S4' and int(r['stage'])==i and int(r['source'])==i for i,r in enumerate(dryidx[800:960],800))
assert all(r['shot']=='ONBOARD' and int(r['stage'])==i and int(r['source'])==i+1114 for i,r in enumerate(dryidx[1061:1221]))
drytimes={}
for x in approved['sections']:
    off=1061 if x['view']=='ride' else 0
    if not any(x['start']+off<b and x['stop']+off>u for u,b in [(800,960),(1061,1221)]):continue
    origin=jobs/x['name'];good(origin)
    for e in events(origin/'return/render.jsonl'):
        if e['event']!='frame':continue
        i=e['frame']+off
        if 800<=i<960 or 1061<=i<1221:drytimes[i]=e['samples']
assert len(drytimes)==320 and all(len(a)==8 and all(t['converged'] for t in a) for a in drytimes.values())

rain=Path('/src/rain');tmp=Path('/tmp')/job.name;tmp.mkdir()
# Reuse the original slider easing, title, control art and transition clocks.
# No RAIN_GLASS define: OVRTX has already rendered the camera water.
old=Path('replay/r02/wet_finish.py').read_text()
graphics=old[old.index("for name in ['title.rgba','grip.rgba']"):old.index('def pixels(n):')]
tools=tmp;exec(compile(graphics,'original_wipe','exec'))
assert 'cover::apply' in cpp and '#ifdef RAIN_GLASS' in cpp and '#define RAIN_GLASS' not in cpp
# C++ round() is halfway away from zero. Use a direct probe of the shared
# C++ function to avoid one-column rounding differences at subpixel edges.
probe=cpp[:cpp.index('int main(')]+'''int main(){
    for(int f=0;f<320;f++){
        const double cx=divider(55+int(std::round((f-50)*133./62.)));
        cout<<clamp(int(round(cx)),0,1920)<<" ";
    }
}'''
sp.run(['g++','-O2','-std=c++17','-x','c++','-','-o',tmp/'split'],input=probe.encode(),check=True)
edges=np.fromstring(run(tmp/'split').decode(),sep=' ',dtype='i4')
assert len(edges)==320 and np.all(np.diff(edges)>=0) and np.all(edges[160:]==1920)
assert np.array_equal(np.flatnonzero(edges<1920),np.arange(107))
assert np.array_equal(np.flatnonzero(edges>0),np.arange(56,320))
assert all(int(np.clip(round(divider(k)),0,1920))==v for k,v in enumerate(edges))

if cfg.get('plates'):
    exe=compile_sensor(tmp);seen={};lamps={};records=[]
    (job/'plates').mkdir()
    for n in range(800,907):
        d=dryidx[n];assert not d['warp_field']
        l=d['lamp_worker']
        if l and l not in lamps:lamps[l]=load_manifest(jobs/l)
    def prepare(n):
        d=dryidx[n];file=jobs/d['worker']/'evidence'/f'{n:06d}.npy'
        b=file.read_bytes();assert digest(b)==d['hdr_sha256']
        hdr=np.load(io.BytesIO(b),allow_pickle=False)
        assert hdr.shape==(1080,1920,3)
        lamp=d['lamp_worker'];e={}
        if lamp:combine(jobs/lamp,lamps[lamp],hdr,n,e,drytimes[n])
        assert e.get('lamp_sha256','')==d['lamp_sha256']
        ev=float(d['exposure']);assert ev==frames_for(n,1920,32,False)[-1]
        pixels=sp.check_output([exe,'expose',str(n),str(ev)],input=hdr.tobytes())
        assert len(pixels)==6220800 and digest(pixels)==d['rgb_sha256'],n
        im=Image.frombytes('RGB',(1920,1080),pixels)
        im.save(job/'plates'/f'{n}.png',compress_level=2)
        return dict(n=n,rgb=d['rgb_sha256'],linear=d['hdr_sha256'],worker=d['worker'],exposure=ev)
    records.append(prepare(800));print('VERIFIED opening RGB',records[0],flush=True)
    with ThreadPoolExecutor(5) as pool:
        for f in pool.map(prepare,range(801,907)):
            records.append(f)
            if f['n']%25==0:print('ENCODE original frames through',f['n'],flush=True)
    assert len(records)==107 and len(set(r['rgb'] for r in records))==107
    (out/'dry.json').write_text(json.dumps(dict(original=approved['sha256'],matched=107,frames=records,
        source_wipe=sha(rain/'wet_line.cpp'),clip_wipe=digest(cpp.encode()),edge=edges.tolist()),indent=1))
    print('VERIFIED original slider plate interval 800..906',flush=True)
    raise SystemExit

plates=jobs[cfg['dryplates']];good(plates)
prev=read(plates/'return/dry.json')
assert prev['matched']==107 and prev['original']==approved['sha256']
assert prev['source_wipe']==sha(rain/'wet_line.cpp') and prev['clip_wipe']==digest(cpp.encode()) and prev['edge']==edges.tolist()
parts=cfg['parts'];wet={};plan=[];files=[];authors=[];devices=set();proof={}
assert [t for c in parts for t in range(c['first'],c['stop'])]==list(range(856,960))+list(range(1061,1221))
for view in ('live','ride'):
    d=jobs/('bhxbase21-'+view);good(d);r=read(d/'return/weather.json')
    assert r['verified'] and r['halo'] and r['wheels']==16 and r['view']==view
    assert r['same_camera_and_car_samples']==8*r['frames']
    assert r['root']==sha(d/'wet.usda') and r['clock_sha256']==sha(d/'camera.npz')
    files.append((d/'return/weather.json',d.name+'/weather.json'))
    proof[view]=r
warp={}
for k in (2,3):
    d=jobs/('bhxwater21-'+str(k));good(d);z=read(d/'return/world.json')
    assert z['device']['is_cuda'] and z['hz']==240
    for a in z['frames']:warp[a['output']]=a
    files.extend([(d/'result.json',d.name+'/result.json'),(d/'return/world.json',d.name+'/world.json')])
cover=jobs/'bhxcover30';good(cover)
cover_meta=read(cover/'return/motion.json')
assert cover_meta['paths_sha256']==sha(cover/'paths.npz') and cover_meta['clock_sha256']==proof['ride']['clock_sha256']
with np.load(cover/'paths.npz',allow_pickle=False) as f:
    start=f['offset'];traces=f['paths']
    hashes=[digest(traces[a:b].tobytes()) for a,b in zip(start[:1280],start[1:1281])]
assert len(hashes)==1280
if any('lens_recheck' in p['options'] for p in parts):
    for name in (REFERENCE,RECHECK):
        good(jobs/name)
        for f in ('return/stage.json','all.usda','CoverWater.mdl'):
            files.append((jobs/name/f,'lens-check/'+name+'/'+Path(f).name))
    files.append((jobs/PILOT/'return/native.json','lens-check/pilot.json'))
    files.append((Path('replay/r02/cover_optics.py'),'lens-check/cover_optics.py'))
for item in parts:
    name=item['key'];work=jobs/name;rc=good(work);o=read(work/'options.json')
    assert o==item['options'] and not o['preview'] and 'RTX PRO 6000' in rc['gpu']
    devices.add(rc['device_tag']);rt=work/'return'
    v=read(rt/'native.json');st=read(work/'stage.json');look=read(jobs/o['pilot']/'return/native.json')
    expected_cover=checked_cover(jobs,o,look,v['code'])
    assert v['params']==st['parameters']==look['params']
    assert v['stage_sha256']==st['usd_sha256'] and v['cache']==o['cache'] and v['scene']==o['base']
    view=v['view'];ride=view=='ride';setting=proof[view]
    assert ride==(item['first']>=1061) and st['stage_sha256']==setting['root']
    assert v['params']['droplet_fraction']>0 and 'facets' not in v['params'] and 'packet_response' not in v['params']
    assert ('cover' in v)==('cover' in st)==ride
    if ride:
        assert o['pilot']=='bhxlook30-lens' and v['cover']==expected_cover==st['cover']
        assert v['cover']['paths']==cover_meta['paths_sha256'] and sha(work/'CoverWater.mdl')==v['cover']['mdl']
        assert v['cover']['mesh']==setting['camera']+'/CoverWater' and v['cover']['ior']==1.333
    if v['params'].get('skins'):
        assert not ride and st['surface_mdl']==sha(work/'WaterParcel.mdl')
        assert st['surface_code']==sha(Path('replay/r02/parcel_skin.py'))
        files.append((work/'WaterParcel.mdl',name+'/WaterParcel.mdl'))
    logs=events(rt/'render.jsonl');diag=(rt/'diagnostics.txt').read_text()
    assert 'Gaussian prim loaded: /World/Airborne/TyreMist' in diag
    assert 'Gaussian prim loaded: /World/Airborne/LiquidDetail' in diag
    assert not any('[error]' in t.lower() and any(needle in t.lower() for needle in ('airborne','waterparcel','coverwater','liquidparcel')) for t in diag.splitlines())
    setup=next(e for e in logs if e['event']=='open')
    assert any(e['event']=='renderer' and e['active_cuda_gpus']=='0' and e['enable_pathtracing'] and not e['enable_realtimepathtracing'] for e in logs)
    assert logs[-1]['event']=='finished' and any(e['event']=='first_frame_passed' for e in logs)
    assert setup['mode']=='PathTracing' and setup['aov']=='HdrColor' and setup['denoise'] and setup['spp']==32
    assert setup['bounces']==(3 if ride else 8) and setup['size']==setting['size'] and setup['camera']==setting['camera']
    frames=[e for e in logs if e['event']=='frame']
    assert [e['frame'] for e in frames]==o['frames']
    assert [f['output'] for f in v['frames']]==list(range(item['first'],item['stop']))
    for e,f,auth in zip(frames,v['frames'],st['frames'],strict=True):
        i=f['output'];n=f['frame'];d=dryidx[i];w=warp[i]
        assert i not in wet and n==int(d['stage'])==e['frame']==auth['frame']==w['frame']
        assert f['source']==int(d['source']) and f['shot']==d['shot']==('ONBOARD' if ride else 'S4')
        assert f['exposure']==float(d['exposure']) and f['guide_sha256']==d['hdr_sha256'] and f['guide_job']==d['worker']
        assert f.get('lamp_sha256','')==d['lamp_sha256'] and abs(f['race_s']-float(d['race_s']))<1e-8
        assert f['world_sha256']==w['sha256'] and f['motion']==w['motion'] and w==auth['source']
        assert f['samples']==e['samples'] and len(f['samples'])==len(auth['shutter'])==8 and all(s['converged'] for s in f['samples'])
        ts=[s['t_s'] for s in f['samples']]
        assert ts==[s['t_s'] for s in drytimes[i]] and np.max(np.abs(np.array(ts)*50-[s['t'] for s in auth['shutter']]))<1e-8
        assert all(q['live_droplets'] and q['rain'] and q['fan_live'] and q['mist_live'] for q in auth['shutter'])
        assert all(('cover' in q)==ride for q in auth['shutter'])
        if ride:
            assert f['cover_paths']==hashes[8*n:8*(n+1)]==[q['cover']['input_sha256'] for q in auth['shutter']]
            assert len(f['cover_surface_hits'])==8 and min(f['cover_surface_hits'])>0 and f['cover_beads']>0
        else:assert 'cover_paths' not in f and 'cover_surface_hits' not in f
        if v['params'].get('skins'):
            for q in auth['shutter']:
                surface=q['surfaces']
                assert surface['live']>0 and abs(surface['total_before_m2']-surface['total_after_m2'])<max(.00001,surface['total_before_m2']*.0001)
        assert 14.<f['mean']<241. and f['white']<.48 and f['rgb_sha256']!=d['rgb_sha256']
        wet[i]=(work/'packet/sensor'/f'{i:06d}.png',f)
    for file in ('result.json','options.json','author.json','stage.json','return/native.json','return/diagnostics.txt','return/render.jsonl','recipe.usda'):
        files.append((work/file,name+'/'+Path(file).name))
    if ride:files.append((work/'CoverWater.mdl',name+'/CoverWater.mdl'))
    authors.append(dict(job=name,device=rc['device_tag'],look=o['pilot'],view=view,seconds=rc['seconds'],parameters=v['params']))
assert len(wet)==len(set(r['rgb_sha256'] for p,r in wet.values()))==264
print('VERIFIED two angles only',len(wet),'native wet exposures and',prev['matched'],'dry exposures',flush=True)
def frame_pixels(j):
    i=j+800 if j<160 else j-160+1061
    split=int(edges[j]);dryrow=dryidx[i]
    def load(p,h):
        with Image.open(p) as image:
            assert image.size==(1920,1080) and image.mode=='RGB'
            rgb=image.tobytes()
        assert digest(rgb)==h,(j,i,p)
        return rgb
    b=load(plates/'plates'/f'{i}.png',dryrow['rgb_sha256']) if split<1920 else b''
    path,info=wet.get(i,(None,{}))
    a=load(path,info['rgb_sha256']) if split else b''
    row=dict(frame=j,src=int(dryrow['source']),shot=dryrow['shot'],time_s=j/50.,split=split,dry=dryrow['rgb_sha256'] if b else '',
        wet=info.get('rgb_sha256',''),water=info.get('world_sha256',''),lens=info.get('cover_beads',0),
        primary_hits=sum(info.get('cover_surface_hits',[])),seconds=info.get('render_s',0))
    assert bool(row['primary_hits'])==(j>=160)
    return row,b,a

target=out/'Bahrain-2018-Side-Slider-and-Wet-Onboard.mp4'
wipe=sp.Popen([tmp/'wipe','0','320','paired'],cwd=tmp,stdin=sp.PIPE,stdout=sp.PIPE)
sound=rain/'bts3.wav'
assert abs(float(run('ffprobe','-v','error','-show_entries','format=duration','-of','csv=p=0',sound))-6.4)<.0001
cut=sp.Popen(['ffmpeg','-nostdin','-xerror','-v','error','-f','rawvideo','-pix_fmt','rgb24','-s','1920x1080','-framerate','50','-i','pipe:0',
    '-i',sound,'-map','0:v','-map','1:a','-vf','scale=in_range=full:out_range=tv:out_color_matrix=bt709:flags=accurate_rnd+full_chroma_int,format=yuv420p',
    '-c:v','libx264','-threads','10','-crf','11','-preset','slow','-g','50','-force_key_frames','3.200','-video_track_timescale','12800',
    '-colorspace','bt709','-color_primaries','bt709','-color_trc','bt709','-c:a','aac','-b:a','320k','-ar','48000','-movflags','+faststart',target],stdin=sp.PIPE)
seen=set();refs=[]
def deliver():
    for j in range(320):
        buf=wipe.stdout.read(6220800);assert len(buf)==6220800
        rgb=np.frombuffer(buf,'u1').reshape(1080,1920,3)
        h=digest(buf);assert h not in seen;seen.add(h)
        if j>=160:assert h==wet[1061+j-160][1]['rgb_sha256'],j
        if j in (0,160,161,278,319,147,84):Image.fromarray(rgb).save(job/f'proof-{j:03d}.jpg',quality=98,subsampling=0)
        refs.append((h,rgb[::12,::12].copy()))
        cut.stdin.write(buf)
    assert not wipe.stdout.read(1)
    cut.stdin.close()
with ThreadPoolExecutor(6) as pool:
    reader=pool.submit(deliver)
    for a in range(0,320,16):
        for row,d,w in pool.map(frame_pixels,range(a,a+16)):
            plan.append(row)
            if d:wipe.stdin.write(d)
            if w:wipe.stdin.write(w)
        if len(plan)%80==0:print('ENCODE checked',len(plan),flush=True)
    wipe.stdin.close();reader.result()
assert wipe.wait()==0 and cut.wait()==0 and len(seen)==320
v,a=json.loads(run('ffprobe','-v','error','-show_streams','-of','json',target))['streams']
assert (v['width'],v['height'],v['r_frame_rate'],int(v['nb_frames']))==(1920,1080,'50/1',320)
assert abs(float(v['duration'])-6.4)<1.e-6 and abs(float(a['duration'])-6.4)<.025
assert int(a['sample_rate'])==48000 and a['channels']==2
markers=json.loads(run('ffprobe','-v','error','-select_streams','v','-show_frames','-show_entries','frame=best_effort_timestamp_time,key_frame','-of','json',target))['frames']
assert len(markers)==320 and markers[160]['key_frame']==1
assert np.max(np.abs(np.array([float(r['best_effort_timestamp_time']) for r in markers])-np.arange(320)/50.))<1.e-6
audio=np.frombuffer(run('ffmpeg','-nostdin','-v','error','-xerror','-i',target,'-vn','-f','f32le','pipe:1'),'<f4').reshape(-1,2)
assert np.isfinite(audio).all() and len(audio)>=307200 and np.min(np.sqrt(np.mean(audio[:307200].reshape(32,-1)**2,1)))>.00001
unique=set()
with sp.Popen(['ffmpeg','-v','error','-xerror','-nostdin','-i',target,'-an','-fps_mode','passthrough','-pix_fmt','rgb24','-f','rawvideo','pipe:1'],stdout=sp.PIPE) as dec:
    for j,row in enumerate(plan):
        raw=dec.stdout.read(6220800);h=digest(raw);assert len(raw)==6220800 and h not in unique
        unique.add(h);pixels=np.frombuffer(raw,'u1').reshape(1080,1920,3)
        delta=float(np.mean(abs(pixels[::12,::12].astype('i2')-refs[j][1])))
        assert delta<8. and pixels.std()>3,(j,delta)
        row.update(decoded=h,original=refs[j][0],mae=round(delta,5))
        if j%80==0:sheet=Image.new('RGB',(2560,1152))
        sheet.paste(Image.fromarray(pixels).resize((256,144),Image.Resampling.BOX),(256*(j%10),144*((j//10)%8)))
        if j%80==79:sheet.save(out/f'scan-{j//80}.jpg',quality=92)
    assert not dec.stdout.read(1) and dec.wait()==0
assert len(unique)==320 and plan[161]['src']==1115
assert sum(r['shot']=='S4' for r in plan)==160 and sum(r['shot']=='ONBOARD' for r in plan)==160
with (job/'timing.csv').open('w') as f:
    w=csv.DictWriter(f,fieldnames=list(plan[0]));w.writeheader();w.writerows(plan)
proofs=dict(file=target.name,sha256=sha(target),bytes=target.stat().st_size,frames=len(plan),width=1920,height=1080,fps=50,seconds=6.4,
    cut=160,side_source=[800,959],onboard_source=[1114,1273],matched_dry=107,wet_side=104,wet_onboard=160,
    distinct_decoded=len(unique),max_mae=max(r['mae'] for r in plan),audio_48k_stereo=True,verified=True,
    lens_model='Wet onboard only: OVRTX refractive interfaces and the original seeded bead motion with arrivals responding to nearby Warp spray. Not individual measured impacts.',
    method='Two views, not a lap. Native OVRTX mist, moving spray, falling rain and wet road; 32 samples at each of eight shutter times. Same driving lines, reconstructed from footage. Separate road-response correction, lamp AOV and original C++ sensor. The existing side wipe and sound were reused. No added water image, no resolution upscaling or synthetic frames.',
    devices=sorted(devices),workers=authors,audio_input_sha256=sha(sound),wipe_sha256=digest(cpp.encode()))
(out/'verification.json').write_text(json.dumps(proofs,indent=1))
with zipfile.ZipFile(out/'Bahrain-2018-Two-View-Checks.zip','x',compression=zipfile.ZIP_DEFLATED) as z:
    z.write(out/'verification.json','verification.json');z.write(job/'timing.csv','timing.csv')
    z.write(plates/'return/dry.json','dry.json');z.write(cover/'return/motion.json','cover/motion.json')
    z.write(jobs/cover_meta['probe']/'return/lens.json','cover/lens.json')
    for f,p in files:z.write(f,p)
    z.writestr('wipe.cpp',cpp)
print('VERIFIED SLIDER',proofs['sha256'],proofs['bytes'],len(unique),proofs['max_mae'],flush=True)
