"""Verify and assemble already developed sensor images; no further camera pass."""
from pathlib import Path
import hashlib,json,os,subprocess as sp,zipfile
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from PIL import Image

job=Path(os.environ['BH_JOB']);out=job/'return';jobs=job.parent
def read(p):return json.loads(p.read_text())
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
prefix=read(job/'options.json')['prefix']
parts=[jobs/(prefix+'-'+str(i)) for i in range(5)]
tags=set();lookup={};code=None
for i,d in enumerate(parts):
    receipt=read(d/'result.json')
    assert receipt['ok'] and 'RTX PRO 6000' in receipt['gpu'],receipt
    tags.add(receipt['gpu_tag'])
    report=read(d/'return/sensor.json')
    assert report['heads']==1819 and report['vehicle_triangles']==80597052
    assert report['device']['is_cuda'] and report['device']['warp_version']=='1.19.0'
    if not code:code=report['code']
    assert code==report['code']
    assert [r['frame'] for r in report['frames']]==list(range(800+32*i,832+32*i))
    for r in report['frames']:
        n=r['frame'];assert n not in lookup
        assert r['subsamples']==8 and len(r['motion'])==2 and r['shutter_s']==.008
        assert read(d/'sensor'/f'{n}.json')==r
        lookup[n]=(d/'sensor',r)
assert sorted(lookup)==list(range(800,960)) and len(tags)==5
for name,sig in code.items():assert sha(Path(name))==sig,name
dry_tags={read(jobs/f'bhqdrymaster02-{i}/result.json')['device_tag'] for i in range(15)}
assert len(dry_tags)==15 and not tags.intersection(dry_tags)
print('VERIFIED 160 in-worker frames, five distinct water devices',sorted(tags),flush=True)
rain=Path('/src/rain');tools=Path('/tmp')/job.name;tools.mkdir()
for name in ['title.rgba','grip.rgba']:(tools/name).symlink_to(rain/name)
# Same pan, divider equation, title and audio timing as the earlier slider.
cpp=(rain/'wet_line.cpp').read_text()
assert cpp.count('const double cx=divider(f);')==1
cpp=cpp.replace('const double cx=divider(f);','const double cx=divider(55+int(std::round((f-50)*133./62.)));')
cpp=cpp.replace('f>=6&&f<103','f>=3&&f<68').replace('(f-6)/12.f','(f-3)/10.f').replace('(103-f)/15.f','(68-f)/12.f')
sp.run(['g++','-std=c++17','-O3','-x','c++','-','-o',tools/'wipe'],input=cpp.encode(),check=True)
def divider(f):
    u=55+int(np.floor((f-50)*133./62.+.5))
    if u<=55:return -125
    if u>=188:return 2045
    if 110<=u<=134:return 960+(70./24.)*(u-122)
    a,b,x,y,da,db=(55,110,-125,925,0,70./24.) if u<110 else (134,188,995,2045,70./24.,0)
    z=(u-a)/(b-a)
    return x+(y-x)*z*z*(3-2*z)+(b-a)*z*(1-z)*((1-z)*da-z*db)
def pixels(n):
    base,r=lookup[n]
    def load(k):
        with Image.open(base/f'{k}{n}.png') as im:
            assert im.size==(1920,1080) and im.mode=='RGB'
            rgb=im.tobytes()
        assert hashlib.sha256(rgb).hexdigest()==r[k+'_sha256'],(k,n)
        return rgb
    split=int(np.clip(np.round(divider(n-800)),0,1920))
    air=load('air')
    dry=load('dry') if n<=912 else None
    wet=load('wet') if n>=850 else None
    return n,air,(dry if split<1920 else b''),(wet if split>0 else b'')
def encode(target,stream,sound):
    cmd=['ffmpeg','-nostdin','-xerror','-v','error','-f','rawvideo','-pix_fmt','rgb24','-s','1920x1080','-framerate','50','-i','pipe:0']
    if sound:cmd+=['-i',rain/'bts3.wav','-map','0:v','-map','1:a','-af','atrim=0:3.2,afade=t=in:d=0.06,afade=t=out:st=3.02:d=0.18','-c:a','aac','-b:a','256k']
    else:cmd+=['-an']
    cmd+=['-vf','scale=in_range=full:out_range=tv:out_color_matrix=bt709:flags=accurate_rnd+full_chroma_int,format=yuv420p','-c:v','libx264','-threads','5','-preset','slow','-crf','11','-g','50','-color_primaries','bt709','-colorspace','bt709','-color_trc','bt709','-movflags','+faststart',target]
    return sp.Popen(cmd,stdin=stream)
air_file=out/'Bahrain-Warp-Lit-Water-Only-1080p50.mp4'
slide_file=out/'Bahrain-Side-Angle-Rain-Slider-1080p50.mp4'
wipe=sp.Popen([tools/'wipe','0','160','paired'],cwd=tools,stdin=sp.PIPE,stdout=sp.PIPE)
cut=encode(slide_file,wipe.stdout,True);wipe.stdout.close()
plate=encode(air_file,sp.PIPE,False)
with ThreadPoolExecutor(7) as ex:
    for start in range(800,960,16):
        for n,air,dry,wet in ex.map(pixels,range(start,start+16)):
            plate.stdin.write(air);wipe.stdin.write(dry);wipe.stdin.write(wet)
        print('ENCODE verified sensor inputs through',n,flush=True)
wipe.stdin.close();plate.stdin.close()
assert wipe.wait()==0 and cut.wait()==0 and plate.wait()==0
def verify(path):
    meta=json.loads(sp.check_output(['ffprobe','-v','error','-show_streams','-of','json',path]))['streams']
    v=meta[0]
    assert (v['width'],v['height'],v['r_frame_rate'],int(v['nb_frames']))==(1920,1080,'50/1',160)
    assert abs(float(v['duration'])-3.2)<.001 and len(meta)==(2 if path==slide_file else 1)
    if len(meta)==2:assert meta[1]['codec_type']=='audio' and abs(float(meta[1]['duration'])-3.2)<.025
    hashes=sp.check_output(['ffmpeg','-nostdin','-v','error','-xerror','-i',path,'-map','0:v','-f','framemd5','-'],text=True)
    rows=[line.split(',') for line in hashes.splitlines() if line and not line.startswith('#')]
    assert len(rows)==160 and len({r[-1] for r in rows})==160
    assert [int(r[2]) for r in rows]==list(range(160))
    print('VERIFIED VIDEO',path.name,path.stat().st_size,sha(path),flush=True)
    return dict(file=path.name,sha256=sha(path),size=path.stat().st_size,unique_decoded=len(rows),audio=len(meta)>1)
with ThreadPoolExecutor(2) as ex:videos=list(ex.map(verify,[slide_file,air_file]))
summary=dict(videos=videos,interval=[800,959],frames=160,fps=50,shutter_s=.008,hz=240,devices=sorted(tags),dry_devices_in_common=0,
  worker_keys=[p.name for p in parts],lighting='1819 scene heads, geometric single scattering and an assumed glint profile. No lamp shadow rays. Camera visibility uses the full vehicle geometry and road at eight shutter samples.',
  water='Same reconstructed 240 Hz tyre-water paths as the previous pass, checked against saved motion hashes. Additional world-space falling rain is prescribed, not coupled to the road film. Not CFD, telemetry or measured rainfall.',
  optics='The existing OVRTX linear exposures and lamp faces are combined with the fine spray, mist, glints and rain. Original C++ camera response per image in the GPU worker before PNG. Only wipe, audio and video encoding at assembly.')
(out/'verification.json').write_text(json.dumps(summary,indent=2))
with zipfile.ZipFile(out/'Bahrain-Lit-Water-Records.zip','x',compression=zipfile.ZIP_DEFLATED) as z:
    z.write(out/'verification.json','verification.json')
    for d in parts:
        for name in ('result.json','options.json','return/sensor.json','return/water.json','return/primary-frames.csv','return/traffic-frames.csv','return/primary-check.npz','return/traffic-check.npz'):
            z.write(d/name,d.name+'/'+Path(name).name)
    for name in list(code)+['replay/r02/wet_finish.py']:
        if name.startswith('replay/'):z.write(name,'code/'+name)
    z.writestr('code/wipe.cpp',cpp)
print('VERIFIED ASSEMBLY',prefix,flush=True)
