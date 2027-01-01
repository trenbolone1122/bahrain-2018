"""Native OVRTX exposures. Do not import the pxr build from the authoring environment."""
import sys,os,csv,subprocess as sp,hashlib,json,tempfile
from pathlib import Path
import numpy as np
from PIL import Image
from native_camera import frames_for,compile_sensor
from lamp_resolve import load_manifest,combine
from compare_live import transport
job=Path(os.environ['BH_JOB']);jobs=job.parent;out=job/'return';evidence=job/'evidence'
read=lambda p:json.loads(p.read_text())
cfg=read(job/'options.json');view=cfg['view'];ids=cfg['frames'];ride=view=='ride'
bench=view=='bench'
assert view in ('live','ride','bench') and ids==sorted(set(ids)) and min(ids)>=0 and max(ids)<(439 if ride or bench else 1061)
source=jobs/cfg['stage']
assert read(source/'result.json')['ok']
inspect=read(source/'return'/(view+'-inspection.json'))
stage=source/(view+'.usdc')
timeline=jobs/'raceonboard01/return/onboard.csv' if ride or bench else Path('setup/targets/cameras.csv')
with timeline.open() as stream:rows=list(csv.DictReader(stream))
with open('/src/frame-index.csv') as f:index=list(csv.DictReader(f))
w,h,b=(2688,1512,3) if ride else (1920,1080,8)
if bench:b=3
print('STAGE',stage,ids[0],ids[-1],len(ids),flush=True)
cmd=[sys.executable,'-Bu','setup/renderer/ovrender.py','render','--out',evidence,'--stage',stage,
     '--frames',','.join(map(str,ids)),'--timeline',timeline,'--camera',inspect['camera'],
     '--width',str(w),'--height',str(h),'--spp','32','--spi','16','--subframes','8','--bounces',str(b),
     '--denoise','--format','jpg','--quality','97','--cache','/tmp/bh-shaders','--linear']
sp.run(cmd,env=dict(os.environ,BH_SOURCE_AIR='0' if ride or bench else '1',BH_MASTER='1'),check=True)
events=[json.loads(x) for x in (evidence/'render.jsonl').read_text().splitlines()]
assert events[-1]['event']=='finished'
assert any(e['event']=='renderer' and e['enable_pathtracing'] and e['active_cuda_gpus']=='0' for e in events)
assert any(e['event']=='open' and e['mode']=='PathTracing' and e['aov']=='HdrColor' and e['spp']==32 and e['denoise'] and e['bounces']==b for e in events)
assert any(e['event']=='first_frame_passed' for e in events)
rendered={e['frame']:e for e in events if e['event']=='frame'}
assert list(rendered)==ids
assert all(len(e['samples'])==8 and all(s['converged'] for s in e['samples']) for e in rendered.values())
print('PASS OVRTX',len(ids),'frames')
lamps={};records=[]
def resolve(exe,i):
    logged=rendered[i]
    raw=evidence/f'{i:06d}.npy';hdr=np.load(raw,allow_pickle=False)
    assert hdr.shape==(h,w,3) and hdr.dtype==np.float32 and np.isfinite(hdr).all()
    src=i+(1114 if ride or bench else 0);k=i+(1061 if ride or bench else 0)
    assert int(index[k]['stage'])==i and int(index[k]['source'])==src
    rec=dict(output=k,source=src,stage=i,source_job=source.name,worker=job.name,shot=rows[i]['shot'],race_s=float(rows[i]['time']),shutter_s=float(rows[i]['shutter']),spp=32,shutter_positions=8,render_s=sum(r['render_s'] for r in logged['samples']))
    with raw.open('rb') as f:rec['hdr_sha256']=hashlib.file_digest(f,'sha256').hexdigest()
    if index[k]['warp_field']:
        key=index[k]['warp_field'];path=jobs/key/'field'/f'{i:06d}.npz'
        with np.load(path,allow_pickle=False) as data:tau=data['tau']
        hdr=transport(hdr,tau,.52,[.42,.47,.60]);rec.update(warp_field=key,warp_peak=float(tau.max()))
    if not bench and index[k]['lamp_worker']:
        name=index[k]['lamp_worker']
        if name not in lamps:lamps[name]=load_manifest(jobs/name)
        combine(jobs/name,lamps[name],hdr,i,rec,logged['samples'])
    ev=frames_for(src,1920,32,ride or bench)[-1];rec['exposure']=ev
    rgb=sp.check_output([exe,'gate' if ride else 'expose',str(src),str(ev)],input=hdr.tobytes())
    assert len(rgb)==1920*1080*3
    rec['rgb_sha256']=hashlib.sha256(rgb).hexdigest()
    assert np.frombuffer(rgb,'u1')[::20].std()>3
    im=Image.frombytes('RGB',(1920,1080),rgb)
    if cfg.get('proof') or src in [0,176,230,400,590,640,750,844,867,1000,1114,1204,1280,1329,1332,1336,1347,1360,1370,1382,1402,1454,1552]:
        im.save(out/(('bench' if bench else 'dry')+f'-{src:04d}.jpg'),quality=98,subsampling=0)
    records.append(rec)
    return rgb
with tempfile.TemporaryDirectory() as tmp:
    exe=compile_sensor(tmp)
    enc=None
    if not cfg.get('proof'):
        enc=sp.Popen(['ffmpeg','-nostdin','-loglevel','error','-xerror','-f','rawvideo','-pix_fmt','rgb24','-s','1920x1080','-framerate','50','-i','pipe:0','-an','-vf','scale=in_range=full:out_range=tv:out_color_matrix=bt709:flags=accurate_rnd+full_chroma_int,format=yuv420p','-c:v','libx264','-colorspace','bt709','-color_primaries','bt709','-color_trc','bt709','-threads','7','-crf','13','-preset','slow','-g','50','-video_track_timescale','12800',job/'section.mp4'],stdin=sp.PIPE)
    for i in ids:
        rgb=resolve(exe,i)
        if enc:enc.stdin.write(rgb)
        if enc:
            with (job/'preencode.rgb').open('ab') as small:
                small.write(np.frombuffer(rgb,'u1').reshape(1080,1920,3)[::12,::12].tobytes())
    if enc:
        enc.stdin.close();assert enc.wait()==0
    assert len(set(r['rgb_sha256'] for r in records))==len(ids)
    (out/'frames.json').write_text(json.dumps(records,indent=2))
    (out/'render.jsonl').write_bytes((evidence/'render.jsonl').read_bytes())
    print('VERIFIED',len(records))
