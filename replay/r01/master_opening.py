"""Read complete chronological HDR frames from the still-running production job."""
from pathlib import Path
import hashlib,json,os,subprocess as sp,tempfile
from concurrent.futures import ThreadPoolExecutor
from collections import deque
import numpy as np
from PIL import Image
from native_camera import compile_sensor
from compare_live import camera

job=Path(os.environ['BH_JOB'])
out=job/'return'
src=job.parent/'masterlive01a'
options=json.loads((job/'options.json').read_text())
count=options['count']
lamps=options.get('lamp')
samples={}
if lamps:
    from lamp_resolve import combine,load_manifest
    worker=job.parent/lamps
    status=json.loads((worker/'result.json').read_text())
    assert status['ok'] or (count==48 and options.get('partial') and 'error' not in status and 'code' not in status)
    lamp_records=load_manifest(worker)
    assert all(i in lamp_records for i in range(count))
assert 0<count<=180
cfg=json.loads((src/'options.json').read_text())
assert cfg['master'] and cfg['source']=='ogstraightvaluesmaster03' and cfg['frames'][:count]==list(range(count))
base=src/'evidence'
sequence=[]
for line in (base/'render.jsonl').read_text().splitlines():
    event=json.loads(line)
    if event['event']=='open':
        assert event['mode']=='PathTracing' and event['aov']=='HdrColor' and event['spp']==32
        assert event['camera']=='/World/ShotCam' and event['size']==[1920,1080] and event['fps']==50
        opened=event
    if event['event']=='frame':
        n=len(sequence)
        assert event['frame']==n and len(event['samples'])==8 and all(x['converged'] for x in event['samples'])
        assert abs(sum(x['t_s'] for x in event['samples'])/8-n/50)<1e-7
        sequence.append(dict(frame=n,render_elapsed_s=event['elapsed_s']))
        samples[n]=event['samples']
        if len(sequence)==count:break
assert opened and len(sequence)==count
assert not Path('/comparison/broadcast.mp4').exists()
dst=out/('Bahrain-Opening-0000-%04d.mp4'%(count-1))
if lamps:dst=out/('Bahrain-Floodlights-0000-%04d.mp4'%(count-1))
preview=[]
def picture(n):
    entry=sequence[n]
    p=base/f'{n:06d}.npy'
    hdr=np.load(p,allow_pickle=False)
    if lamps:
        entry['base_sha256']=hashlib.sha256(p.read_bytes()).hexdigest()
        if n==0:
            check={}
            camera(exe,n,hdr,check,job.parent)
            assert check['rgb_sha256']=='cafa6f31aa3a00147fa0321d68a4094b150fc4ce95ce5ea75c778319f5aa3b3b'
        combine(worker,lamp_records,hdr,n,entry,samples[n])
    im=camera(exe,n,hdr,entry,job.parent)
    if lamps and n in (0,47,90,135,count-1):
        im.save(out/f'Bahrain-Floodlights-{n:04d}.png',compress_level=3)
    assert im.size==(1920,1080) and np.asarray(im)[::12,::12].std()>3
    return im
with tempfile.TemporaryDirectory() as loc:
    exe=compile_sensor(Path(loc))
    cmd=['ffmpeg','-nostdin','-v','error','-xerror','-f','rawvideo','-pix_fmt','rgb24','-s','1920x1080',
         '-framerate','50','-i','pipe:0','-i','/sound/race.wav','-map','0:v','-map','1:a',
         '-vf','scale=in_range=full:out_range=tv:out_color_matrix=bt709:flags=accurate_rnd+full_chroma_int,format=yuv420p',
         '-af',f'atrim=start_sample=0:end_sample={count*960},asetpts=PTS-STARTPTS,afade=t=out:st={count/50-.012:.3f}:d=0.012',
         '-c:v','libx264','-profile:v','high','-level:v','4.2','-threads','10','-g','50','-crf','13','-preset','medium',
         '-color_primaries','bt709','-color_trc','bt709','-colorspace','bt709',
         '-c:a','aac','-b:a','320k','-movflags','+faststart',dst]
    with sp.Popen(cmd,stdin=sp.PIPE) as writer,ThreadPoolExecutor(max_workers=6) as pool:
        queue=deque()
        def send():
            n,f=queue.popleft()
            im=f.result()
            preview.append(np.asarray(im)[::10,::10].copy())
            writer.stdin.write(im.tobytes())
            if n%25==0 or n==count-1:print('Opening',n,flush=True)
        for n in range(count):
            queue.append((n,pool.submit(picture,n)))
            if len(queue)>=8:send()
        while queue:send()
        writer.stdin.close()
        assert writer.wait()==0
assert len({r['rgb_sha256'] for r in sequence})==count
if lamps:
    assert sequence[0]['lamp_pixels']>250 and sequence[0]['peak_lamp_radiance']>100
    assert sequence[0]['rgb_sha256']!='cafa6f31aa3a00147fa0321d68a4094b150fc4ce95ce5ea75c778319f5aa3b3b'
else:
    assert sequence[0]['rgb_sha256']=='cafa6f31aa3a00147fa0321d68a4094b150fc4ce95ce5ea75c778319f5aa3b3b'
streams=json.loads(sp.check_output(['ffprobe','-v','error','-show_entries',
    'stream=codec_type,width,height,r_frame_rate,nb_frames,duration,sample_rate','-of','json',dst]))['streams']
assert len(streams)==2 and streams[0]['width']==1920 and streams[0]['height']==1080
assert streams[0]['r_frame_rate']=='50/1' and int(streams[0]['nb_frames'])==count
assert streams[1]['sample_rate']=='48000' and all(abs(float(r['duration'])-count/50)<.022 for r in streams)
with sp.Popen(['ffmpeg','-nostdin','-xerror','-v','error','-threads','6','-i',dst,'-an',
               '-vf','scale=in_color_matrix=bt709:in_range=tv:out_range=full','-pix_fmt','rgb24','-f','rawvideo','pipe:1'],stdout=sp.PIPE) as proc:
    for i in range(count):
        rgb=np.frombuffer(proc.stdout.read(1920*1080*3),np.uint8).reshape(1080,1920,3)
        err=np.abs(rgb[::10,::10].astype('i2')-preview[i]).mean()
        assert err<12,(i,err)
        sequence[i]['decode_mae']=float(err)
    assert not proc.stdout.read(1) and proc.wait()==0
(out/'opening.json').write_text(json.dumps(dict(source=src.name,frames=sequence,render=opened,
    streams=streams,sha256=hashlib.sha256(dst.read_bytes()).hexdigest()),indent=2))
print('Verified',count,'in sequence',streams,flush=True)
