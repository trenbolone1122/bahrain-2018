"""Validate native OptiX denoising and the 1080p50 production output path on OVRTX."""
import json, os, subprocess as sp, sys, time, shutil
from pathlib import Path
import numpy as np
from PIL import Image
from renderer import ovrender
work=Path(os.environ['BH_JOB'])
result=Path(os.environ['BH_OUT'])
cache=Path('/tmp/bh-shaders')
def record(name,data):
    (result/name).write_text(json.dumps(data,indent=2))
def command(cmd,log):
    print('RUN',*map(str,cmd),flush=True)
    with log.open('w') as fd:
        p=sp.run(cmd,stdout=fd,stderr=sp.STDOUT)
    if p.returncode:
        print(log.read_text(errors='replace')[-2800:],flush=True)
        raise RuntimeError(f'{log.name} exit {p.returncode}')
def run(tag,*args):
    folder=work/tag
    folder.mkdir(exist_ok=True)
    path=work/(tag+'.log')
    try:
        command([sys.executable,'-u','setup/renderer/ovrender.py',*args,'--out',folder,'--cache',cache],path)
    finally:
        logs=[*folder.glob('*-ovrtx.log'),path]
        errors=[]
        for f in logs:
            errors.extend(line[:400] for line in f.read_text(errors='replace').splitlines()
                          if ('[Error]' in line or 'failed to load' in line.lower() or 'OPTIX_ERROR' in line))
        record(tag+'-errors.json',errors[-24:])
        for f in folder.glob('*.jsonl'):shutil.copyfile(f,result/(tag+'-'+f.name))
    failed=[e for e in errors if any(x in e.lower() for x in ('denois','optix','nvoptix.bin'))]
    if failed:raise RuntimeError(failed[-1])
    return folder
def noise(a):
    # Uniform, unoccluded upper strip of ground. Compare adjacent luminances.
    y=a[12:68,20:620].astype(np.float32) @ np.array([.2126,.7152,.0722])
    return float(np.std(np.diff(y,axis=1))/np.sqrt(2))
def avg(path):
    return np.asarray(Image.open(path).convert('RGB'))
def main():
    on=run('enabled','smoke','--denoise','--spp','8','--spi','4')
    off=run('disabled','smoke','--no-denoise','--spp','8','--spi','4')
    metrics=[]
    for i in (0,25):
        name='smoke-%06d.png'%i
        a,b=avg(off/name),avg(on/name)
        before,after=noise(a),noise(b)
        mae=float(np.abs(a.astype(np.float32)-b).mean())
        metrics.append(dict(frame=i,raw_sigma=before,filtered_sigma=after,mae=mae))
        if i==0:
            Image.fromarray(np.concatenate([a,b],axis=1)).save(result/'denoise-ab.png')
        shutil.copyfile(on/name,result/name)
    record('ab.json',metrics)
    print("A/B",metrics,flush=True)
    if not all(m['mae']>0.01 and m['filtered_sigma']<m['raw_sigma']*.92 for m in metrics):
        raise RuntimeError('Denoising effect not demonstrated on the two same-budget frames')
    stage=on/'probe.usda'
    stage_text=stage.read_text().replace('endTimeCode = 25','endTimeCode = 49').replace('25: (1.42','49: (1.42')
    movie_stage=on/'motion.usda'
    movie_stage.write_text(stage_text)
    seq=run('sequence','render','--stage',movie_stage,'--frames','0:50','--fps','50',
            '--width','1920','--height','1080','--denoise','--spp','8','--spi','8',
            '--subframes','3','--shutter','0.0095','--format','png')
    shutil.copyfile(seq/'render-summary.json',result/'summary.json')
    frame_path=seq/'%06d.png'
    mp4=result/'Bahrain-OVRTX-pipeline-check.mp4'
    command(['ffmpeg','-hide_banner','-loglevel','error','-nostdin','-xerror','-framerate','50','-i',
             frame_path,'-frames:v','50','-vf','scale=out_color_matrix=bt709:out_range=tv,format=yuv420p',
             '-c:v','libx264','-preset','fast','-crf','13','-g','50','-color_primaries','bt709',
             '-color_trc','bt709','-colorspace','bt709','-movflags','+faststart',mp4],work/'encode.log')
    info=json.loads(sp.check_output(['ffprobe','-v','error','-count_frames','-select_streams','v',
                '-show_entries','stream=width,height,avg_frame_rate,nb_read_frames,duration,pix_fmt',
                '-of','json',mp4]))['streams'][0]
    assert (info['width'],info['height'],info['avg_frame_rate'],info['nb_read_frames'])==(1920,1080,'50/1','50')
    centers=[]
    with sp.Popen(['ffmpeg','-v','error','-xerror','-i',mp4,'-f','rawvideo','-pix_fmt','rgb24','-'],stdout=sp.PIPE) as proc:
        for i in range(50):
            im=np.frombuffer(proc.stdout.read(1920*1080*3),dtype=np.uint8).reshape(1080,1920,3)
            r,g,b=im[::4,::4].astype(np.float32).transpose(2,0,1)
            mask=((r>1.8*g)&(r>2*b)&(r>50))|((b>1.8*r)&(g>1.6*r)&(b>50))
            if mask.sum()<100:raise RuntimeError('No textured object after encode')
            centers.append(float(np.nonzero(mask)[1].mean()*4))
            if i==24:Image.fromarray(im).save(result/'decoded.jpg',quality=93)
        assert proc.stdout.read(1)==b'' and proc.wait()==0
    assert centers[-1]-centers[0]>450 and np.min(np.diff(centers))>0
    report=dict(video=info,center_first=centers[0],center_last=centers[-1],min_step_px=float(np.min(np.diff(centers))),
                noise=metrics,renderer='OVRTX PathTracing',native_denoising=True,spatial_spp=8,shutter_samples=3)
    record('verified.json',report)
    print('VERIFIED',report,flush=True)
if __name__=='__main__':main()
