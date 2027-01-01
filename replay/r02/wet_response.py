"""Exposure of wet-only excess light before rendering the original lens response.

All output colour is from the OVRTX wet HDR. The same-camera dry HDR is used
only as a guide for where the water has added light; it contributes no RGB.
"""
from pathlib import Path
import hashlib,csv,os,json,tempfile,subprocess as sp
import numpy as np
from scipy.ndimage import uniform_filter,grey_opening
from PIL import Image
from native_camera import compile_sensor,frames_for
from lamp_resolve import combine,load_manifest
job=Path(os.environ['BH_JOB']);out=job/'return';jobs=job.parent
read=lambda p:json.loads(p.read_text())
opts=read(job/'options.json')
with Path('/src/frame-index.csv').open() as f:idx=list(csv.DictReader(f))
lamps={}
def lum(rgb):
    return rgb[:,:,0]*.2126+rgb[:,:,1]*.7152+rgb[:,:,2]*.0722
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def expose(hdr,reference,ev,grade):
    # Suppress isolated dry light sources in the exposure guide. Preserve
    # only spatially supported reflections or highlights also present in wet.
    w=np.maximum(0.,lum(hdr)*ev);d=np.maximum(0.,lum(reference)*ev)
    def smooth(q):
        t=q.clip(0,1)
        return t*t*(3-2*t)
    ground=uniform_filter(grey_opening(np.minimum(d,.44),size=15),5)
    support=uniform_filter(np.minimum(d,.35),19)
    upper=np.maximum(ground, .45*ground+.55*support)
    diff=uniform_filter(np.log2((w+.018)/(d+.018)).clip(-.15,3.),21)
    contrast=smooth((diff-.02)/.65)
    safe=np.minimum(d,upper*1.10+.012)
    ref=d+(safe-d)*contrast
    plus=np.maximum(0.,w-ref)
    local=np.expm1(uniform_filter(np.log1p(plus/.045),size=21,mode='reflect'))*.045
    broad=.42*local+.58*uniform_filter(local,size=61,mode='reflect')
    k,power,keep={'rain':(.055,.72,.58),'night':(.044,.72,.53),'mist':(.072,.70,.61)}[grade]
    scale=keep*np.power(1.+(.38*plus+.62*broad)/k,-power)
    pin=np.exp(-30*broad)*np.exp(-2.6*plus)
    scale+=pin*(1.-scale)
    y=w-(1.-scale)*plus
    factor=np.where(w>1.e-7,y/np.maximum(w,1.e-7),1.).clip(0.,1.)
    return np.ascontiguousarray(hdr*factor[:,:,None],dtype='f4')
def render(exe,path,record,i,key,trace):
    assert idx[i]['output']==str(i) and idx[i]['stage']==str(i)
    base=jobs/idx[i]['job']/'evidence'/f'{i:06d}.npy'
    assert sha(base)==idx[i]['hdr_sha256'],(i,base)
    assert sha(path)==record['hdr_sha256']
    wet=np.load(path,allow_pickle=False);dry=np.load(base,allow_pickle=False)
    assert wet.shape==dry.shape==(1080,1920,3)
    assert wet.dtype==dry.dtype==np.float32 and np.isfinite(wet).all() and np.isfinite(dry).all()
    ev=frames_for(i,1920,32,False)[-1]
    rec=dict(record,reference_worker=idx[i]['job'],reference_hdr_sha256=idx[i]['hdr_sha256'],response=key)
    rgb_hdr=expose(wet,dry,ev,key)
    if idx[i]['lamp_worker']:
        name=idx[i]['lamp_worker']
        if name not in lamps:lamps[name]=load_manifest(jobs/name)
        combine(jobs/name,lamps[name],rgb_hdr,i,rec,trace['samples'])
    rgb=sp.check_output([exe,'expose',str(i),str(ev)],input=rgb_hdr.tobytes())
    im=np.frombuffer(rgb,np.uint8).reshape(1080,1920,3)
    y=lum(im)
    rec.update(original_rgb_sha256=record['rgb_sha256'],rgb_sha256=hashlib.sha256(rgb).hexdigest(),
               mean_rgb=im[::8,::8].mean(axis=(0,1)).tolist(),highlights_fraction=float((y>=240).mean()),
               mean_luma=float(y.mean()),p95_luma=float(np.percentile(y[::4,::4],95)))
    if 388<=i<=391:
        for code,patch in [('upper',y[40:370,620:940]),('lower',y[885:1045,700:845])]:
            rec[code+'_avg']=round(float(patch.mean()),3)
            rec[code+'_fraction_ge240']=float((patch>=240).mean())
    return rgb,rec
def preview():
    items=[]
    with tempfile.TemporaryDirectory() as tmp:
        exe=compile_sensor(tmp)
        for group,i in [('straight',390),('verge',751),('crest',1000)]:
            source=jobs/('nybhlook'+group+'04')
            assert read(source/'result.json')['ok']
            record=next(r for r in read(source/'return/frames.json') if r['frame']==i)
            trace=next(r for r in map(json.loads,(source/'return/render.jsonl').read_text().splitlines()) if r.get('event')=='frame' and r['frame']==i)
            for key in ['rain','night','mist']:
                rgb,rec=render(exe,source/'evidence'/f'{i:06d}.npy',record,i,key,trace)
                Image.frombytes('RGB',(1920,1080),rgb).save(out/f'{key}-{i:04d}.jpg',quality=98,subsampling=0)
                items.append(rec)
                print('CAMERA',i,key,rec['mean_luma'],rec['highlights_fraction'],rec.get('upper_avg'),rec.get('lower_avg'),flush=True)
    (out/'comparison.json').write_text(json.dumps(items,indent=2))
def develop():
    # Re-open original OVRTX radiance. The original worker MP4 never enters
    # this pipeline. Both source hashes are verified before every exposure.
    source=jobs/opts['source']
    status=read(source/'result.json')
    assert status['ok'] and 'RTX PRO 6000' in status['gpu']
    test=opts.get('test',False)
    orig=read(source/'options.json')
    assert orig['wet']=='04' and bool(orig['preview'])==test
    rows=read(source/'return/frames.json')
    assert [r['frame'] for r in rows]==orig['frames']
    actual={r['frame']:r for r in map(json.loads,(source/'return/render.jsonl').read_text().splitlines()) if r['event']=='frame'}
    assert list(actual)==orig['frames']
    trials=read(jobs/'nybhresponse03/return/comparison.json')
    trusted={r['frame']:r for r in trials if r['response']=='rain'}
    assert sorted(trusted)==[390,751,1000] and trusted[390]['lower_fraction_ge240']<.01
    assert trusted[390]['lower_avg']<135
    # Preflight every reference name before the full run.
    if test:
        missing=[]
        for i,row in enumerate(idx[:1061]):
            p=jobs/row['job']/'evidence'/f'{i:06d}.npy'
            if row['stage']!=str(i) or not p.is_file():missing.append(str(p))
        assert not missing,(len(missing),missing[:8])
        print('VERIFIED 1061 dry reference files',flush=True)
    movie=job/'section.mp4'
    graded=[]
    with tempfile.TemporaryDirectory() as tmp:
        exe=compile_sensor(tmp)
        enc=sp.Popen(['ffmpeg','-nostdin','-v','error','-xerror','-f','rawvideo','-pix_fmt','rgb24','-s','1920x1080','-framerate','50','-i','pipe:0','-an','-vf','scale=in_range=full:out_range=tv:out_color_matrix=bt709:flags=accurate_rnd+full_chroma_int,format=yuv420p','-c:v','libx264','-colorspace','bt709','-color_primaries','bt709','-color_trc','bt709','-threads','6','-crf','0','-preset','veryfast','-g','50','-video_track_timescale','12800',movie],stdin=sp.PIPE)
        try:
            for j,r in enumerate(rows):
                i=r['frame'];trace=actual[i]
                assert len(trace['samples'])==8 and all(s['converged'] for s in trace['samples'])
                assert r['source_job']=='nybhwetstage04' and r['worker']==source.name
                parent=jobs/r.get('retained_worker',source.name)/'evidence'
                path=parent/f'{i:06d}.npy'
                if not test and not path.exists():
                    path=parent/f'shot-{orig["frames"][4*(j//4)]:06d}'/path.name
                    if not path.exists():
                        found=list(parent.glob('shot-*/'+path.name))
                        assert len(found)==1,(i,path,found)
                        path=found[0]
                rgb,rec=render(exe,path,r,i,'rain',trace)
                rec.update(radiance_file=str(path.relative_to(jobs)),response_worker=job.name)
                if i in trusted and trusted[i]['hdr_sha256']==r['hdr_sha256']:
                    assert rec['rgb_sha256']==trusted[i]['rgb_sha256']
                if i==390:
                    assert rec['lower_avg']<145 and rec['upper_avg']<155 and rec['lower_fraction_ge240']<.015,rec
                if i in (0,110,230,270,300,350,390,400,500,575,590,640,710,751,844,904,960,1000,1060):
                    Image.frombytes('RGB',(1920,1080),rgb).save(out/f'wet-{i:04d}.jpg',quality=98,subsampling=0)
                enc.stdin.write(rgb)
                graded.append(rec)
                if j%16==0 or i in trusted:print('CAMERA',source.name,i,rec['mean_luma'],rec['highlights_fraction'],rec.get('lower_avg'),flush=True)
        finally:
            enc.stdin.close()
            code=enc.wait()
        assert code==0
    assert len(set(r['rgb_sha256'] for r in graded))==len(rows)
    assert len(graded)==int(sp.check_output(['ffprobe','-v','error','-select_streams','v:0','-show_entries','stream=nb_frames','-of','csv=p=0',movie]))
    (out/'frames.json').write_text(json.dumps(graded,indent=1))
    (out/'grade.json').write_text(json.dumps(dict(source=source.name,frames=len(graded),sha256=sha(movie),response='rain',reference_scope='Matched dry HDR guides exposure only; no dry RGB composited. Original lamp resolve and camera; lossless intermediate.'),indent=2))
    print('VERIFIED',job.name,source.name,len(graded),flush=True)
def monitor():
    # Review committed 4-frame batches from the real, still-running jobs.
    # This CPU-only task writes exclusively to its own review directory.
    tracking=read(jobs/'nybhwetfilm02control/result.json')
    plan=read(jobs/'nybhwetfilm01control/result.json')['parts']
    trials={r['frame']:r for r in read(jobs/'nybhresponse03/return/comparison.json') if r['response']=='rain'}
    records=[]
    with tempfile.TemporaryDirectory() as tmp:
        exe=compile_sensor(tmp)
        for i in opts['checkpoints']:
            pos=next(k for k,p in enumerate(plan.values()) if i in p['frames'])
            source=jobs/tracking['workers'][pos]
            if not (source/'result.json').is_file():continue
            rc=read(source/'result.json')
            if rc.get('last_checkpoint',-1)<i:continue
            assert 'RTX PRO 6000' in rc['gpu']
            cfg=read(source/'options.json')
            assert not cfg['preview'] and cfg['wet']=='04' and i in cfg['frames']
            start=cfg['frames'][0];batch=start+4*((i-start)//4)
            dirs=[source]
            if 'resume' in cfg:dirs.append(jobs/cfg['resume'])
            found=None
            for d in dirs:
                u=d/'evidence'/f'shot-{batch:06d}'
                if (u/'render.jsonl').is_file():
                    lines=list(map(json.loads,(u/'render.jsonl').read_text().splitlines()))
                    if lines[-1]['event']=='finished':
                        found=u;break
            if not found:continue
            trace=next(e for e in lines if e['event']=='frame' and e['frame']==i)
            assert len(trace['samples'])==8 and all(a['converged'] for a in trace['samples'])
            assert any(e['event']=='open' and e['spp']==32 and e['bounces']==8 and e['mode']=='PathTracing' for e in lines)
            raw=found/f'{i:06d}.npy'
            entry=dict(frame=i,worker=source.name,hdr_sha256=sha(raw),rgb_sha256=None,radiance_file=str(raw.relative_to(jobs)))
            rgb,rec=render(exe,raw,entry,i,'rain',trace)
            if i in trials:rec['equal_to_pilot_rgb']=trials[i]['rgb_sha256']==rec['rgb_sha256']
            Image.frombytes('RGB',(1920,1080),rgb).save(out/f'wet-{i:04d}.jpg',quality=98,subsampling=0)
            records.append(rec)
            print('VERIFIED CHECKPOINT',i,rec['mean_luma'],rec.get('lower_avg'),rec.get('equal_to_pilot_rgb'),flush=True)
    assert records
    (out/'review.json').write_text(json.dumps(records,indent=2))
if __name__=='__main__':
    if opts.get('checkpoints'):monitor()
    elif opts.get('source'):develop()
    elif opts.get('preview'):preview()
    else:raise ValueError(opts)
