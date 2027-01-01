"""Bahrain proof: the clip is read only by this comparison/encode step.

The rendering workers use scene inputs only. Both columns are 1920x1080:
an untouched, frame-indexed broadcast decode and an OVRTX HDR exposure.
"""
import csv
import hashlib
import json
import os
import subprocess as sp
import sys
import tempfile
import zipfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import native_camera

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE/'incidents'))
from scatter import transport
SHOTS=[(384,413),(578,609),(1197,1226)]
NAMES=['bhpairlive01-0','bhpairlive01-1','bhpairridea01','bhpairrideb01']
FRAMES=[n for a,b in SHOTS for n in range(a,b+1)]
PROOFS=[404,590,1204]
ORIGINAL='05b2245a7a96882042c54d95d857d08ed4e3c09c7e12cc167abe00eb85098946'
W,H=3840,1184
def read(p):return json.loads(p.read_text())

def clip(path,ids):
    assert hashlib.sha256(path.read_bytes()).hexdigest()==ORIGINAL
    assert list(ids)==sorted(set(ids))
    select='+'.join('eq(n\\,%d)'%i for i in ids)
    cmd=['ffmpeg','-nostdin','-loglevel','error','-threads','6','-i',str(path),'-an',
        '-vf','select='+select,'-fps_mode','passthrough','-frames:v',str(len(ids)),
        '-pix_fmt','rgb24','-f','rawvideo','pipe:1']
    with sp.Popen(cmd,stdout=sp.PIPE) as proc:
        for n in ids:
            raw=proc.stdout.read(1920*1080*3)
            assert len(raw)==1920*1080*3
            yield n,Image.frombytes('RGB',(1920,1080),raw)
        assert not proc.stdout.read(1) and proc.wait()==0

def title(fonts,n,rate):
    h=Image.new('RGB',(W,H-1080),'#0c1014')
    d=ImageDraw.Draw(h)
    face=ImageFont.truetype(str(fonts/'Lato-Bold.ttf'),46)
    sm=ImageFont.truetype(str(fonts/'Lato-Bold.ttf'),33)
    d.text((48,51),'Race broadcast',font=face,fill='#fbfcfd',anchor='lm')
    d.text((1870,51),f'BAHRAIN 2018     /     FRAME {n:04d}',font=sm,fill='#c0c7cf',anchor='rm')
    d.line((1920,24,1920,80),fill='#424850',width=2)
    d.text((1968,51),'NVIDIA OVRTX   /   Warp tyre smoke' if rate and 578<=n<=609 else 'OVRTX reconstruction',
           font=face,fill='#b3e9cf',anchor='lm')
    if rate:
        d.text((3792,51), 'RACE SPEED' if rate==1 else 'QUARTER SPEED',
               font=sm,fill='#edf1f6',anchor='rm')
    elif 578<=n<=609:
        d.text((3792,51),'WARP   /   TYRE SMOKE',font=sm,fill='#edf1f6',anchor='rm')
    return h

def still(left,right,fonts,n):
    assert left.size==right.size==(1920,1080)
    im=Image.new('RGB',(W,H))
    im.paste(title(fonts,n,None))
    im.paste(left,(0,104)); im.paste(right,(1920,104))
    return im

def evidence(jobs,pack,prefixes=None,replace_terrain=False):
    files={}; records={}
    for name in NAMES:
        root=jobs/name
        limit=(prefixes or {}).get(name)
        if limit is None:assert read(root/'result.json')['ok']
        else:assert (name,limit) in (('masterlive01a',367),('masterride01-0',189))
        cfg=read(root/'options.json')
        lane=cfg['lane']
        plan=cfg['ranges'][lane] if 'ranges' in cfg else cfg['frames']
        log=root/'evidence'/'render.jsonl'
        events=[]
        raw=[]
        for line in log.read_bytes().splitlines(keepends=True):
            row=json.loads(line)
            events.append(row)
            raw.append(line)
            if limit is not None and row['event']=='frame' and row['frame']==limit:break
        if limit is None:assert events[-1]['event']=='finished'
        else:
            assert events[-1]['event']=='frame' and events[-1]['frame']==limit
            assert limit in plan and plan==sorted(set(plan))
            plan=plan[:plan.index(limit)+1]
            expected=[i for i in range(limit+1) if not(name=='masterride01-0' and 83<=i<=112)]
            assert plan==expected
        host=next(x for x in events if x['event']=='host')
        assert len(host['devices'])==1 and 'RTX PRO 6000' in host['devices'][0]
        assert any(x['event']=='renderer' and x['enable_pathtracing'] and not x['enable_realtimepathtracing'] for x in events)
        scene=next(x for x in events if x['event']=='open')
        onboard=cfg.get('overscan',False)
        if name.startswith('valueslive'):
            expected={'valueslive03':'ogstraightvalues04','valueslive04':'ogstraightvalues05',
                      'valueslive05':'ogstraightvalues06','valueslive06':'ogstraightvalues09',
                      'valueslive07':'ogstraightvalues10'}.get(name.split('-')[0],'ogstraightvalues03')
            assert cfg['source']==expected and scene['bounces']==8 and not onboard
            assert any(x['event']=='medium_depth' and 30<x['median_m']<1100 for x in events)
            assert any(x['event']=='first_frame_passed' and x['exposures']==8 for x in events)
        assert scene['size']==([2688,1512] if onboard else [1920,1080])
        assert scene['mode']=='PathTracing' and scene['aov']=='HdrColor' and scene['spp']==32 and scene['denoise']
        frames=[x for x in events if x['event']=='frame']
        assert [x['frame'] for x in frames]==plan
        for e in frames:
            exp=e['samples']
            assert len(exp)==8 and all(s['converged'] for s in exp)
            f=e['frame']+(1114 if onboard else 0)
            # This worker spans the S3/S4 cut. Preserve its complete original
            # evidence, but the new S4 owns every frame starting at 720.
            if replace_terrain and name=='masterlive01c' and f>=720:
                assert 720<=f<767
                continue
            assert f not in files and abs(sum(s['t_s'] for s in exp)/8-e['frame']/50)<1e-7
            files[f]=root/'evidence'/('%06d.npy'%e['frame'])
            records[f]=dict(job=name,source=f,stage=e['frame'],shutter_samples=len(exp),
                            samples_per_shutter_position=scene['spp'],engine=host['packages']['ovrtx'])
        if limit is None:
            for x in ('render.jsonl','render-summary.json'):
                pack.write(root/'evidence'/x,name+'/'+x)
        else:
            pack.writestr(name+'/committed-prefix.jsonl',b''.join(raw))
            pack.writestr(name+'/partition.json',json.dumps(dict(first=0,last=limit,frames=len(plan),
                note='The original worker was partitioned at a durable checkpoint. Only its verified prefix is used; its receipt is not a whole-job success certificate. Later frames have independent jobs and logs.')))
        pack.write(root/'result.json',name+'/receipt.json')
        product=(root/'evidence/render-product.usda').read_text()
        assert 'token omni:rtx:rendermode = "PathTracing"' in product
        pack.writestr(name+'/product-excerpt.usda','#usda 1.0\n'+product[product.index('def Scope "Render"'):])
        hw=[line for line in (root/'evidence/render-ovrtx.log').read_text(errors='replace').splitlines()
            if 'Active GPU:' in line or 'loadVulkanGlobalFunctions.' in line]
        assert any('RTX PRO 6000' in line for line in hw)
        pack.writestr(name+'/device-excerpt.txt','\n'.join(hw)+'\n')
    assert sorted(files)==FRAMES
    for task,doc in [('ogdash02','instruments'),('raceonboard01','halo'),('raceonboard01','sky'),
                     ('depth31a','depth'),('warpdemofill01','depth'),('linksrace01','newton_race'),
                     ('physfit02','race')]:
        assert read(jobs/task/'result.json')['ok']
        pack.write(jobs/task/'return'/(doc+'.json'),task+'/'+doc+'.json')
    return files,records

def camera(exe,n,hdr,rec,jobs):
    ride=n>=1114
    assert hdr.shape==((1512,2688,3) if ride else (1080,1920,3))
    assert hdr.dtype==np.float32 and np.isfinite(hdr).all()
    if 578<=n<=609:
        candidates=[(s,jobs/s/'field'/f'{n:06}.npz') for s in ('depth31a','warpdemofill01')]
        found=[i for i in candidates if i[1].is_file()]
        assert len(found)==1
        rec['warp_field']=found[0][0]
        with np.load(found[0][1],allow_pickle=False) as src: tau=src['tau']
        assert tau.max()>.01
        rec['warp_peak']=float(tau.max())
        hdr=transport(hdr,tau,.52,[.42,.47,.60])
    _,_,_,_,dt,ev=native_camera.frames_for(n,1920,32,ride)
    rec.update(shutter_s=dt,exposure=ev)
    rgb=sp.check_output([exe,'gate' if ride else 'expose',str(n),str(ev)],input=hdr.tobytes())
    assert len(rgb)==1920*1080*3
    rec['rgb_sha256']=hashlib.sha256(rgb).hexdigest()
    return Image.frombytes('RGB',(1920,1080),rgb)

def sound(source,target):
    # Reuse the earlier reconstructed engine mix on the exact source clock.
    # Decelerate playback with the slow pass; do not interpolate pictures.
    filters=[]
    for rate in (1,4):
        for a,b in SHOTS:
            seconds=(b-a+1)*rate/50
            filters.append(f'[0:a]atrim=start_sample={a*960}:end_sample={(b+1)*960},asetpts=PTS-STARTPTS,'
                           f'asetrate={48000//rate},aresample=48000,afade=t=in:d=0.012,'
                           f'afade=t=out:st={seconds-.018:.6f}:d=.018[a{len(filters)}]')
    filters.append(''.join(f'[a{i}]' for i in range(6))+'concat=n=6:v=0:a=1[a]')
    sp.run(['ffmpeg','-nostdin','-loglevel','error','-i',source,'-filter_complex',
            ';'.join(filters).replace('d=.018','d=0.018'),'-map','[a]','-ar','48000','-ac','2',target],check=True)

def encode(temp,out,fonts):
    dst=out/'Bahrain-Broadcast-vs-OVRTX.mp4'
    sound('/comparison/race.wav',temp/'sound.wav')
    cmd=['ffmpeg','-nostdin','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s',f'{W}x{H}',
         '-framerate','50','-i','pipe:0','-i',temp/'sound.wav','-map','0:v','-map','1:a',
         '-vf','scale=in_range=full:out_range=tv:out_color_matrix=bt709,format=yuv420p',
         '-c:v','libx264','-threads','10','-g','50','-crf','14','-preset','medium',
         '-color_primaries','bt709','-color_trc','bt709','-colorspace','bt709',
         '-c:a','aac','-b:a','256k','-movflags','+faststart',dst]
    with sp.Popen(cmd,stdin=sp.PIPE) as enc:
        for rate in (1,4):
            for n in FRAMES:
                video=title(fonts,n,rate).tobytes()+(temp/f'{n}.rgb').read_bytes()
                assert len(video)==3*W*H
                for _ in range(rate):enc.stdin.write(video)
        enc.stdin.close()
        assert enc.wait()==0
    audit=json.loads(sp.check_output(['ffprobe','-v','error','-count_frames','-show_entries',
            'stream=codec_type,width,height,r_frame_rate,nb_read_frames,duration,sample_rate',
            '-of','json',dst]))['streams']
    assert audit[0]['width']==W and audit[0]['height']==H and audit[0]['r_frame_rate']=='50/1'
    assert int(audit[0]['nb_read_frames'])==5*len(FRAMES)
    assert all(abs(float(s['duration'])-len(FRAMES)/10)<.025 for s in audit)
    assert len(audit)==2 and audit[1]['sample_rate']=='48000'
    # Decode and independently compare both halves in display order.
    # A 1-frame slip or a mix-up at either shot boundary is not acceptable.
    checks=[]
    cmd=['ffmpeg','-nostdin','-v','error','-xerror','-threads','6','-i',dst,'-an',
         '-vf','crop=3840:1080:0:104,scale=in_color_matrix=bt709:in_range=tv:out_range=full',
         '-pix_fmt','rgb24','-f','rawvideo','pipe:1']
    with sp.Popen(cmd,stdout=sp.PIPE) as decoder:
        for rate in [1,4]:
            for n in FRAMES:
                expected=np.fromfile(temp/f'{n}.rgb',dtype=np.uint8).reshape(1080,W,3)[::5,::5].astype(np.int16)
                for _ in range(rate):
                    rgb=decoder.stdout.read(1080*W*3)
                    decoded=np.frombuffer(rgb,np.uint8).reshape(1080,W,3)[::5,::5]
                    diff=np.abs(decoded-expected)
                    a,b=[round(float(p.mean()),3) for p in np.split(diff,2,axis=1)]
                    if max(a,b)>12:raise ValueError(f'Pair mismatch at frame {n}: {a}, {b}')
                    checks.append([len(checks),n,rate,a,b])
        assert decoder.stdout.read(1)==b'' and decoder.wait()==0
    return audit,checks

def main():
    global NAMES,FRAMES,PROOFS
    out=Path(os.environ['BH_OUT'])
    inputs=Path('/comparison')
    jobs=Path('/work/jobs')
    options=read(Path(os.environ['BH_JOB'])/'options.json')
    if options.get('port'):
        assert options['port'] in ('valueslive01','valueslive02','valueslive03','valueslive04','valueslive05','valueslive06','valueslive07')
        NAMES=[options['port']+'-'+str(i) for i in range(4)]+NAMES[2:]
        PROOFS=[392,404,590,1204]
        if options['port'] in ('valueslive06','valueslive07'):
            NAMES[4:4]=['valueslive04-2','valueslive04-3']
            PROOFS=[392,397,400,404,410,590,1204]
    if options.get('smoke_check'):
        NAMES=['bhpairlive01-1']
        FRAMES=list(range(578,610))
        with tempfile.TemporaryDirectory() as td,zipfile.ZipFile(Path(td)/'test.zip','w') as z:
            exe=native_camera.compile_sensor(td)
            files,recs=evidence(jobs,z)
            panels=Image.new('RGB',(2304,3*711))
            for i,(n,left) in enumerate(clip(inputs/'broadcast.mp4',[580,590,605])):
                right=camera(exe,n,np.load(files[n],allow_pickle=False),recs[n],jobs)
                panel=still(left,right,inputs,n)
                if n==590:panel.save(out/'Bahrain-Warp-590.jpg',quality=97,subsampling=0)
                panels.paste(panel.resize((2304,711),Image.Resampling.LANCZOS),(0,i*711))
                print('Matched',n,recs[n],flush=True)
            panels.save(out/'Bahrain-Warp-Lockup.jpg',quality=96,subsampling=0)
        return
    with tempfile.TemporaryDirectory() as td, zipfile.ZipFile(out/'Bahrain-OVRTX-Render-Records.zip','w',zipfile.ZIP_DEFLATED) as pack:
        tmp=Path(td)
        exe=native_camera.compile_sensor(tmp)
        files,records=evidence(jobs,pack)
        if options.get('port'):
            for k in ('inputs','paving','conversion'):
                pack.write(jobs/'ogstraightvalues03/return'/(k+'.json'),'trackside/'+k+'.json')
            pack.write(jobs/'valuesunit01/return/units.json','trackside/units.json')
            if options['port'] in ('valueslive03','valueslive04','valueslive05','valueslive06','valueslive07'):
                pack.write(jobs/'ogstraightvalues04/return/exterior-seat.json','trackside/exterior-seat.json')
            if options['port'] in ('valueslive06','valueslive07'):
                stage='ogstraightvalues10' if options['port']=='valueslive07' else 'ogstraightvalues09'
                pack.write(jobs/stage/'return/contact.json','trackside/contact.json')
                pack.write(jobs/'ogstraightvalues06/return/line.json','trackside/line.json')
                pack.write(jobs/'ogstraightvalues07/Coating.mdl','trackside/Coating.mdl')
            if options['port'] in ('valueslive04','valueslive05','valueslive06','valueslive07'):
                folder='ogstraightvalues06' if options['port']=='valueslive05' else 'ogstraightvalues05'
                path=jobs/folder/'return/helmets.json'
                data=read(path)
                assert len(data)==14 and all(d['binding_error_m']<1e-5 and len(d['materials'])>1 for d in data.values())
                pack.write(path,'trackside/helmets.json')
        def prepare_pair(item):
            n,left=item
            raw=np.load(files[n],allow_pickle=False)
            right=camera(exe,n,raw,records[n],jobs)
            records[n]['broadcast_rgb_sha256']=hashlib.sha256(left.tobytes()).hexdigest()
            assert np.asarray(right)[::10,::10].std()>8.
            pair=Image.new('RGB',(W,1080))
            pair.paste(left);pair.paste(right,(1920,0))
            (tmp/f'{n}.rgb').write_bytes(pair.tobytes())
            if n in PROOFS:
                still(left,right,inputs,n).save(out/f'Bahrain-Comparison-{n:04d}.jpg',quality=97,subsampling=0)
            if n%10==0:print('Confirmed pair',n,flush=True)
            return n
        with ThreadPoolExecutor(max_workers=5) as executor:
            assert list(executor.map(prepare_pair,clip(inputs/'broadcast.mp4',FRAMES)))==FRAMES
        assert len({r['rgb_sha256'] for r in records.values()})==len(FRAMES)
        assert sum('warp_field' in x for x in records.values())==32
        audit,checks=encode(tmp,out,inputs)
        if options.get('port'):
            movie=out/'Bahrain-OVRTX-Race-Demo.mp4'
            cmd=['ffmpeg','-nostdin','-v','error','-f','rawvideo','-pix_fmt','rgb24',
                 '-s','1920x1080','-framerate','50','-i','pipe:0','-i',tmp/'sound.wav',
                 '-vf','scale=in_range=full:out_range=tv:out_color_matrix=bt709,format=yuv420p',
                 '-c:v','libx264','-threads','10','-g','50','-crf','14','-preset','medium',
                 '-color_primaries','bt709','-color_trc','bt709','-colorspace','bt709',
                 '-c:a','aac','-b:a','256k','-movflags','+faststart',movie]
            with sp.Popen(cmd,stdin=sp.PIPE) as enc:
                for rate in (1,4):
                    for n in FRAMES:
                        pix=np.fromfile(tmp/f'{n}.rgb',np.uint8).reshape(1080,W,3)[:,1920:].tobytes()
                        assert hashlib.sha256(pix).hexdigest()==records[n]['rgb_sha256']
                        for j in range(rate):enc.stdin.write(pix)
                enc.stdin.close()
                assert enc.wait()==0
            streams=json.loads(sp.check_output(['ffprobe','-v','error','-count_frames','-show_entries',
                'stream=width,height,nb_read_frames,duration,r_frame_rate','-of','json',movie]))['streams']
            assert len(streams)==2 and streams[0]['width']==1920 and streams[0]['height']==1080
            assert int(streams[0]['nb_read_frames'])==460 and streams[0]['r_frame_rate']=='50/1'
            assert all(abs(float(s['duration'])-9.2)<.025 for s in streams)
            pack.writestr('clean-demo.json',json.dumps(dict(streams=streams,sha256=hashlib.sha256(movie.read_bytes()).hexdigest())))
        table='output_frame,source_frame,hold_frames,broadcast_mae_8bit,ovrtx_mae_8bit\n'
        pack.writestr('frame-map.csv',table+''.join(','.join(map(str,row))+'\n' for row in checks))
        for task in ('depth31a','warpdemofill01'):
            for name in ('depth-scene.json','sim-versions.txt'):
                pack.write(jobs/task/'return'/name,task+'/'+name)
        pack.writestr('README.md',"""# Bahrain 2018 | Render records

The left side is the race broadcast. The right side starts from NVIDIA OVRTX PathTracing HdrColor. The job folders contain renderer settings, device excerpts, per-exposure convergence, and completion records. The broadcast file enters the comparison step only.

The reconstruction uses fitted motion, not continuous recorded telemetry. OVPhysX supplies vehicle motion and Newton supplies suspension linkage. The scene uses the original car, wheel display and shutter-integrated spark routines. Sky and carbon data were baked from the original material code. The camera response and onboard lens mapping are applied to OVRTX's linear output. This is not a claim that every shader runs natively in OVRTX.

For source frames 578-609, NVIDIA Warp calculates the smoke optical depth against road and vehicle geometry. This field modulates the linear image before the camera response. The plume is an authored puff model, not a full CFD solve. The depth reports include some test frames outside this cut. The per-frame record identifies the field used.

All indices start at zero. The two trackside shots use source numbers directly. Onboard stage frame 0 corresponds to broadcast frame 1114. The second pass holds each matched pair for four display frames. No interpolated frames, resolution enlargement or source picture overlays enter the reconstruction. The audio is the earlier reconstructed engine mix, cut and slowed with the images.

The frame map lists every output frame and its source number. The error columns are sampled mean absolute RGB differences between each decoded half and its own pre-encode pixels, not differences between the simulation and reality.
""")
        info=dict(streams=audit,unique_frames=len(FRAMES),intervals=SHOTS,slowdown=4,warp_frames=32,
                  source_sha256=ORIGINAL,frames=records,video_sha256=hashlib.sha256(
                    (out/'Bahrain-Broadcast-vs-OVRTX.mp4').read_bytes()).hexdigest())
        pack.writestr('comparison.json',json.dumps(info,indent=2))
        print('Verified',audit,flush=True)
if __name__=='__main__':main()
