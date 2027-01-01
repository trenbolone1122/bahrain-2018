"""Reassemble dry segments losslessly, then verify all decoded exposures against the new sensor outputs."""
import os,json,subprocess as sp,zipfile,hashlib,wave,csv
from pathlib import Path
import numpy as np
from PIL import Image
job=Path(os.environ['BH_JOB']);jobs=job.parent;out=job/'return'
def load(p):return json.loads(p.read_text())
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
plan=load(job/'options.json')['parts']
assert len(plan)==15
records=[];images=[];playlist=[];tags=[]
target=out/'Bahrain-2018-Triple-Overtake-OVRTX.mp4'
audit=out/'Bahrain-2018-Production-Records.zip'
with zipfile.ZipFile(audit,'x',compression=zipfile.ZIP_DEFLATED,compresslevel=5) as pack:
    for r in plan:
        d=jobs/r['name'];receipt=load(d/'result.json')
        assert receipt['ok'] and 'RTX PRO 6000' in receipt['gpu']
        tags.append(receipt['device_tag'])
        info=load(d/'return/frames.json')
        assert [m['stage'] for m in info]==list(range(r['start'],r['stop']))
        assert all(m['source_job']==r['stage'] and m['spp']==32 and m['shutter_positions']==8 for m in info)
        assert r['stage']==('bhqdetail02' if r['view']=='ride' else 'bhqbalance01')
        idx=np.fromfile(d/'preencode.rgb','u1').reshape(len(info),90,160,3)
        images.append(idx);records+=info
        playlist.append("file '"+str(d/'section.mp4')+"'")
        for fn in ['options.json','result.json','return/frames.json','return/render.jsonl','evidence/render-product.usda']:
            pack.write(d/fn,r['name']+'/'+Path(fn).name)
        print('CHECK',r['name'],len(records))
    assert [r['output'] for r in records]==list(range(1500))
    assert [r['source'] for r in records]==list(range(1061))+list(range(1114,1553))
    assert len({r['rgb_sha256'] for r in records})==1500
    assert sum('warp_field' in r for r in records)==145
    assert sum('lamp_worker' in r for r in records)==1120
    for d,files in [('bhqcast02',['cast.json']),('bhqhands03',['shifts.json']),('bhqdetail02',['shutter.json']),('bhqstage02',['live-inspection.json','ride-inspection.json']),('raceonly01',['edit.csv'])]:
        for fn in files:pack.write(jobs/d/'return'/fn,d+'/'+fn)
    (job/'playlist.txt').write_text('\n'.join(playlist)+'\n')
    filt='[0:a]atrim=start_sample=0:end_sample=1018560,asetpts=PTS-STARTPTS,afade=t=out:st=21.208:d=0.012[a];'
    filt+='[0:a]atrim=start_sample=1069440:end_sample=1490880,asetpts=PTS-STARTPTS,afade=t=in:d=0.012,afade=t=out:st=8.66:d=0.12[b];'
    filt+='[a][b]concat=n=2:v=0:a=1[mix]'
    sp.run(['ffmpeg','-v','error','-xerror','-nostdin','-i','/src/race.wav','-filter_complex',filt,'-map','[mix]','-ar','48000','-ac','2',job/'audio.wav'],check=True)
    with wave.open(str(job/'audio.wav'),'rb') as snd:assert snd.getnframes()==1440000 and snd.getframerate()==48000
    sp.run(['ffmpeg','-v','error','-xerror','-nostdin','-f','concat','-safe','0','-i',job/'playlist.txt','-i',job/'audio.wav','-map','0:v','-map','1:a','-c:v','copy','-c:a','aac','-b:a','320k','-video_track_timescale','12800','-movflags','+faststart',target],check=True)
    streams=json.loads(sp.check_output(['ffprobe','-v','error','-show_streams','-of','json',target]))['streams']
    v,a=streams
    assert v['width']==1920 and v['height']==1080 and v['r_frame_rate']=='50/1' and int(v['nb_frames'])==1500
    assert abs(float(v['duration'])-30)<.001 and abs(float(a['duration'])-30)<.035
    times=np.array([float(x['best_effort_timestamp_time']) for x in json.loads(sp.check_output(['ffprobe','-v','error','-select_streams','v','-show_frames','-show_entries','frame=best_effort_timestamp_time','-of','json',target]))['frames']])
    assert times.shape==(1500,) and np.allclose(times,np.arange(1500)/50,atol=1.e-6,rtol=0)
    expected=np.concatenate(images);checks=[];hashes=set()
    with sp.Popen(['ffmpeg','-v','error','-xerror','-nostdin','-threads','8','-i',target,'-an','-fps_mode','passthrough','-pix_fmt','rgb24','-f','rawvideo','-'],stdout=sp.PIPE) as dec:
        for i,r in enumerate(records):
            data=dec.stdout.read(1920*1080*3);assert len(data)==1920*1080*3
            pixels=np.frombuffer(data,'u1').reshape(1080,1920,3)
            delta=np.abs(pixels[::12,::12].astype('i2')-expected[i]).mean()
            assert delta<11 and pixels[::12,::12].std()>3,(i,delta)
            hashes.add(hashlib.sha256(data).hexdigest())
            r.update(decoded_mae=float(delta));checks.append(delta)
            if i%100==0:sheet=Image.new('RGB',(2560,1440))
            sheet.paste(Image.fromarray(pixels).resize((256,144),Image.Resampling.BOX),(256*(i%10),144*((i//10)%10)))
            if i%100==99:
                sheet.save(job/f'sheet-{i//100:02}.jpg',quality=92)
                print('FRAME verified through',i,max(checks))
        assert not dec.stdout.read(1) and dec.wait()==0
    assert len(hashes)==1500
    with (job/'frame-index.csv').open('w') as f:
        wr=csv.DictWriter(f,fieldnames=sorted(set().union(*(r.keys() for r in records))))
        wr.writeheader();wr.writerows(records)
    pack.write(job/'frame-index.csv','frame-index.csv')
    stats=dict(verified=True,sha256=sha(target),frames=len(records),mode='dry',fps=50,streams=streams,distinct_decoded_frames=len(hashes),maximum_sampled_mae=float(max(checks)),devices=len(set(tags)),sections=plan)
    (out/'verification.json').write_text(json.dumps(stats,indent=2))
    pack.write(out/'verification.json','verification.json')
print('VERIFIED',sha(target),target.stat().st_size,sha(audit),flush=True)
