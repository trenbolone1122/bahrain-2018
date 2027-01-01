"""Encode completed ranges once. Join their exact video packets with the race mix."""
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import hashlib, json, os, subprocess as sp, zipfile
import numpy as np
import lamp_resolve

def read(p):return json.loads(p.read_text())
def digest(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()

def section(job,tmp,opts,src,exe,camera,lighting,check_before):
    jobs=job.parent
    a,b=opts['range']
    assert 0<=a<b<=1500
    keys=src[a:b]
    with zipfile.ZipFile(jobs/'valuescut06/return/Bahrain-OVRTX-Render-Records.zip') as z:
        approved=json.loads(z.read('comparison.json'))['frames']
    check_before.update(map(int,approved))
    gate=read(jobs/'lampgate01/return/frustum.json')
    need={r['frame']+(1114 if k=='ride' else 0) for k in gate for r in gate[k]['frames'] if max(r['counts'])}
    records={};paths={};samples={}
    for name in opts['bases']:
        worker=jobs/name
        cfg=read(worker/'options.json')
        orig=cfg.get('overscan',False)
        plan=cfg['ranges'][cfg['lane']] if 'ranges' in cfg else cfg['frames']
        log=[json.loads(s) for s in (worker/'evidence/render.jsonl').read_text().splitlines() if s.endswith('}')]
        assert any(row['event']=='host' and 'RTX PRO 6000' in row['devices'][0] for row in log)
        assert any(row['event']=='open' and row['mode']=='PathTracing' and row['spp']==32 and row['denoise'] and row['aov']=='HdrColor' for row in log)
        for row in log:
            if row['event']!='frame':continue
            n=row['frame']
            if name=='masterlive01a' and n>367:continue
            if name=='masterride01-0' and n>189:continue
            source=n+(1114 if orig else 0)
            if source not in keys:continue
            assert source not in records and n in plan and len(row['samples'])==8
            assert all(s['converged'] for s in row['samples'])
            paths[source]=worker/'evidence'/f'{n:06d}.npy'
            records[source]=dict(job=name,stage=n,source=source)
            samples[source]=row['samples']
    assert sorted(records)==keys,(a,b,sorted(set(keys)-set(records))[:5])
    for name in opts['lamps']:
        worker=jobs/name
        cfg=read(worker/'options.json')
        assert cfg['faces']=='lampfaces01'
        meta=lamp_resolve.load_manifest(worker)
        for n in meta:
            if name=='lamprushride01' and n>242:continue
            source=n+(1114 if cfg['camera']=='ride' else 0)
            if source not in keys:continue
            assert source in need and source not in lighting
            lighting[source]=(worker,meta,n,samples[source])
    assert set(lighting)==set(keys)&need,(a,b,sorted((set(keys)&need)-set(lighting))[:5])
    video=job/'video.mp4'
    cmd=['ffmpeg','-nostdin','-v','error','-xerror','-f','rawvideo','-pix_fmt','rgb24','-s','1920x1080',
         '-framerate','50','-i','pipe:0','-an','-vf','scale=in_range=full:out_range=tv:out_color_matrix=bt709:flags=accurate_rnd+full_chroma_int,format=yuv420p',
         '-c:v','libx264','-profile:v','high','-level:v','4.2','-threads','10','-g','100','-crf','13','-preset','slow',
         '-colorspace','bt709','-color_trc','bt709','-color_primaries','bt709','-video_track_timescale','12800',video]
    small=[]
    stills=[0,230,400,590,815,1060,1061,1151,1499]
    with sp.Popen(cmd,stdin=sp.PIPE) as enc,ThreadPoolExecutor(max_workers=7) as pool:
        queue=deque()
        def put():
            i,n,f=queue.popleft()
            im=f.result()
            rec=records[n]
            if str(n) in approved:
                assert rec.get('base_rgb_sha256',rec['rgb_sha256'])==approved[str(n)]['rgb_sha256'],n
            small.append(np.asarray(im)[::10,::10].copy())
            if i in stills:im.save(job/f'Bahrain-Master-{i:04d}.jpg',quality=98,subsampling=0)
            enc.stdin.write(im.tobytes())
            if i%25==0:print('Original sensor + encode',i,flush=True)
        for i,n in enumerate(keys,a):
            records[n]['output']=i
            queue.append((i,n,pool.submit(camera,exe,n,paths[n],records[n])))
            if len(queue)>=10:put()
        while queue:put()
        enc.stdin.close()
        assert enc.wait()==0
    probe=json.loads(sp.check_output(['ffprobe','-v','error','-show_entries','stream=nb_frames,r_frame_rate,width,height,duration,time_base',
                                      '-of','json',video]))['streams'][0]
    assert int(probe['nb_frames'])==b-a and probe['r_frame_rate']=='50/1' and probe['time_base']=='1/12800'
    assert probe['width']==1920 and probe['height']==1080 and abs(float(probe['duration'])-(b-a)/50)<1e-5
    assert len(set(r['rgb_sha256'] for r in records.values()))==b-a
    np.save(job/'pixels.npy',np.stack(small),allow_pickle=False)
    summary=dict(range=[a,b],sha256=digest(video),pixels=digest(job/'pixels.npy'),probe=probe,
                 frames=[records[n] for n in keys])
    (job/'return'/'part.json').write_text(json.dumps(summary))
    print('Encoded verified range',a,b,summary['sha256'],flush=True)

def join(jobs,out,tmp,destination,opts,src,records,lighting,approved,first,small,pack):
    entries=[]
    seen=[]
    def get(name):
        part=jobs/name
        assert read(part/'result.json')['ok']
        meta=read(part/'return/part.json')
        video=tmp/(name+'.mp4')
        video.write_bytes((part/'video.mp4').read_bytes())
        assert digest(video)==meta['sha256']
        import io
        data=(part/'pixels.npy').read_bytes()
        assert hashlib.sha256(data).hexdigest()==meta['pixels']
        px=np.load(io.BytesIO(data),allow_pickle=False)
        return part,meta,video,px
    with ThreadPoolExecutor(max_workers=6) as pool:
        for part,meta,video,px in pool.map(get,opts['parts']):
            a,b=meta['range']
            assert a==len(seen) and len(px)==b-a==len(meta['frames'])
            small.extend(px)
            for i,row in enumerate(meta['frames'],a):
                n=src[i]; rec=records[n]
                assert row['output']==i and row['source']==n and rec['job']==row['job'] and rec['stage']==row['stage']
                if n in lighting:
                    lamp,events,k,_=lighting[n]
                    assert lamp.name==row['lamp_worker'] and events[k]['sha256']==row['lamp_sha256']
                else:assert 'lamp_worker' not in row
                if str(n) in approved:assert row.get('base_rgb_sha256',row['rgb_sha256'])==approved[str(n)]['rgb_sha256']
                if i<180:assert row['rgb_sha256']==first[i]['rgb_sha256'],i
                rec.update(row)
                seen.append(n)
            for still in part.glob('Bahrain-Master-*.jpg'):(out/still.name).write_bytes(still.read_bytes())
            entries.append('file '+video.name)
            pack.write(part/'return/part.json',part.name+'/part.json')
            pack.write(part/'result.json',part.name+'/receipt.json')
    assert seen==src and len(small)==1500
    playlist=tmp/'concat.txt'
    playlist.write_text('\n'.join(entries)+'\n')
    sp.run(['ffmpeg','-nostdin','-v','error','-xerror','-f','concat','-safe','1','-i',playlist,'-i',tmp/'race.wav',
            '-map','0:v','-map','1:a','-c:v','copy','-c:a','aac','-b:a','320k','-movflags','+faststart',destination],check=True)
    # Require exact presentation cadence across all internal IDR boundaries.
    pts=sp.check_output(['ffprobe','-v','error','-select_streams','v:0','-show_entries','packet=pts_time',
                         '-of','csv=p=0',destination],text=True)
    ticks=sorted(float(s) for s in pts.splitlines() if s.strip())
    assert len(ticks)==1500 and all(abs(t-i/50)<1.e-5 for i,t in enumerate(ticks))
    print('Verified all 1,500 presentation timestamps; decoding full master',flush=True)
