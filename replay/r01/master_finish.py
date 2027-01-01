"""Dry motion-picture master from native scene frames. No broadcast input."""
import csv,hashlib,json,os,subprocess as sp,tempfile,zipfile
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
from collections import deque
import numpy as np
from PIL import Image
import compare_live as live
import lamp_resolve
from native_camera import compile_sensor

job=Path(os.environ['BH_JOB'])
jobs=job.parent
out=job/'return'
options=live.read(job/'options.json')
sanity=os.environ['BH_TASK']=='master-sanity'
review=['valueslive06-'+str(i) for i in range(4)]+['valueslive04-2','valueslive04-3','bhpairridea01','bhpairrideb01']
master=options.get('base_workers',['masterlive01a','masterlive01b','masterride01-0','masterride01-1'])
fields=['depth31a','warpdemofill01','masterwarp01']
lighting={}
check_before=set()
def digest(p):
    with p.open('rb') as stream:return hashlib.file_digest(stream,'sha256').hexdigest()
def meta(name,k):
    return live.read(jobs/name/'return'/(k+'.json'))

def timeline():
    with (jobs/'raceonly01/return/edit.csv').open() as f:
        edit=list(csv.DictReader(f))
    assert len(edit)==1500 and [int(d['frame']) for d in edit]==list(range(1500))
    src=[int(d['reference_frame']) for d in edit]
    assert src==list(range(1061))+list(range(1114,1553))
    return src

def camera(exe,n,file,rec):
    hdr=np.load(file,allow_pickle=False)
    if 575<=n<720 and not 578<=n<=609:
        hits=[(w,jobs/w/'field'/f'{n:06d}.npz') for w in fields if (jobs/w/'field'/f'{n:06d}.npz').is_file()]
        assert len(hits)==1,(n,hits)
        label,p=hits[0]
        with np.load(p,allow_pickle=False) as src:tau=src['tau']
        rec.update(warp_field=label,warp_peak=float(tau.max()))
        hdr=live.transport(hdr,tau,.52,[.42,.47,.60])
    rec['hdr_sha256']=digest(file)
    if n in lighting:
        worker,log,k,samples=lighting[n]
        if n in check_before:
            before={}
            live.camera(exe,n,hdr,before,jobs)
            rec['base_rgb_sha256']=before['rgb_sha256']
        lamp_resolve.combine(worker,log,hdr,k,rec,samples)
    im=live.camera(exe,n,hdr,rec,jobs)
    assert im.size==(1920,1080) and np.asarray(im)[::12,::12].std()>3
    return im

def checked_master():
    m=meta('ogstraightvaluesmaster03','master')
    assert m['frames']==1500 and m['approved']=='ogstraightvalues09'
    assert m['sha256']==digest(jobs/'ogstraightvaluesmaster03/master.usdc')
    assert m['physics']['links']==digest(jobs/'linksrace01/race_links.npz')
    assert m['physics']['physics']==digest(jobs/'physfit02/race.npz')
    newton=meta('linksrace01','newton_race')['audit']
    assert newton['passed'] and newton['solver_meta']['is_cuda']
    assert newton['solver_meta']['solver']=='newton.solvers.SolverXPBD'
    assert not Path('/comparison/broadcast.mp4').exists()
    return m

def soundtrack(dst):
    # Edit the existing reconstructed mix at the same source frame boundaries.
    src=Path('/sound/race.wav')
    filt='[0:a]atrim=start_sample=0:end_sample=1018560,asetpts=PTS-STARTPTS,afade=t=out:st=21.208:d=0.012[a];'
    filt+='[0:a]atrim=start_sample=1069440:end_sample=1490880,asetpts=PTS-STARTPTS,afade=t=in:d=0.012,afade=t=out:st=8.66:d=0.12[b];'
    filt+='[a][b]concat=n=2:v=0:a=1[mix]'
    sp.run(['ffmpeg','-nostdin','-v','error','-i',src,'-filter_complex',filt,'-map','[mix]','-ar','48000','-ac','2',dst],check=True)
    import wave
    with wave.open(str(dst),'rb') as sound:
        assert sound.getnframes()==1440000 and sound.getframerate()==48000

def check(exe,src):
    import io
    with zipfile.ZipFile(io.BytesIO(),'w') as pack:
        live.NAMES=review
        files,records=live.evidence(jobs,pack,options.get('prefixes'))
    with zipfile.ZipFile(jobs/'valuescut06/return/Bahrain-OVRTX-Render-Records.zip') as z:
        old=json.loads(z.read('comparison.json'))['frames']
    picks=[400,590,1204]
    for name,n in options['committed']:
        cfg=live.read(jobs/name/'options.json')
        assert cfg['master'] and name in master
        ride=cfg.get('overscan',False)
        ref=n+(1114 if ride else 0)
        log=jobs/name/'evidence/render.jsonl'
        events=[json.loads(row) for row in log.read_text().splitlines() if row.endswith('}')]
        ev=next(r for r in events if r['event']=='frame' and r['frame']==n)
        assert len(ev['samples'])==8 and all(s['converged'] for s in ev['samples'])
        assert any(r['event']=='open' and r['mode']=='PathTracing' and r['aov']=='HdrColor' for r in events)
        files[ref]=jobs/name/'evidence'/f'{n:06d}.npy'
        records[ref]=dict(job=name,source=ref,stage=n)
        picks.append(ref)
    for n in picks:
        im=camera(exe,n,files[n],records[n])
        if str(n) in old:
            assert old[str(n)]['rgb_sha256']==records[n]['rgb_sha256']
        else:
            idx=src.index(n)
            im.save(out/f'Bahrain-Master-{idx:04d}.png',compress_level=4)
        print('Verified sensor',n,records[n]['job'],records[n]['rgb_sha256'],flush=True)
    (out/'production-check.json').write_text(json.dumps({n:records[n] for n in picks},indent=2))
    if options.get('calls'):
        import datetime
        archive=out/'Bahrain-2018-Production-Start.zip'
        with zipfile.ZipFile(archive,'w',zipfile.ZIP_DEFLATED) as pack:
            evidence={}
            def put(name,data):
                assert name not in evidence
                evidence[name]=hashlib.sha256(data).hexdigest()
                pack.writestr(name,data)
            def add(name,path):put(name,path.read_bytes())
            snapshot=datetime.datetime.now(datetime.timezone.utc).isoformat()
            put('runs.json',json.dumps(dict(captured=snapshot,calls=options['calls']),indent=2).encode())
            add('production-check.json',out/'production-check.json')
            add('edit.csv',jobs/'raceonly01/return/edit.csv')
            for name,n in options['committed']:
                path=jobs/name
                rows=(path/'evidence/render.jsonl').read_bytes().splitlines(keepends=True)
                chunk=[]
                for line in rows:
                    chunk.append(line)
                    value=json.loads(line)
                    if value['event']=='frame' and value['frame']==n:break
                assert value['event']=='frame' and value['frame']==n
                put(name+'/render-through-first-frame.jsonl',b''.join(chunk))
                add(name+'/options.json',path/'options.json')
                add(name+'/rtx-versions.txt',path/'return/rtx-versions.txt')
                ref=n+(1114 if name.startswith('masterride') else 0)
                f=out/f'Bahrain-Master-{src.index(ref):04d}.png'
                assert hashlib.sha256(Image.open(f).convert('RGB').tobytes()).hexdigest()==records[ref]['rgb_sha256']
                add(name+'/'+f.name,f)
            for name,parts in {
                'linksrace01':['newton_race.json'],'physfit02':['race.json'],
                'ogstraightvaluesmaster03':['master.json'],'motionstage01':['composition.json'],
                'ogstraightvalues09':['contact.json'],'ogstraightvalues05':['helmets.json'],
                'ogstraightvalues06':['line.json'],'ogstraightvalues03':['conversion.json','paving.json'],
                'depth31a':['depth.json','depth-scene.json','sim-versions.txt'],
                'warpdemofill01':['depth.json','depth-scene.json','sim-versions.txt']}.items():
                add(name+'/result.json',jobs/name/'result.json')
                for part in parts:add(name+'/'+part,jobs/name/'return'/part)
            add('ogstraightvalues07/Coating.mdl',jobs/'ogstraightvalues07/Coating.mdl')
            add('masterwarp01/options.json',jobs/'masterwarp01/options.json')
            for name in ('masterlive01b','masterfinish01'):
                add(name+'-queue/result.json',jobs/(name+'-queue/result.json'))
            with zipfile.ZipFile(jobs/'valuescut06/return/Bahrain-OVRTX-Render-Records.zip') as review_zip:
                put('review/comparison.json',review_zip.read('comparison.json'))
                put('review/clean-demo.json',review_zip.read('clean-demo.json'))
            put('README.md',"""# Bahrain 2018 | Production start

This snapshot records a render in progress. It is not a certificate of completion, a claim of official telemetry or a third-party attestation. The queue records describe dependencies at capture time. The call IDs in runs.json come from the submission receipts. The three render logs are unmodified prefixes ending at the first output frame on the respective worker.

## What ran

- OVRTX PathTracing supplied HdrColor, with native denoising and eight shutter positions at 32 samples each. The exterior uses eight bounces at 1920 by 1080. The cockpit uses three at 2688 by 1512 for a 1920 by 1080 lens gate. See host, renderer, open and frame events in each JSONL.
- The fitted motion of cars 44, 14, 31 and 27 uses OVPhysX on CPU. Newton XPBD on CUDA supplied linkages for all four corners on each of those four cars, not the full field. Background vehicles follow authored paths. Compare the links hash in motionstage01/composition.json with race_links_sha256 in linksrace01/result.json and physics.links in ogstraightvaluesmaster03/master.json.
- Warp on CUDA integrated optical depth for a fitted tyre-smoke puff field. See the completed depth31a and warpdemofill01 records and the additional requested masterwarp01 frames. This is not a fluid dynamics simulation.
- The reconstructed contacts are authored, not measured. The original C++ routines produce shutter-integrated geometry that OVRTX traces. The road uses baked material values and an MDL coating. The atmosphere, camera response, lens mapping and the existing reconstructed sound mix are additional project code, not native OVRTX features.

## How to verify

The 30-second cut uses 1,061 exterior frames plus 439 onboard frames. The 92 approved source frames are reused from the linear HDR, not a compressed review video. Compare production-check.json entries 400, 590 and 1204 against review/comparison.json at frames with those source numbers. The RGB hashes were computed again through the production camera code. Production PNGs 0000, 1061 and 1296 refer to source pictures 0, 1114 and 1349 respectively. Hash decoded 8-bit RGB bytes in row order for the pixel hashes. SHA256SUMS covers the files in this snapshot, not the future film.
""".encode())
            pack.writestr('SHA256SUMS',''.join(v+'  '+k+'\n' for k,v in sorted(evidence.items())))

def finish(exe,src,tmp):
    live.NAMES=review+master
    live.FRAMES=src
    destination=out/'Bahrain-2018-Triple-Overtake-OVRTX.mp4'
    with zipfile.ZipFile(out/'Bahrain-2018-Production-Records.zip','w',zipfile.ZIP_DEFLATED) as pack:
        terrain=options.get('terrain',{})
        files,records=live.evidence(jobs,pack,options.get('prefixes'),replace_terrain=bool(terrain))
        assert len(files)==1500 and all(f.is_file() for f in files.values())
        replacement={}
        if terrain:
            assert set(terrain)=={'verge','crest'}
            for kind,lo,hi in [('verge',720,960),('crest',960,1061)]:
                stage=terrain[kind]
                assert stage.startswith('ogstraightvaluesmaster'+kind)
                report=meta(stage,'terrain')
                assert report['base_sha256']==digest(jobs/'ogstraightvaluesmaster03/master.usdc')
                assert report['sha256']==digest(jobs/stage/(kind+'.usdc'))
                geometry=report.get('geometry_stage',stage)
                for path,expected in report['tiles'].items():assert digest(jobs/geometry/path)==expected
                if geometry!=stage:
                    assert digest(jobs/geometry/(kind+'.usdc'))==report['geometry_sha256']
                    pack.write(jobs/geometry/'return/terrain.json',geometry+'/terrain.json')
                    pack.write(jobs/geometry/'options.json',geometry+'/options.json')
                for n in range(lo,hi):
                    name=records[n]['job']
                    assert name in master and name not in review
                    assert live.read(jobs/name/'options.json')['source']==stage
                    replacement[name]=stage
                for file in ('return/terrain.json','options.json','result.json'):
                    pack.write(jobs/stage/file,stage+'/'+Path(file).name)
            assert {n for n,r in records.items() if r['job'] in replacement}==set(range(720,1061))
            pack.writestr('terrain-cut.json',json.dumps(dict(scenes=terrain,workers=replacement,
                replaced=[720,1061],reused_intervals=[[0,720],[1061,1500]]),indent=2))
        for name in master:
            conf=live.read(jobs/name/'options.json')
            ride=name.startswith('masterride')
            assert conf['master'] and conf['source']==replacement.get(name,'raceonboard01' if ride else 'ogstraightvaluesmaster03')
            pack.write(jobs/name/'options.json',name+'/options.json')
            lines=[json.loads(x) for x in (jobs/name/'evidence/render.jsonl').read_text().splitlines()]
            assert any(x['event']=='first_frame_passed' for x in lines)
            assert next(x['bounces'] for x in lines if x['event']=='open')==(3 if ride else 8)
        with zipfile.ZipFile(jobs/'valuescut06/return/Bahrain-OVRTX-Render-Records.zip') as z:
            approved=json.loads(z.read('comparison.json'))['frames']
        assert len(approved)==92
        if options.get('lamp_workers'):
            lighting.update(lamp_resolve.complete_manifest(jobs,options['lamp_workers'],records,pack,options.get('lamp_prefixes')))
            check_before.update(map(int,approved))
            proof=meta('lampproof01','measurement')[0]
            assert live.read(jobs/'lampcut180/result.json')['ok']
            first=meta('lampcut180','opening')['frames']
            assert len(first)==180 and first[0]['rgb_sha256']==proof['rgb_sha256']
            pack.write(jobs/'lampcut180/return/opening.json','lampcut180/opening.json')
            pack.writestr('lamp-pass.md',"""# Lamp pass

The full scene supplies the illuminated surfaces and reflections. The original emitter faces were invisible to the main camera in that layer. A separate OVRTX PathTracing exposure uses the same camera clock and geometry, black holdouts, no analytic lights, zero secondary bounces, no denoising and 32 samples at each of eight shutter times. Its linear HdrColor contribution is added before the original lens and tone response. There is no second ground or car illumination pass. Direct lamp pixels may be absent when a source lies behind another object. The frustum test excludes only entire exposures whose lamp geometry cannot enter the lens.

The 92 review hashes check base images, not the output after adding the visible source. See base_rgb_sha256 where applicable. For the opening, all 180 final RGB hashes are checked against the corrected preview before video encoding.
""")
        for name in fields:
            assert live.read(jobs/name/'result.json')['ok']
            for f in ('run'+'ner.log','result.json','return/depth-scene.json','return/sim-versions.txt'):
                pack.write(jobs/name/f,name+'/'+Path(f).name)
        for name,filename in [('masterwarp01','depth'),('motionstage01','composition'),
                 ('ogstraightvaluesmaster03','master'),('ogstraightvalues09','contact'),
                 ('ogstraightvalues03','conversion'),('ogstraightvalues03','inputs'),('ogstraightvalues03','paving'),
                 ('ogstraightvalues05','helmets'),('ogstraightvalues04','exterior-seat'),('ogstraightvalues06','line'),
                 ('raceonly01','edit'),('ogstraightprod01','audit')]:
            pack.write(jobs/name/'return'/(filename+'.json'),name+'/'+filename+'.json')
        pack.write(jobs/'ogstraightvalues07/Coating.mdl','ogstraightvalues07/Coating.mdl')
        pack.write(jobs/'raceonly01/return/edit.csv','edit.csv')
        pack.write(jobs/'linksrace01/result.json','linksrace01/receipt.json')
        pack.write(jobs/'physfit02/result.json','physfit02/receipt.json')
        # Keep frame hashes and sampled pre-encode pixels for a full decoded comparison.
        small=[]
        cmd=['ffmpeg','-nostdin','-v','error','-xerror','-f','rawvideo','-pix_fmt','rgb24','-s','1920x1080',
             '-framerate','50','-i','pipe:0','-i',tmp/'race.wav','-map','0:v','-map','1:a',
             '-vf','scale=in_range=full:out_range=tv:out_color_matrix=bt709:flags=accurate_rnd+full_chroma_int,format=yuv420p',
             '-c:v','libx264','-profile:v','high','-level:v','4.2','-threads','12','-g','100','-crf','13','-preset','slow',
             '-color_primaries','bt709','-color_trc','bt709','-colorspace','bt709',
             '-c:a','aac','-b:a','320k','-movflags','+faststart',destination]
        if options.get('parts'):
            from race_chunks import join
            join(jobs,out,tmp,destination,options,src,records,lighting,approved,first,small,pack)
        else:
          with sp.Popen(cmd,stdin=sp.PIPE) as encoder, ThreadPoolExecutor(max_workers=6) as pool:
            fifo=deque()
            def deliver():
                i,n,f=fifo.popleft()
                im=f.result()
                if str(n) in approved:
                    assert records[n].get('base_rgb_sha256',records[n]['rgb_sha256'])==approved[str(n)]['rgb_sha256'],n
                if lighting and i<180:
                    assert records[n]['rgb_sha256']==first[i]['rgb_sha256'],i
                if i in (0,230,400,590,815,1060,1061,1151,1499):im.save(out/f'Bahrain-Master-{i:04d}.jpg',quality=98,subsampling=0)
                small.append(np.asarray(im)[::10,::10].copy())
                encoder.stdin.write(im.tobytes())
                if i%50==0:print('Encoded',i,n,flush=True)
            for i,n in enumerate(src):
                records[n]['output']=i
                fifo.append((i,n,pool.submit(camera,exe,n,files[n],records[n])))
                if len(fifo)>=10:deliver()
            while fifo:deliver()
            encoder.stdin.close()
            assert encoder.wait()==0
        assert sum('warp_field' in v for v in records.values())==145
        probe=json.loads(sp.check_output(['ffprobe','-v','error','-show_entries',
            'stream=codec_type,width,height,r_frame_rate,nb_frames,duration,sample_rate','-of','json',destination]))['streams']
        assert len(probe)==2 and probe[0]['width']==1920 and probe[0]['height']==1080
        assert probe[0]['r_frame_rate']=='50/1' and int(probe[0]['nb_frames'])==1500
        assert probe[1]['sample_rate']=='48000' and all(abs(float(s['duration'])-30)<.022 for s in probe)
        decode=['ffmpeg','-nostdin','-v','error','-xerror','-threads','8','-i',destination,'-an',
                '-vf','scale=in_color_matrix=bt709:in_range=tv:out_range=full','-pix_fmt','rgb24','-f','rawvideo','pipe:1']
        with sp.Popen(decode,stdout=sp.PIPE) as p:
            for i,n in enumerate(src):
                got=np.frombuffer(p.stdout.read(1920*1080*3),np.uint8).reshape(1080,1920,3)[::10,::10]
                err=float(np.abs(got.astype('i2')-small[i]).mean())
                assert err<12,(i,err)
                records[n]['decode_mean_abs_error']=round(err,4)
            assert not p.stdout.read(1) and p.wait()==0
        summary=dict(verified=True,streams=probe,reused=92,new=1408,sha256=digest(destination),
                     unique_camera_images=len({v['rgb_sha256'] for v in records.values()}),frames=len(src))
        if terrain:
            old=jobs/'masterfinish06/return/Bahrain-2018-Production-Records.zip'
            with zipfile.ZipFile(old) as prev:
                control=json.loads(prev.read('master-frames.json'))
            assert len(control)==1500
            for i,r in enumerate(control):
                new=records[src[i]]
                assert r['output']==new['output']==i and r['source']==new['source']
                for key in ('lamp_sha256','lamp_pixels','warp_field'):assert r.get(key)==new.get(key)
                for key in ('rgb_sha256','hdr_sha256'):
                    assert (r[key]!=new[key])==(720<=i<1061),(i,key)
            summary.update(terrain_replacements=341,unchanged_camera_images=1159,
                           terrain_workers=len(replacement),terrain_sources=terrain)
        if lighting:
            summary.update(lamp_pass_frames=len(lighting),lamp_response_frames=sum(v.get('lamp_pixels',0)>0 for v in records.values()),
                           checked_corrected_opening=180,checked_original_base=92)
            assert summary['unique_camera_images']==1500
        pack.writestr('master-frames.json',json.dumps([records[n] for n in src],indent=2))
        pack.writestr('verification.json',json.dumps(summary,indent=2))
        pack.writestr('README.md',"""# Bahrain 2018 | Production records

This is a 30-second, 50 fps dry reconstruction, not an official replay or continuous telemetry. The film uses 1,061 exterior frames and 439 cockpit frames. The 92 approved review frames come from their original linear HDR arrays, not a decoded movie. The other 1,408 come from the master jobs. The 92 camera hashes are checked before encoding. The original broadcast is not an input to this encoder.

OVRTX PathTracing delivered HdrColor. Each base exposure used eight shutter positions and 32 samples per position with native denoising. The exterior used eight bounces at 1920 × 1080; the onboard used three with a 2688 × 1512 overscan gate for the original lens. For the restored primary emitters see lamp-pass.md. The vehicle fit for the four main cars used OVPhysX on CPU and the suspension linkages used Newton XPBD on CUDA. Additional traffic follows authored paths. Warp integrated the depth of authored smoke puffs on CUDA, with linear-light attenuation before camera response. This is not CFD. Contact bursts are authored C++ trajectories rendered as geometry, not measured strikes. Source materials, atmospheric response, lens mapping, camera response and the pre-existing engine mix are not an end-to-end NVIDIA implementation.

The per-frame manifest lists the render worker, source picture, stage frame, output index, linear array hash, camera pixel hash and sampled mean absolute difference after video compression, not error against the race footage. Logs and checksums are local run records, not third-party certification.
""")
        (out/'verification.json').write_text(json.dumps(summary,indent=2))
        print('VERIFIED MASTER',summary,flush=True)

with tempfile.TemporaryDirectory() as loc:
    tmp=Path(loc)
    checked_master()
    src=timeline()
    exe=compile_sensor(tmp) if not options.get('parts') else None
    if os.environ['BH_TASK']=='race-chunk':
        from race_chunks import section
        section(job,tmp,options,src,exe,camera,lighting,check_before)
    else:
        soundtrack(tmp/'race.wav')
        if sanity:check(exe,src)
        else:finish(exe,src,tmp)
