"""Check the returned two-view movie. Does not write to or modify the film."""
from pathlib import Path
import csv,io,hashlib,json,subprocess as sp,sys,zipfile
import numpy as np
from PIL import Image
from lens_checkpoint import compare,REFERENCE,RECHECK,AFTER

home=Path(sys.argv[1]).resolve()
root=Path(__file__).resolve().parents[2]/'out/native-tests'
take=home/'Bahrain-2018-Side-Slider-and-Wet-Onboard.mp4'
rc=json.loads((home/'receipt.json').read_text())
assert rc['ok'] and rc['state']=='complete' and rc['name']==home.name
v=json.loads((home/'verification.json').read_text())
with take.open('rb') as f:assert hashlib.file_digest(f,'sha256').hexdigest()==v['sha256']
assert v['verified'] and v['bytes']==take.stat().st_size and v['file']==take.name
assert v['frames']==v['distinct_decoded']==320 and (v['width'],v['height'],v['fps'])==(1920,1080,50)
assert v['side_source']==[800,959] and v['onboard_source']==[1114,1273] and v['cut']==160
assert v['matched_dry']==107 and v['wet_side']==104 and v['wet_onboard']==160
with zipfile.ZipFile(home/'Bahrain-2018-Two-View-Checks.zip') as z:
    assert z.testzip() is None and json.loads(z.read('verification.json'))==v
    pts=list(csv.DictReader(io.StringIO(z.read('timing.csv').decode())))
    assert len(pts)==320 and [int(q['frame']) for q in pts]==list(range(320))
    assert [int(q['src']) for q in pts]==list(range(800,960))+list(range(1114,1274))
    assert all(q['shot']=='S4' and int(q['primary_hits'])==int(q['lens'])==0 for q in pts[:160])
    assert all(q['shot']=='ONBOARD' and int(q['primary_hits'])>0 and int(q['lens'])>0 and q['wet']==q['original'] for q in pts[160:])
    assert sum(bool(q['wet']) for q in pts)==264 and sum(bool(q['dry']) for q in pts)==107
    assert len({q['decoded'] for q in pts})==len({q['original'] for q in pts})==320
    assert all(float(q['mae'])<8 and abs(float(q['time_s'])-i/50.)<1.e-7 for i,q in enumerate(pts))
    edges=np.array([int(q['split']) for q in pts])
    assert edges[0]==0 and np.all(edges[107:]==1920) and np.all(np.diff(edges)>=0)
    field={}
    for worker in v['workers']:
        key=worker['job']
        info=json.loads(z.read(key+'/native.json'));data=json.loads(z.read(key+'/stage.json'))
        assert info['stage_sha256']==data['usd_sha256'] and info['params']==data['parameters']
        ride=info['view']=='ride'
        assert ('cover' in data)==ride
        pilot=json.loads((root/worker['look']/'native.json').read_text())
        assert info['params']==pilot['params']
        if ride:assert worker['look']=='bhxlook30-lens' and info['cover']['ior']==1.333
        options=json.loads(z.read(key+'/options.json'))
        if 'lens_recheck' in options:
            assert ride and options['lens_recheck']==RECHECK
            assert json.loads(z.read('lens-check/pilot.json'))==pilot
            assert hashlib.sha256(z.read('lens-check/cover_optics.py')).hexdigest()==AFTER
            def layer(name):
                folder='lens-check/'+name+'/'
                d=json.loads(z.read(folder+'stage.json'))
                assert d==json.loads((root/name/'stage.json').read_text())
                assert z.read(folder+'all.usda')==(root/name/'all.usda').read_bytes()
                assert hashlib.sha256(z.read(folder+'CoverWater.mdl')).hexdigest()==d['cover']['mdl']
                return d
            assert info['cover']==data['cover']==compare(pilot,layer(REFERENCE),layer(RECHECK),info['code'])
        else:
            assert info['code']==pilot['code'] and info.get('cover')==pilot.get('cover')
        for a,b in zip(info['frames'],data['frames'],strict=True):
            assert a['source'] not in field and a['world_sha256']==b['source']['sha256']
            assert a['spp']==32 and len(a['samples'])==len(b['shutter'])==8
            assert all(s['converged'] for s in a['samples'])
            assert all(bool(s['live_droplets']) and ('cover' in s)==ride for s in b['shutter'])
            field[a['source']]=a
    assert sorted(field)==list(range(856,960))+list(range(1114,1274))
    for p in pts[56:]:
        assert p['wet']==field[int(p['src'])]['rgb_sha256']
def call(*args):return sp.check_output(list(map(str,args)))
vstream,astream=json.loads(call('ffprobe','-v','error','-show_streams','-of','json',take))['streams']
assert (vstream['width'],vstream['height'],vstream['r_frame_rate'],int(vstream['nb_frames']))==(1920,1080,'50/1',320)
assert vstream['codec_name']=='h264' and astream['codec_name']=='aac' and astream['channels']==2 and int(astream['sample_rate'])==48000
assert abs(float(vstream['duration'])-6.4)<1.e-6 and abs(float(astream['duration'])-6.4)<.025
frames=json.loads(call('ffprobe','-v','error','-select_streams','v','-show_frames','-show_entries','frame=best_effort_timestamp_time,key_frame','-of','json',take))['frames']
assert len(frames)==320 and frames[160]['key_frame']==1
assert np.max(np.abs(np.array([float(x['best_effort_timestamp_time']) for x in frames])-np.arange(320)/50.))<1.e-6
samples=np.frombuffer(call('ffmpeg','-v','error','-xerror','-nostdin','-i',take,'-vn','-f','f32le','-'),'<f4')
assert len(samples)>=614400 and np.isfinite(samples).all() and np.min(np.sqrt(np.mean(samples[:614400].reshape(32,-1)**2,axis=1)))>.00001
names=['Opening','Side wipe','Wet spray','End of pan','Onboard','Lens','In spray','Closing']
check=[0,82,147,159,160,161,278,319]
seen=set();replay=[];review=home/'inspection';review.mkdir(exist_ok=True)
with sp.Popen(['ffmpeg','-v','error','-xerror','-nostdin','-i',take,'-an','-fps_mode','passthrough','-pix_fmt','rgb24','-f','rawvideo','pipe:1'],stdout=sp.PIPE) as dec:
    for j in range(320):
        b=dec.stdout.read(6220800);assert len(b)==6220800
        f=hashlib.sha256(b).hexdigest();assert f not in seen;seen.add(f)
        im=Image.frombytes('RGB',(1920,1080),b)
        if j%80==0:sheet=Image.new('RGB',(2240,1008))
        sheet.paste(im.resize((224,126),Image.Resampling.BOX),((j%10)*224,(j//10%8)*126))
        if j%80==79:sheet.save(review/f'frames-{j//80}.jpg',quality=93,subsampling=0)
        if j in check:
            replay.append(im.copy())
            im.save(review/f'shot-{j:03d}.jpg',quality=98,subsampling=0)
        if j==161:
            approved=np.asarray(Image.open(root/'bhxlook30-lens/wet-1115.jpg').convert('RGB'),dtype='f4')
            error=float(np.abs(approved-np.asarray(im)).mean())
            assert error<9.,error
        if j in (82,159,160,161,278,319):print(names[check.index(j)],j,'src',pts[j]['src'],'wet columns',pts[j]['split'],'lens paths',pts[j]['lens'])
    assert not dec.stdout.read(1) and dec.wait()==0 and len(seen)==320
sheet=Image.new('RGB',(1664,1872))
for j,im in enumerate(replay):sheet.paste(im.resize((832,468),Image.Resampling.LANCZOS),((j%2)*832,(j//2)*468))
sheet.save(review/'selection.jpg',quality=96,subsampling=0)
print('TWO-VIEW DELIVERY VERIFIED',len(seen),'unique frames, cut 3.200, duration 6.400, stereo 48k, approved-shot MAE',round(error,3),v['sha256'])
