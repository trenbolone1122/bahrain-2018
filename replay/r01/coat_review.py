"""Look-only review of the pit straight. No resize, grading or sharpening."""
from pathlib import Path
import argparse
import json
import subprocess as sp
from PIL import Image, ImageDraw, ImageFont
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
BASE=ROOT/'qa/coating'
PRIOR=ROOT/'qa/bhpairlive01-0'
OG=ROOT/'out/race.mp4'
LIVE=ROOT/'reference/clip.mp4'
FRAMES=[387,392,404]
BEFORE='ogcoatbase01'
RUNS=['ovcoat01-0','ovcoat01-1','ovcoat02-0','ovcoat02-1']
def doc(p):return json.loads(p.read_text())
def still(job,n):
    im=Image.open(BASE/job/f'optics-{n:06}.jpg').convert('RGB')
    assert im.size==(1920,1080)
    return im
def clip(path,n):
    a=sp.check_output(['ffmpeg','-nostdin','-v','error','-threads','4','-ss',f'{n/50:.2f}',
                       '-i',str(path),'-frames:v','1','-an','-pix_fmt','rgb24','-f','rawvideo','pipe:1'])
    assert len(a)==1920*1080*3
    return Image.frombytes('RGB',(1920,1080),a)
def validate(job):
    p=BASE/job
    base=doc(BASE/BEFORE/'optics.json')
    assert doc(p/'receipt.json')['ok'] and doc(BASE/BEFORE/'receipt.json')['ok']
    cfg=doc(p/'optics.json')
    assert cfg['sha256']==base['sha256']
    for a,b in zip(cfg['frames'],base['frames'],strict=True):
        assert all(a[k]==b[k] for k in ('source_frame','gate','exposure','shutter','source_size'))
    def journal(p):
        es=[json.loads(s) for s in (p/'render.jsonl').read_text().splitlines()]
        assert es[-1]['event']=='finished'
        assert any(e['event']=='host' and 'RTX PRO 6000' in e['devices'][0] for e in es)
        assert any(e['event']=='renderer' and e['enable_pathtracing'] and e['active_cuda_gpus']=='0' for e in es)
        assert any(e['event']=='open' and e['camera']=='/World/ShotCam' and e['mode']=='PathTracing'
                   and e['spp']==32 and e['aov']=='HdrColor' and e['size']==[1920,1080] for e in es)
        return {e['frame']:e['samples'] for e in es if e['event']=='frame'}
    new=journal(p); old=journal(PRIOR)
    assert list(new)==FRAMES
    for n in FRAMES:
        assert len(new[n])==8 and all(s['converged'] for s in new[n])
        assert [s['t_s'] for s in new[n]]==[s['t_s'] for s in old[n]]
        still(job,n)
    if job.startswith('ovcoat02'):
        assert 'denoising:blendFactor = 0.25' in (p/'coat-filter.usda').read_text()
    print(job,'validated: OVRTX PathTracing, 3 frames, 24 matched shutter positions')

def values(label,im):
    # Fixed sensor windows in the common reconstruction coordinate system.
    print(label,end=' ')
    for name,box in [('blue',(1049,713,1196,801)),('silver',(376,699,530,774)),
                     ('yellow',(875,499,902,525)),('orange',(1351,491,1371,515)),
                     ('road',(734,866,832,950))]:
        rgb=np.asarray(im.crop(box),float)
        y=rgb @ [.2126,.7152,.0722]
        print(name,tuple(np.round(np.percentile(y,[50,99,99.9,100]),1).tolist()),int((y>=230).sum()),end=' / ')
    print()

def title(w,title,detail,primary):
    f=Path('/usr/share/fonts/truetype/lato')
    hd=Image.new('RGB',(w,74),'#0e1216')
    d=ImageDraw.Draw(hd)
    d.text((28,36),title,fill='#b3e9cf' if primary else '#fafbfc',anchor='lm',
           font=ImageFont.truetype(str(f/'Lato-Bold.ttf'),34))
    d.text((w-28,37),detail,fill='#c0c7ce',anchor='rm',
           font=ImageFont.truetype(str(f/'Lato-Bold.ttf'),23))
    return hd
def make(job):
    n=392
    box=(116,363,1556,923)
    w=1440; h=560+74; seam=5
    out=Image.new('RGB',(2*w+seam,h*2+seam),'#0e1216')
    data=[(clip(LIVE,n),'Race broadcast','BAHRAIN 2018    /    FRAME 0392'),
          (clip(OG,n),'Original demo','FRAME 0392'),
          (still(BEFORE,n),'OVRTX before','TRACKSIDE    /    FRAME 0392'),
          (still(job,n),'OVRTX revised','TRACKSIDE    /    FRAME 0392')]
    for i,(im,h1,h2) in enumerate(data):
        x=(i%2)*(w+seam);y=(i//2)*(h+seam)
        out.paste(title(w,h1,h2,i==3),(x,y))
        out.paste(im.crop(box),(x,y+74))
    out.save(BASE/'Bahrain-Trackside-Paint-0392.jpg',quality=98,subsampling=0)

if __name__=='__main__':
    arg=argparse.ArgumentParser()
    arg.add_argument('--pick',choices=RUNS)
    args=arg.parse_args()
    print('Frame 392: Y 50/99/99.9/100 percentile and count >= 230; not a pixel-match score.')
    values('Original',clip(OG,392))
    values('Previous',still(BEFORE,392))
    for job in RUNS:
        if not (BASE/job/'receipt.json').is_file():continue
        validate(job)
        values(job,still(job,392))
    if args.pick:
        validate(args.pick)
        make(args.pick)
