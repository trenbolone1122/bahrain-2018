"""Read-only road QA in display space; never filters, retouches or feeds the render."""
import argparse
from pathlib import Path
import json
import cv2
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from response import respond
from check_cut import REF,FONT,HERE


def read(paths, weather):
    selected={}
    for path in paths:
        if not (path/'receipt.json').exists(): continue
        rec=json.loads((path/'receipt.json').read_text())
        assert rec['ok'] and 'RTX PRO 6000' in rec['gpu'],path
        events=[json.loads(v) for v in (path/'render.jsonl').read_text().splitlines()]
        view=next(r for r in events if r['event']=='open')
        if view['stage']!=weather+'.usda':continue
        assert view['size']==[1920,1080] and view['mode']=='PathTracing' and view['fps']==50
        assert events[-1]['event']=='finished'
        for row in events:
            if row['event']!='frame': continue
            n=row['frame']
            assert n not in selected and all(s['converged'] for s in row['samples'])
            selected[n]=path/row['file']
    return selected


def luma(im):
    return cv2.cvtColor(im,cv2.COLOR_RGB2GRAY).astype('f')


def stripe(y):
    # The right edge always runs to the lower right. Find the first bright
    # transition from the asphalt; measure its local width above the shoulder.
    x=np.arange(1180,1760)
    start=y[x-25];end=y[x+33]
    score=2*y[x]-start-end
    i=x[score.argmax()]
    left=np.median(y[i-60:i-28]);right=np.median(y[i+28:i+60])
    high=y[i]
    if high<max(left,right)+4: return (0.,0.,0.)
    a,b=int(i),int(i)
    while a>i-40 and y[a-1]>(high+left)*.5:a-=1
    while b<i+40 and y[b+1]>(high+right)*.5:b+=1
    return (float(i),float(b-a+1),float(high))


def measure(im,n):
    y=luma(im)
    out={}
    if n in (625,640,641):
        patch=y[775:960,390:760]
        out.update(road=np.median(patch),fine=np.median(abs(patch-cv2.GaussianBlur(patch,(0,0),1.35))))
    if 960<=n<=1093:
        paint=np.median([stripe(r) for r in y[821:881:2]],axis=0)
        asphalt=y[840:970,485:855]
        runoff=im[812:889,1710:1835]
        out.update(road=np.median(asphalt),stripe_x=paint[0],stripe_width=paint[1],
                   stripe_peak=paint[2],sand=np.median(luma(runoff)),
                   sand_warmth=np.median(runoff[...,0].astype('f')-runoff[...,2]),
                   road_variation=np.std(cv2.GaussianBlur(asphalt,(0,0),4.)))
    if n in (720,844):
        patch=y[379:550,1410:1872]
        out.update(right_side=np.median(patch),over200=np.mean(patch>=200)*100)
    return {k:round(float(v),2) for k,v in out.items()}


def frame(path,n,cfg):
    with Image.open(path) as src:
        assert src.size==(1920,1080)
        return respond(np.asarray(src.convert('RGB')),n,cfg)


def refs(ns):
    cap=cv2.VideoCapture(str(REF))
    assert cap.get(cv2.CAP_PROP_FPS)==50
    for n in ns:
        if cap.get(1)!=n:cap.set(1,n)
        ok,bgr=cap.read()
        assert ok and cap.get(1)==n+1
        yield cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB)
    cap.release()


def panel(rows,labels,output,title):
    f=lambda size:ImageFont.truetype(str(FONT/'Lato-Bold.ttf'),size)
    w,h=832,345
    sheet=Image.new('RGB',(24+len(labels)*(w+12),116+len(rows)*(h+62)),'#0D1417')
    pen=ImageDraw.Draw(sheet)
    pen.text((20,18),title,fill='#F0F4F1',font=f(34))
    for j,label in enumerate(labels):
        pen.text((20+j*(w+12),76),label,fill='#A0DECF' if j==len(labels)-1 else '#B9C4C9',font=f(24))
    for i,(n,images) in enumerate(rows):
        y=112+i*(h+62)
        for j,im in enumerate(images):
            assert im.size==(w,h)
            sheet.paste(im,(18+j*(w+12),y))
        pen.text((20,y+h+9),f'{n/50:.2f} s     /     Frame {n}     /     Native 1:1 detail',font=f(21),fill='#D4D9D7')
    sheet.save(output,quality=97,subsampling=0)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('root',type=Path)
    p.add_argument('old')
    p.add_argument('new')
    p.add_argument('output',type=Path)
    p.add_argument('--weather',choices=('dry','wet'),default='dry')
    p.add_argument('--frames',type=int,nargs='+',default=[640,985,1045])
    p.add_argument('--config',type=Path,default=HERE/'response-relit.json')
    p.add_argument('--previous-config',type=Path,default=HERE/'response-relit.json')
    opt=p.parse_args()
    cfg=json.loads(opt.config.read_text())
    baseline=json.loads(opt.previous_config.read_text())
    cv2.setNumThreads(1)
    def locate(name):
        return read([opt.root/name,*opt.root.glob(name+'-[0-9]')],opt.weather)
    old,new=locate(opt.old),locate(opt.new)
    ns=sorted(n for n in new if n in opt.frames or n>=960)
    assert set(opt.frames)<=set(ns) and set(opt.frames)<=old.keys()
    rows=[];results={}
    for n,ref in zip(ns,refs(ns)):
        revised=frame(new[n],n,cfg)
        entry=results[n]={'new':measure(revised,n)}
        if n<1071:entry['reference']=measure(ref,n)
        if n in old:entry['old']=measure(frame(old[n],n,baseline),n)
        if n not in opt.frames:continue
        x,y=(1088,696) if n>=960 else ((1088,282) if n>=720 else (263,685))
        if n==333: x,y=395,144
        if n==590: x,y=878,275
        ims=[frame(old[n],n,baseline),revised]
        if opt.weather=='dry':ims.insert(0,ref)
        rows.append((n,[Image.fromarray(a[y:y+345,x:x+832]) for a in ims]))
        print(n,entry)
    labels=['Previous render','Revised render']
    if opt.weather=='dry': labels.insert(0,'Race footage')
    panel(rows,labels,opt.output,'Bahrain 2018    /    '+('Dry road' if opt.weather=='dry' else 'Wet reconstruction'))
    opt.output.with_suffix('.json').write_text(json.dumps(results,indent=2,allow_nan=False))
