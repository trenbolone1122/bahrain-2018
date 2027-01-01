"""Compare raw camera outputs. No exposure adjustment or replacement pixels."""
import sys, json, hashlib, zipfile
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
import numpy as np

workspace=Path(__file__).resolve().parents[2]
old=workspace/'qa'
reviews=old/'look'
out=old/'reuse'
out.mkdir(exist_ok=True, parents=True)
font='/usr/share/fonts/truetype/lato/'
title=ImageFont.truetype(font+'Lato-Bold.ttf',34)
label=ImageFont.truetype(font+'Lato-Bold.ttf',21)
small=ImageFont.truetype(font+'Lato-Regular.ttf',21)
ash='#a6b2bc'
fg='#f3f7f9'
mint='#80e4d1'
def receipt(name):
    root=reviews/name
    assert json.loads((root/'receipt.json').read_text())['ok']
    log=[json.loads(s) for s in (root/'render.jsonl').read_text().splitlines()]
    assert log[-1]['event']=='finished'
    host=next(e for e in log if e['event']=='host')
    render=next(e for e in log if e['event']=='renderer')
    opened=next(e for e in log if e['event']=='open')
    assert 'ovrtx' in host['packages'] and render['enable_pathtracing'] and opened['mode']=='PathTracing'
    assert 'RTX PRO 6000' in str(host['devices'])
    rows=[e for e in log if e['event']=='frame']
    meta=json.loads((root/'optics.json').read_text())
    assert [r['frame'] for r in rows]==[r['frame'] for r in meta['frames']]
    result={}
    for row,m in zip(rows,meta['frames']):
        assert all(s['converged'] for s in row['samples'])
        p=root/('optics-%06d.jpg'%row['frame'])
        assert Image.open(p).size==(1920,1080)
        result[m['source_frame']]=p
    print(name,host['packages']['ovrtx'],opened['size'],opened['spp'],[len(r['samples']) for r in rows])
    return result
def reference(n):
    if n>=1114:
        p=old/'ogcheck01-0'/('replay-%05d.png'%n)
    else:
        p=next(old.glob('lock01-?/live-%05d.png'%n))
    im=Image.open(p).convert('RGB')
    digest=hashlib.sha256(im.tobytes()).hexdigest()
    assert any(e['f']==n and e['sha256']==digest for i in range(4)
               for e in json.loads((old/f'prod01-{i}'/'result.json').read_text())['frames'])
    return im
def sheet(data,ids,stem,subtitle):
    w,h=1152,648
    gutter=14
    width=2*w+gutter+64
    panel=Image.new('RGB',(width,135+len(ids)*(h+48)+24),'#0d1115')
    draw=ImageDraw.Draw(panel)
    draw.text((32,20),'Bahrain 2018   /   '+subtitle,fill=fg,font=title)
    draw.text((width-32,29),'DRY RACE     /     50 FPS     /     MATCHED FRAMES',fill=ash,font=label,anchor='ra')
    draw.line((32,76,width-32,76),fill='#344149',width=2)
    for x,caption,tone in [(32,'ORIGINAL RENDER',ash),(32+w+gutter,'OVRTX    /    PATH TRACING',mint)]:
        draw.text((x,94),caption,fill=tone,font=label)
    for i,n in enumerate(ids):
        y=135+i*(h+48)
        for col,im in enumerate([reference(n),Image.open(data[n]).convert('RGB')]):
            panel.paste(im.resize((w,h),Image.Resampling.LANCZOS),(32+col*(w+gutter),y))
        draw.text((32,y+h+9),f'Source frame {n}',fill=fg,font=label)
        draw.text((width-32,y+h+9),f'{n/50:.2f} s',fill=ash,font=small,anchor='ra')
    panel.save(out/(stem+'.jpg'),quality=96,subsampling=0)
def pack(frames,runs):
    with zipfile.ZipFile(out/'Bahrain-OVRTX-1080p.zip','w',compression=zipfile.ZIP_STORED) as z:
        for n,path in sorted(frames.items()):
            z.write(path,('Onboard' if n>=1114 else 'Trackside')+f'/Bahrain-OVRTX-{n:04d}.jpg')
        for run in dict.fromkeys(['ovreuse01',*runs]):
            folder=reviews/run
            prefix='Render records/'+run+'/'
            for name in ('receipt.json','render.jsonl','render-summary.json','optics.json'):
                z.write(folder/name,prefix+name)
            # Omit the absolute mount identifier; preserve the USD settings.
            usd=(folder/'render-product.usda').read_text()
            assert 'token omni:rtx:rendermode = "PathTracing"' in usd
            z.writestr(prefix+'RenderProduct-excerpt.usda', '#usda 1.0\n'+usd[usd.index('def Scope "Render"'):])
            lines=(folder/'render-ovrtx.log').read_text(errors='replace').splitlines()
            picked=[s for s in lines if 'Active GPU:' in s or 'loadVulkanGlobalFunctions.' in s]
            assert any('RTX PRO 6000' in s for s in picked)
            z.writestr(prefix+'device-excerpt.txt','\n'.join(picked)+'\n')
        z.writestr('Render records/frame-index.csv','source_frame,run,stage_frame,sha256\n'+''.join(
            f'{n},{p.parent.name},{n-1114 if n>=1114 else n},{hashlib.sha256(p.read_bytes()).hexdigest()}\n'
            for n,p in sorted(frames.items())))
    with zipfile.ZipFile(out/'Bahrain-OVRTX-1080p.zip') as z:
        assert not z.testzip() and sum(n.endswith('.jpg') for n in z.namelist())==len(frames)
if __name__=='__main__':
    files={}
    for n in sys.argv[1:]:
        files.update(receipt(n))
    if 1204 in files:
        sheet(files,[1204,1280,1400,1454],'Bahrain-OVRTX-Onboard','Onboard')
    if 387 in files:
        sheet(files,[242,387,404],'Bahrain-OVRTX-Trackside','Pit straight')
    pack(files,sys.argv[1:])
