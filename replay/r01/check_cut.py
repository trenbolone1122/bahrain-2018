"""Join only diagnostic stills. Left: decoded live reference. Other columns: OVRTX."""
import argparse
import json
from pathlib import Path
import cv2
from PIL import Image, ImageDraw, ImageFont
import numpy as np
from response import respond

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
REF=ROOT.parent/'bahrain/reference/clip.mp4'
FONT=Path('/usr/share/fonts/truetype/lato')


def read_probes(root,name):
    result={'dry':{},'wet':{}}
    modes=('dry','dry','wet','wet') if (root/(name+'-3')).is_dir() else ('dry','wet')
    for lane,weather in enumerate(modes):
        folder=root/(name+'-'+str(lane))
        record=json.loads((folder/'receipt.json').read_text())
        assert record['ok'] and 'RTX PRO 6000' in record['gpu']
        rows=[json.loads(s) for s in (folder/'render.jsonl').read_text().splitlines()]
        event=next(r for r in rows if r['event']=='open')
        assert event['stage']==weather+'.usda' and event['mode']=='PathTracing'
        assert event['size']==[1920,1080] and event['fps']==50
        assert rows[-1]['event']=='finished'
        for row in rows:
            if row['event']!='frame':
                continue
            n=row['frame']
            assert n not in result[weather] and all(s['converged'] for s in row['samples'])
            assert row['file']==f'{n:06}.jpg'
            path=folder/row['file']
            assert path.is_file() and Image.open(path).size==(1920,1080)
            result[weather][n]=path
    return result


def sheet(result,frames,dst,width,modes,cfg,ref):
    cols=len(modes)+1
    gap=8
    margin=98
    H=width*9//16
    sheet=Image.new('RGB',(margin+(width+gap)*cols,68+(H+gap)*len(frames)),(16,20,21))
    d=ImageDraw.Draw(sheet)
    fnt=ImageFont.truetype(str(FONT/'Lato-Bold.ttf'),27)
    small=ImageFont.truetype(str(FONT/'Lato-Regular.ttf'),18)
    ink=(233,238,239)
    for col,title in enumerate(['Race footage']+[{'dry':'OVRTX  /  Dry','wet':'OVRTX  /  Wet visualization'}[m] for m in modes]):
        d.text((margin+col*(width+gap),17),title,font=fnt,fill=(143,223,206) if col else ink)
    for i,n in enumerate(frames):
        y=68+i*(H+gap)
        d.text((14,y+8),f'{n:04d}',font=fnt,fill=ink)
        d.text((14,y+45),f'{n/50:.2f} s',font=small,fill=(179,188,191))
        ref.set(cv2.CAP_PROP_POS_FRAMES,n)
        ok,pic=ref.read()
        assert ok and ref.get(cv2.CAP_PROP_POS_FRAMES)==n+1
        ims=[Image.fromarray(cv2.cvtColor(pic, cv2.COLOR_BGR2RGB))]
        for mode in modes:
            with Image.open(result[mode][n]) as rendered:
                ims.append(Image.fromarray(respond(np.asarray(rendered),n,cfg)))
        for col,im in enumerate(ims):
            assert im.size==(1920,1080)
            sheet.paste(im if width==1920 else im.resize((width,H),Image.Resampling.LANCZOS),
                        (margin+col*(width+gap),y))
    sheet.save(dst,quality=96,subsampling=0)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('root',type=Path)
    p.add_argument('name')
    p.add_argument('out',type=Path)
    p.add_argument('frames',type=int,nargs='+')
    p.add_argument('--width',type=int,default=752)
    p.add_argument('--dry-only',action='store_true')
    p.add_argument('--config',type=Path,default=HERE/'response-relit.json')
    a=p.parse_args()
    assert a.width%16==0 and 400<=a.width<=1920
    data=read_probes(a.root,a.name)
    print({k:sorted(v) for k,v in data.items()})
    cv2.setNumThreads(1)
    v=cv2.VideoCapture(str(REF))
    assert v.get(cv2.CAP_PROP_FPS)==50
    sheet(data,a.frames,a.out,a.width,['dry'] if a.dry_only else ['dry','wet'],
          json.loads(a.config.read_text()),v)
    v.release()
