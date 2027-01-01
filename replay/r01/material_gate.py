"""Compare two identically framed renders at native pixel scale. No image repair."""
from pathlib import Path
import argparse
import json
import cv2
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from response import respond


HERE=Path(__file__).resolve().parent
PLAN=[('dry',640,(1130,0,1898,350),'Turn 1   /   Smoke and kerb'),
      ('dry',640,(291,682,1059,1032),'Turn 1   /   Dry asphalt'),
      ('wet',844,(1152,252,1920,602),'Exit   /   Wet reflection'),
      ('wet',333,(544,0,1312,350),'Straight   /   Wet reflection')]
MASKS=[('dry',640,(1280,16,1634,172),'smoke'),
       ('dry',640,(390,775,760,960),'grain'),
       ('wet',844,(1410,379,1872,550),'hotspot'),
       ('wet',720,(1410,379,1872,550),'hotspot'),
       ('dry',844,(1410,379,1872,550),'control')]


def read(directory,name):
    result={}
    modes=('dry','dry','wet','wet') if (directory/(name+'-3')).is_dir() else ('dry','wet')
    for n,key in enumerate(modes):
        folder=directory/(name+'-'+str(n))
        receipt=json.loads((folder/'receipt.json').read_text())
        assert receipt['ok'] and 'RTX PRO 6000' in receipt['gpu']
        render=[json.loads(line) for line in (folder/'render.jsonl').read_text().splitlines()]
        assert render[-1]['event']=='finished'
        info=next(r for r in render if r['event']=='open')
        assert info['size']==[1920,1080] and info['stage']==key+'.usda'
        for row in render:
            if row['event']!='frame':continue
            assert all(sample['converged'] for sample in row['samples'])
            assert (key,row['frame']) not in result
            result[key,row['frame']]=folder/row['file']
    return result


def measure(source):
    result={}
    for weather,n,box,scope in MASKS:
        image=np.asarray(Image.open(source[weather,n]).crop(box).convert('L'),dtype='float32')
        low=cv2.GaussianBlur(image,(0,0),1.35)
        key=f'{weather}-{n}-{scope}'
        result[key]=dict(median=float(np.median(image)),
               black_pct=round(float((image<=10).mean()*100),3),
               bright_pct=round(float((image>=235).mean()*100),3),
               fine_contrast=round(float(np.median(np.abs(image-low))),3),rect=box)
    return result


def board(old,new,out):
    cfg=json.loads((HERE/'response-relit.json').read_text())
    sheet=Image.new('RGB',(1584,1738),'#111618')
    draw=ImageDraw.Draw(sheet)
    def txt(x,y,text,size=24,color='#F5F5F1'):
        font=ImageFont.truetype('/usr/share/fonts/truetype/lato/Lato-Bold.ttf',size)
        draw.text((x,y),text,font=font,fill=color)
    txt(20,10,'Bahrain 2018    /    Surface checks',32)
    txt(1014,19,'NATIVE 1:1 CROPS     /     1920 × 1080 OVRTX',21,'#9CC3C0')
    for i,(w,n,box,title) in enumerate(PLAN):
        y=66+i*414
        txt(20,y,f'F{n:04d}     {title}')
        txt(620,y+3,'PREVIOUS',19,'#A8B0B4')
        txt(802,y+3,'REVISION',19,'#84D6C4')
        for j,pair in enumerate((old,new)):
            part=Image.open(pair[w,n]).crop(box).convert('RGB')
            sheet.paste(Image.fromarray(respond(np.asarray(part),n,cfg)),(20+j*780,y+42))
    sheet.save(out,quality=97,subsampling=0)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('root',type=Path)
    p.add_argument('--old',default='fullcheck01')
    p.add_argument('--new')
    p.add_argument('--out',type=Path)
    args=p.parse_args()
    base=read(args.root,args.old)
    print(json.dumps(measure(base)))
    if args.new:
        new=read(args.root,args.new)
        print(json.dumps(measure(new)))
        board(base,new,args.out)
