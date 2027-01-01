"""Side-by-side proof only. Decoder and reference are never imported into OVRTX."""
import argparse
from pathlib import Path
import csv
import cv2
from PIL import Image, ImageDraw, ImageFont

ROOT=Path(__file__).resolve().parents[2]
OUT=ROOT/'out/match'
FONT=Path('/usr/share/fonts/truetype/lato')


def stills(path,ids):
    v=cv2.VideoCapture(str(path))
    v.set(cv2.CAP_PROP_POS_FRAMES,min(ids))
    for f in range(min(ids),max(ids)+1):
        if not v.grab():raise RuntimeError(f'No reference at f{f}')
        if f in ids:
            ok,im=v.retrieve()
            if not ok or im.shape!=(1080,1920,3):raise ValueError(f)
            yield f,Image.fromarray(im[:,:,::-1])
    v.release()


def main(a):
    W=a.width
    H=W*9//16
    assert 640<=W<=1920 and W%16==0
    cols=3 if a.initial else 2
    left=112
    gap=8
    top=76
    with (ROOT/'setup/targets/cameras.csv').open() as f:
        timeline=list(csv.DictReader(f))
    sheet=Image.new('RGB',(left+cols*(W+gap),top+len(a.ids)*(H+gap)),(16,19,21))
    d=ImageDraw.Draw(sheet)
    main_font=ImageFont.truetype(str(FONT/'Lato-Bold.ttf'),31)
    sub=ImageFont.truetype(str(FONT/'Lato-Regular.ttf'),21)
    ink=(232,235,234)
    dim=(162,172,179)
    mint=(118,216,200)
    headers=['Race footage','First OVRTX pass','Revised OVRTX pass'] if a.initial else ['Race footage','OVRTX reconstruction']
    d.text((18,31),'FRAME',font=sub,fill=dim)
    for j,name in enumerate(headers):
        d.text((left+j*(W+gap),20),name,font=main_font,fill=mint if j==cols-1 else ink)
    for i,(f,ref) in enumerate(stills(a.reference,set(a.ids))):
        y=top+i*(H+gap)
        d.text((18,y+12),f'{f:04}',font=main_font,fill=ink)
        d.text((18,y+58),f'{f/50:.2f} s',font=sub,fill=dim)
        d.text((18,y+89),timeline[f]['shot'],font=sub,fill=dim)
        paths=([a.initial] if a.initial else [])+[a.final]
        tiles=[ref]+[Image.open(folder/f'{f:06d}.jpg').convert('RGB') for folder in paths]
        for j,im in enumerate(tiles):
            if im.size!=(1920,1080):raise ValueError(im.size)
            img=im if W==1920 else im.resize((W,H),Image.Resampling.LANCZOS)
            sheet.paste(img,(left+j*(W+gap),y))
    sheet.save(a.out,quality=95,subsampling=0)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('final',type=Path)
    p.add_argument('--initial',type=Path)
    p.add_argument('--reference',type=Path,default=ROOT.parent/'bahrain/reference/clip.mp4')
    p.add_argument('--ids',type=int,nargs='+',required=True)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--width',type=int,default=960)
    main(p.parse_args())
