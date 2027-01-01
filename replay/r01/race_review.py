"""Review only: native dry previews with the 30-second race cut's source IDs."""
import argparse
from pathlib import Path
import json
from zipfile import ZipFile

from road_qa import read,frame,HERE,FONT,REF,Image,ImageDraw,ImageFont,cv2


def label(draw,x,y,txt,size,color='#DFE6E6'):
    draw.text((x,y),txt,fill=color,font=ImageFont.truetype(str(FONT/'Lato-Bold.ttf'),size))


def make(root,dst,keep526):
    cfg=json.loads((HERE/'response-climb.json').read_text())
    old=read([root/'surfacecheck01-0'],'dry')
    new=read([root/'chipcheck02-0',root/'chipcheck02-1'],'dry')
    later=read([root/'wearcheck01'],'dry')
    mid=read([root/'wakepreview01-0'],'dry')
    smoke=root/'scatter31b'
    assert json.loads((smoke/'receipt.json').read_text())['ok']
    test=json.loads((smoke/'scatter.json').read_text())
    assert len(test['frames'])==24 and test['frames']['574']['peak_delta']==0
    assert test['frames']['590']['max_opacity']>.5
    assert {228,229,230,231,232,233,234,236,251,498,526}==set(new)
    rgb=lambda p,n:Image.fromarray(frame(p[n],n,cfg))
    dst.mkdir(exist_ok=True)
    scenes=[(230,'Pit straight',rgb(new,230)),(526,'Alongside',rgb(old if keep526 else new,526)),
           (590,'Braking',Image.open(smoke/'000590.png').convert('RGB')),
           (640,'Turn 1',Image.open(smoke/'000640.png').convert('RGB')),
           (844,'Corner exit',rgb(mid,844)),(985,'Climb',rgb(later,985))]
    sheet=Image.new('RGB',(3852,3438),'#0D1417')
    d=ImageDraw.Draw(sheet)
    with ZipFile(dst/'Bahrain-Dry-Race-Frames.zip','w') as z:
        for i,(n,tag,im) in enumerate(scenes):
            assert im.size==(1920,1080)
            x,y=(i%2)*1932,(i//2)*1146
            sheet.paste(im,(x,y))
            label(d,x+17,y+1093,f'{n/50:.2f} s    /    {tag}    /    Frame {n}',29)
            name=f'Bahrain-{n:04d}-{tag.replace(" ","-")}.png'
            with z.open(name,'w') as f:im.save(f,format='PNG',compress_level=4)
    with ZipFile(dst/'Bahrain-Dry-Race-Frames.zip') as z:
        assert len(z.namelist())==6 and not z.testzip()
    sheet.save(dst/'Bahrain-Dry-Six-Frames.jpg',quality=96,subsampling=0)
    # Pixel-preserving cut-outs, same coordinates in every column of a row.
    cap=cv2.VideoCapture(str(REF))
    assert cap.get(5)==50 and cap.set(1,228)
    pairs=Image.new('RGB',(1236,1279),'#0D1417')
    d=ImageDraw.Draw(pairs)
    label(d,12,13,'Race footage',26)
    label(d,630,13,'Revised render',26,'#9EE4D1')
    j=0
    for n in range(228,237):
        ok,a=cap.read()
        assert ok and cap.get(1)==n+1
        if n not in (228,230,231,236):continue
        images=[Image.fromarray(a[:,:,::-1]),rgb(new,n)]
        y=57+305*j
        left=512+round(12*(n-230))
        top=365+round(10*(n-230))
        for k,im in enumerate(images):
            pairs.paste(im.crop((left,top,left+606,top+255)),(12+k*618,y))
        label(d,12,y+264,f'Frame {n}    /    {n/50:.2f} s',22)
        j+=1
    cap.release()
    pairs.save(dst/'Bahrain-First-Contact.png',compress_level=3)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('root',type=Path)
    p.add_argument('dst',type=Path)
    p.add_argument('--keep526',action='store_true')
    a=p.parse_args()
    cv2.setNumThreads(1)
    make(a.root,a.dst,a.keep526)
