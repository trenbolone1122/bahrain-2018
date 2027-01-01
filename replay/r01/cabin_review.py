"""Matched onboard exposure check. No filters, compositing or camera changes."""
import argparse
import csv
import json
from pathlib import Path
from check_cut import REF,FONT,HERE,Image,ImageFont,ImageDraw,cv2


def render_log(folder):
    receipt=json.loads((folder/'receipt.json').read_text())
    assert receipt['ok'] and 'RTX PRO 6000' in receipt['gpu']
    rows=[json.loads(s) for s in (folder/'render.jsonl').read_text().splitlines()]
    info=next(r for r in rows if r['event']=='open')
    assert info['camera']=='/World/Cars/W09_44/ReplayCam' and info['fps']==50
    assert info['mode']=='PathTracing' and info['size']==[1920,1080]
    assert rows[-1]['event']=='finished'
    frames={}
    for row in rows:
        if row['event']!='frame':continue
        assert row['shot']=='ONBOARD' and all(s['converged'] for s in row['samples'])
        assert row['frame'] not in frames
        frames[row['frame']]=folder/row['file']
    return frames


def sheet(args):
    previous=render_log(args.previous)
    revised=render_log(args.revised)
    edit=HERE.parents[1]/'setup/records/raceonly01/edit.csv'
    with edit.open() as f:
        lookup={int(r['stage_frame']):r for r in csv.DictReader(f) if r['shot']=='ONBOARD'}
    assert sorted(lookup)==list(range(439))
    cap=cv2.VideoCapture(str(REF))
    assert cap.isOpened() and cap.get(5)==50
    frames=args.frames
    width=988
    h=width*9//16
    canvas=Image.new('RGB',(width*3+64,76+(h+62)*len(frames)),'#10171a')
    draw=ImageDraw.Draw(canvas)
    def label(x,y,s,size=28,ink='#edf2f2'):
        draw.text((x,y),s,font=ImageFont.truetype(str(FONT/'Lato-Bold.ttf'),size),fill=ink)
    for i,s in enumerate(['Race footage','Previous cockpit','Revised cockpit']):
        label(18+i*(width+16),18,s,33,'#95e0ce' if i==2 else '#edf2f2')
    for j,n in enumerate(frames):
        row=lookup[n]
        ref=int(row['reference_frame'])
        assert ref==n+1114 and cap.set(1,ref)
        ok,pixels=cap.read()
        assert ok and cap.get(1)==ref+1
        y=76+(h+62)*j
        with Image.open(previous[n]) as a,Image.open(revised[n]) as b:
            for i,im in enumerate([Image.fromarray(pixels[:,:,::-1]),a,b]):
                assert im.size==(1920,1080)
                canvas.paste(im.convert('RGB').resize((width,h),Image.Resampling.LANCZOS),
                             (16+i*(width+16),y))
        label(18,y+h+12,f"Source frame {ref}     /     {int(row['frame'])/50:.2f} s in the 30-second cut",25,'#c4cdcf')
    cap.release()
    canvas.save(args.output,quality=96,subsampling=0)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('previous',type=Path)
    p.add_argument('revised',type=Path)
    p.add_argument('output',type=Path)
    p.add_argument('frames',nargs='+',type=int)
    cv2.setNumThreads(1)
    sheet(p.parse_args())
