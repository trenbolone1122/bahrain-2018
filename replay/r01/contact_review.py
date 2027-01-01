"""Compare the three contacts at the native pixel pitch of each source."""
import argparse
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont
import numpy as np
import subprocess as sp

def frame(path,i):
    buf=sp.check_output(['ffmpeg','-nostdin','-v','error','-threads','4','-i',str(path),
        '-vf',f'select=eq(n\\,{i})','-frames:v','1','-f','rawvideo','-pix_fmt','rgb24','pipe:1'])
    assert len(buf)==1920*1080*3
    return Image.frombytes('RGB',(1920,1080),buf)

def main():
    p=argparse.ArgumentParser()
    p.add_argument('new',type=Path)
    p.add_argument('output',type=Path)
    p.add_argument('--old',type=Path,required=True)
    p.add_argument('--broadcast',type=Path,default=Path('../bahrain/reference/clip.mp4'))
    a=p.parse_args()
    new=Image.open(a.new).convert('RGB')
    if new.size==(3840,1184):new=new.crop((1920,104,3840,1184))
    assert new.size==(1920,1080)
    inputs=[frame(a.broadcast,400),frame(a.old,16),new]
    # Source and reconstruction have a small framing difference. Recenter
    # each crop on the same physical car. No resizing, grading or warping.
    crops=[[(0,364),(618,190),(848,462)],[(67,355),(602,156),(889,436)]]
    labels=['Race broadcast','Previous OVRTX','Revised OVRTX']
    names=['#20    Main shower','#27    Rear spray and floor','#10    Underfloor scrape']
    w,h=592,460
    margin,gap=22,12
    panel=Image.new('RGB',(2*margin+3*w+2*gap,110+3*(h+54)+12),'#0c1215')
    d=ImageDraw.Draw(panel)
    def label(x,y,caption,size=26,fill='#f2f5f5'):
        font=ImageFont.truetype('/usr/share/fonts/truetype/lato/Lato-Bold.ttf',size)
        d.text((x,y),caption,font=font,fill=fill,anchor='lm')
    label(margin,32,'Bahrain    /    Frame 400',32)
    label(panel.width-366,33,'8.00 s      /      Native pixels, 1:1',24,'#cad2d6')
    for i,col in enumerate(labels):
        x=margin+i*(w+gap)
        label(x,85,col,26,'#a4ebd4' if i==2 else '#f2f5f5')
        for row,(left,top) in enumerate(crops[min(i,1)]):
            y=110+row*(h+54)
            im=inputs[i].crop((left,top,left+w,top+h))
            panel.paste(im,(x,y))
            if not i:label(x,y+h+24,names[row],23,'#c6d1d3')
    # Unaltered 8-bit bright coverage by physical region; not a particle count.
    for i,im in enumerate(inputs):
        zones=[(820,305,1060,433),(885,581,990,602),(1044,854,1227,879)] if not i else [
            (800,270,1040,398),(863,545,969,566),(1085,827,1268,852)]
        print(labels[i],[int((np.array(im.crop(box)).min(axis=2)>194).sum()) for box in zones])
    panel.save(a.output,quality=97,subsampling=0)

if __name__=='__main__':main()
