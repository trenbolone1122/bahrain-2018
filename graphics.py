"""Original lower thirds, and replay. No pixels from the reference movie."""
from PIL import Image, ImageDraw, ImageFont, ImageFilter
from pathlib import Path
import numpy as np
import math,json,zlib
ROOT=Path(__file__).resolve().parent
OUT=ROOT/"art"
OUT.mkdir(exist_ok=True)
fonts=Path("fonts")
def face(px,weight="SemiBold"):
    return ImageFont.truetype(str(fonts/("Montserrat-"+weight+".ttf")),px)
def txt(img,xy,what,px,color,weight="SemiBold",anchor="ls",sp=0):
    d=ImageDraw.Draw(img)
    f=face(px,weight)
    if sp==0:d.text(xy,what,color,font=f,anchor=anchor)
    else:
        x,y=xy
        for c in what:
            d.text((x,y),c,color,font=f,anchor="ls");x+=d.textlength(c,f)+sp
def store(layer,name):
    layer.save(OUT/(name+".png"))
    (OUT/(name+".deflate")).write_bytes(zlib.compress(layer.tobytes(),4))
def banner(replay):
    w,h=(608,93) if replay else (724,93)
    s=Image.new("RGBA",(w,h))
    d=ImageDraw.Draw(s)
    bar=(19,17,29,249);c=(29,224,195,255) if replay else (245,40,31,255)
    d.rounded_rectangle((0,0,w-1,h-1),radius=15,fill=bar);d.rectangle((0,0,w,34),bar)
    d.rectangle((0,0,50,93),bar);d.rectangle((14,15,21,76),c)
    if replay:
        txt(s,(35,41),"MERCEDES",37,"white","Bold")
        txt(s,(34,77),"Onboard replay",27,(222,223,227),"Regular")
        txt(s,(597,43),"44",43,c,"BoldItalic","rs")
        txt(s,(597,78),"W09",26,c,"Bold","rs")
    else:
        txt(s,(35,41),"BAHRAIN GRAND PRIX",36,"white","Bold")
        txt(s,(35,77),"Sakhir, 2018",27,(222,223,227),"Regular")
        txt(s,(701,42),"LAP 5",32,"white","Bold","rs")
    store(s,"onboard" if replay else "intro")
def replay():
    y,x=np.mgrid[0:1080,0:1920].astype("float32")
    u=x+.94*y
    bg=np.empty((1080,1920,3),np.float32)
    n=np.clip((1-y/1080)*.84+.15*np.cos(u/330),.0,1.)
    for k,(a,b) in enumerate([(6,34),(5,36),(11,46)]):bg[:,:,k]=a+n*(b-a)
    for left,right in [(615,667),(685,845),(872,932),(2040,2092),(2120,2410)]:
        m=(u>=left)&(u<right)
        grad=(u[m]-left)/(right-left)
        bg[m]+=np.array([13,13,14])[None,:]*(1-grad[:,None])
        bg[(u>=left)&(u<left+1.5)]+=np.array([51,48,52])
        bg[(u>=right)&(u<right+3)]*=.55
    def slash(a,b,color,first,last):
        m=(u>=a)&(u<b)&(y>=first)&(y<last)
        f=(u[m]-a)/(b-a)
        light=.6+.42*f+.32*np.exp(-((x[m]-788)/110)**2)+.12*np.exp(-((x[m]-1220)/160)**2)
        bg[m]=np.clip(light[:,None]*np.array(color),0,255)
        bg[(u>=a)&(u<a+2)&(y>=first)&(y<last)]=[250,122,114]
    for j in range(3):slash(875+68*j,924+68*j,[224,18,29],355,719)
    slash(1117,1901,[215,16,25],355,719)
    plate=Image.fromarray(np.clip(bg,0,255).astype("uint8"))
    txt(plate,(992,623),"44",285,(250,249,246),"BlackItalic","ms")
    txt(plate,(1150,681),"ONBOARD",28,(249,249,247),"BoldItalic","rs")
    store(plate,"replay")
if __name__=="__main__":
    banner(False);banner(True);replay()
