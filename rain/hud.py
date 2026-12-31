"""The title dissolves before the divider reaches the middle. No control panel."""
from pathlib import Path
from PIL import Image, ImageDraw, ImageFont, ImageFilter
import math
root=Path(__file__).resolve().parent
fontroot=Path("fonts")
scale=3
def font(n,w):
    return ImageFont.truetype(str(fontroot/("Montserrat-"+w+".ttf")),n*scale)
def xy(*args):return tuple(round(a*scale) for a in args)
def label(name,layer):
    im=layer.resize((layer.width//scale,layer.height//scale),Image.Resampling.LANCZOS)
    (root/(name+".rgba")).write_bytes(im.tobytes())
def shadow(layer,r=4,a=.78,dy=2):
    m=layer.getchannel("A").filter(ImageFilter.GaussianBlur(r*scale))
    dark=Image.new("RGBA",layer.size)
    dark.paste((1,5,8,255),(0,dy*scale,layer.width,layer.height+dy*scale),m.point(lambda v:v*a))
    return dark
def title():
    im=Image.new("RGBA",xy(1200,124));d=ImageDraw.Draw(im)
    bits=[("Computer","Bold"),(" added rain.","SemiBold")]
    x=(im.width-sum(d.textlength(s,font=font(43,w)) for s,w in bits))/2
    assert x>scale*20
    for s,w in bits:
        f=font(43,w)
        d.text((x,78*scale),s,anchor="ls",fill="#ffffff",font=f)
        x+=d.textlength(s,font=f)
    result=shadow(im,11,.9,4);result.alpha_composite(shadow(im,3,.96,2));result.alpha_composite(im)
    label("title",result)
def grip():
    im=Image.new("RGBA",xy(248,88));d=ImageDraw.Draw(im)
    d.ellipse(xy(98,18,150,70),fill=(252,253,254,255))
    for s in [-1,1]:
        path=[xy(124+s*x,44+y) for x,y in [(6,-8),(14,0),(6,8)]]
        d.line(path,fill=(15,26,34,255),width=scale*3,joint="curve")
    for s,x in [("WET",49),("DRY",199)]:
        f=font(21,"Bold");width=d.textlength(s,font=f)+4*scale
        at=x*scale-width/2
        for c in s:
            d.text((at,52*scale),c,font=f,fill="white",anchor="ls")
            at+=d.textlength(c,font=f)+2*scale
    result=shadow(im,5,.94,3);result.alpha_composite(shadow(im,1.4,.9,1));result.alpha_composite(im)
    label("grip",result)
if __name__=="__main__":title();grip()
