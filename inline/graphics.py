"""Rasterize small type layers only. The moving imagery is composed in edit.cpp."""
import struct,zlib
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
base=Path("fonts")
out=bytearray()
def face(w,n):
    if w=="mono":return ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf",n)
    return ImageFont.truetype(str(base/("Montserrat-"+w+".ttf")),n)
def label(tag,text,size=44,weight="SemiBold",rgb=(248,250,248),spaced=0):
    ft=face(weight,size)
    width=round(ft.getlength(text))+len(text)*spaced+18
    im=Image.new("RGBA",(width,round(size*1.48)+5))
    d=ImageDraw.Draw(im)
    if spaced:
        x=6
        for ch in text:
            d.text((round(x),4),ch,font=ft,anchor="lt",fill=rgb)
            x+=ft.getlength(ch)+spaced
    else:d.text((6,3),text,font=ft,fill=rgb,anchor="lt")
    box=im.getbbox()
    if not box:raise ValueError(tag)
    im=im.crop(box)
    if im.width>1750:raise ValueError((tag,im.width))
    out.extend(struct.pack("<32sii",tag.encode(),*im.size))
    out.extend(im.tobytes())
teal=(86,245,209)
gold=(255,187,95)
for k,s in [
("intro","BAHRAIN 2018   /   LAP 5"),
("path","ORIGINAL FOOTAGE   /   TURN 1"),
("mesh","C++   /   CUDA   /   OPTIX"),
("rig","STEERING RIG"),
("board","ONBOARD RENDER"),
("weather","WEATHER   /   RAIN"),
("exit","CAMERA   /   TRACKSIDE")]:
    label(k,s,25,"mono",gold if k=="rig" else teal,2)
label("headline","Computer rebuilt the triple overtake",62,"Bold")
label("cars","Computer used footage and race timing to plot 14 car paths.",43)
label("geometry","Computer used over 5 million triangles for the car and driver.",40)
label("hands","Computer linked the hands to the steering wheel.",42)
label("sync","One steering input drives both views.",41)
label("frozen","The car paths stayed the same.",42)
label("outside","Back to the dry track.",42)
for i in range(10):label("d"+str(i),str(i),34,"mono")
for k,s in [("degree","°"),("left","L"),("right","R"),("km","KM/H"),("gear","GEAR")]:
    label(k,s,30 if k=="degree" else 21,"mono")
Path(__file__).with_name("labels.z").write_bytes(zlib.compress(out,8))
