"""Full-pixel before and after: never alter, retouch, or grade the rendered source."""
from pathlib import Path
import hashlib, json, sys
from PIL import Image,ImageDraw,ImageFont
import numpy as np
root=Path(sys.argv[1])
job=root/sys.argv[2]
src=root/'mastercheck02/Bahrain-Master-0000.png'
old=Image.open(src).convert('RGB')
new=Image.open(job/'Bahrain-Floodlights-0000.png').convert('RGB')
assert old.size==new.size==(1920,1080)
rec=json.loads((job/'measurement.json').read_text())[0]
def sha(im):return hashlib.sha256(im.tobytes()).hexdigest()
assert sha(old)==rec['base_rgb_sha256']==sha(Image.open(job/'Before-0000.png').convert('RGB'))
assert sha(new)==rec['rgb_sha256'] and rec['source']==0
diff=np.abs(np.asarray(new,dtype=np.int16)-np.asarray(old,dtype=np.int16))
for label,(left,top,right,bottom) in {
    'Pit roof':(264,112,399,228),'Pit masts':(390,0,576,216),
    'Grandstand masts':(1015,63,1450,260),'Track':(1020,770,1460,1020),
    'Cars':(823,428,965,526),'White line':(687,650,787,875)}.items():
    def measure(im):
        region=np.asarray(im)[top:bottom,left:right]
        return [round(float(region.mean()),2),int(np.sum(region.min(axis=2)>225))]
    delta=diff[top:bottom,left:right]
    print(label,measure(old),measure(new),round(float(delta.mean()),4),int(delta.max()))
print('Identical pixels',int(np.all(diff==0,axis=2).sum()))
crop=(132,0,1532,372)
sheet=Image.new('RGB',(1400,880),'#0c1118')
draw=ImageDraw.Draw(sheet)
face=ImageFont.truetype('/usr/share/fonts/truetype/lato/Lato-Bold.ttf',27)
small=ImageFont.truetype('/usr/share/fonts/truetype/lato/Lato-Regular.ttf',21)
for i,(im,title) in enumerate(((old,'Previous render'),(new,'Restored lamp faces'))):
    y=i*440
    draw.text((24,y+34),title,font=face,fill='#f5f7fa',anchor='lm')
    draw.text((1374,y+34),'Bahrain 2018    /    OVRTX    /    Frame 0000    /    1:1 crop',font=small,fill='#bac5d0',anchor='rm')
    sheet.paste(im.crop(crop),(0,y+68))
dst=root/'Bahrain-Floodlights-Comparison.png'
sheet.save(dst,compress_level=5)
assert Image.open(dst).crop((0,508,1400,880)).tobytes()==new.crop(crop).tobytes()
