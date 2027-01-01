"""Review-camera response for linear OVRTX renders.

Independent of reference imagery. There is exactly one exposure curve per
shot, with optional slow lens-ramp keys: no pixel borrowing, frame-dependent
auto levels, grain, sharpening or generated blur. Dry and wet use the same
response. Local JPGs are a preview; full-resolution delivery uses RGB floats.
"""
from pathlib import Path
import argparse
import json
import numpy as np
from PIL import Image

HERE=Path(__file__).resolve().parent


def curve(n,config):
    section=next(r for r in config if r['first']<=n<=r['last'])
    xy=np.asarray(section['curve'],float)
    if (xy[0,0]!=0 or xy[-1,0]!=255 or not np.all(np.diff(xy,axis=0)>0)):
        raise ValueError('Camera curve must be strictly increasing')
    return section,np.interp(np.linspace(0,255,4096),xy[:,0],xy[:,1]).astype('float32')


def respond(rgb,n,config):
    c,lut=curve(n,config)
    a=rgb.astype(np.float32,copy=False)
    y=(a[...,0]*.2126+a[...,1]*.7152+a[...,2]*.0722)
    lookup=np.clip(np.rint(y*(4095./255.)),0,4095).astype(np.uint16)
    target=lut[lookup]
    if 'ramp' in c:
        anchors=np.asarray(c['ramp'],float)
        v=np.interp(n,anchors[:,0],anchors[:,1])
        target=target+np.float32(v)*(1-y/255)
    chroma=a-y[...,None]
    bias=np.asarray(c['bias'],np.float32)
    base=target[...,None]+bias*(1-(abs(y-110)/180)**2)[...,None]
    out=base+chroma*np.float32(c['sat'])
    return np.rint(np.clip(out,0.,255.)).astype(np.uint8)


def linear_response(rgb,n,config):
    x=np.maximum(np.float32(0.),rgb)
    y=np.minimum((x*(2.51*x+.03))/(x*(2.43*x+.59)+.14),1)
    encoded=np.where(y<=.0031308,12.92*y,1.055*np.power(y,1/2.4)-.055)
    return respond(encoded*255,n,config)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('folder',type=Path)
    p.add_argument('--out',required=True,type=Path)
    p.add_argument('--config',type=Path,default=HERE/'response.json')
    p.add_argument('--linear',action='store_true')
    p.add_argument('--frames',nargs='*',type=int)
    args=p.parse_args()
    cfg=json.loads(args.config.read_text())
    args.out.mkdir(parents=True,exist_ok=False)
    files=list(sorted(args.folder.glob('*.npy' if args.linear else '*.jpg')))
    if not files:raise ValueError('Missing pictures')
    for file in files:
        if not file.stem.isdigit():continue
        n=int(file.stem)
        if args.frames and n not in args.frames:continue
        if args.linear:
            out=linear_response(np.load(file,allow_pickle=False),n,cfg)
        else:
            with Image.open(file) as im:
                out=respond(np.asarray(im.convert('RGB')),n,cfg)
        Image.fromarray(out).save(args.out/(file.stem+'.jpg'),quality=97,subsampling=0)
