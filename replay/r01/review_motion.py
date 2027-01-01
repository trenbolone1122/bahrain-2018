"""Encode a slate-free review from only rendered native 50 Hz samples."""
from pathlib import Path
import subprocess as sp
import sys
import json
import numpy as np
from PIL import Image
from response import respond

HERE=Path(__file__).resolve().parent


def encode(folder,out,cfg,keep):
    events=[json.loads(x) for x in (folder/'render.jsonl').read_text().splitlines()]
    header=next(x for x in events if x['event']=='open')
    assert header['size']==[1920,1080] and header['fps']==50 and header['mode']=='PathTracing'
    frames=[x for x in events if x['event']=='frame']
    assert events[-1]['event']=='finished' and frames
    assert all(s['converged'] for r in frames for s in r['samples'])
    ids=[r['frame'] for r in frames]
    assert ids==sorted(set(ids))
    groups=[]
    for n in ids:
        if not groups or groups[-1][1]+1!=n:groups.append([n,n])
        else:groups[-1][1]=n
    dest=out/'motion.mp4'
    cmd=['ffmpeg','-v','error','-nostdin','-n','-f','rawvideo','-pix_fmt','rgb24','-s','1920x1080',
         '-framerate','50','-i','pipe:0','-an','-vf','scale=in_range=full:out_range=tv:out_color_matrix=bt709',
         '-c:v','libx264','-threads','6','-pix_fmt','yuv420p','-color_primaries','bt709','-color_trc','bt709',
         '-colorspace','bt709','-preset','fast','-crf','13','-g','50','-movflags','+faststart',str(dest)]
    proc=sp.Popen(cmd,stdin=sp.PIPE)
    means=[]
    try:
        for row in frames:
            n=row['frame']
            assert row['file']==f'{n:06}.jpg'
            with Image.open(folder/row['file']) as im:
                assert im.size==(1920,1080)
                rgb=respond(np.asarray(im.convert('RGB')),n,cfg)
            proc.stdin.write(rgb.tobytes())
            if n in keep:
                Image.fromarray(rgb).save(out/('view-%06d.jpg'%n),quality=98,subsampling=0)
            means.append(round(float(rgb.mean()),3))
    finally:
        proc.stdin.close()
        status=proc.wait()
    if status:raise RuntimeError('Encode failed')
    meta=json.loads(sp.check_output(['ffprobe','-loglevel','error','-select_streams','v:0',
                  '-count_frames','-show_entries','stream=width,height,nb_read_frames,r_frame_rate',
                  '-of','json',str(dest)]))['streams'][0]
    assert (meta['width'],meta['height'],meta['r_frame_rate'],int(meta['nb_read_frames']))==(1920,1080,'50/1',len(ids))
    report=dict(stage=header['stage'],ranges=groups,frames=len(ids),mean=means,stream=meta)
    (out/'motion.json').write_text(json.dumps(report,indent=2))
    print('Review:',groups,meta,flush=True)


if __name__=='__main__':
    job=Path(sys.argv[1])
    controls=json.loads((job/'options.json').read_text())
    cfg=json.loads((HERE/controls.get('response','response-relit.json')).read_text())
    encode(job/'evidence',job/'return',cfg,set(controls['stills']))
