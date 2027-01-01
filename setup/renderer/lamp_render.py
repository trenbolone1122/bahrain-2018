"""Render direct, unscattered primary lamp paths with the production lens."""
import hashlib, json, os, time
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import ovrender as ov

job=Path(os.environ['BH_JOB'])
jobs=job.parent
out=job/'return'
read=lambda path:json.loads(path.read_text())
cfg=read(job/'options.json')
stage=jobs/cfg['faces']
assert read(stage/'result.json')['ok']
kind=cfg.get('camera','live')
info=read(stage/'return/faces.json')[kind]
ride=(kind=='ride')
assert kind in ('ride','live') and info['unit']==1133
assert info['original_heads']==dict(Floodlights=1075,StandLamps=415,Pits=329)
frames=cfg['frames']
assert frames and len(frames)==len(set(frames))
assert min(frames)>=0 and max(frames)<(439 if ride else 1061)
path=stage/info['layer']
assert hashlib.sha256(path.read_bytes()).hexdigest()==info['sha256']
timeline=jobs/'raceonboard01/return/onboard.csv' if ride else Path('setup/targets/cameras.csv')
os.environ['BH_SOURCE_AIR']='0' if ride else '1'
os.environ['BH_CAMERA_LAMPS']='1'
e=job/'evidence'
e.mkdir()
j=ov.Journal(e/'render.jsonl')
args=SimpleNamespace(mode='render',out=e,stage=path,camera=info['camera'],timeline=timeline,
                     width=2688 if ride else 1920,height=1512 if ride else 1080,
                     fps=50.,spp=32,spi=16,bounces=0,denoise=False,warmup=1,cache=Path('/tmp/bh-shaders'))
plan=ov.sampling_plan(frames,50,8,None,timeline)
assert [k for k,*_ in plan]==frames
j('primary_only',camera_path=kind,scene_hash=info['sha256'],source=stage.name,
  primary_coverage='native',shutter='box-midpoint',denoise=False,scatter=False)
with ov.session(args,j) as rt:
    tracer=ov.PathTracer(args,j,*rt)
    for index,(n,shot,cut,times) in enumerate(plan):
        hdr,stats=ov.render_linear(tracer,times,cut)
        assert hdr.dtype==np.float32 and hdr.shape==(args.height,args.width,3)
        assert len(stats)==8 and all(x['converged'] for x in stats)
        assert abs(sum(t['t_s'] for t in stats)/8-n/50)<1.e-7
        assert np.isfinite(hdr).all() and hdr.min()>=0
        energy=hdr.reshape(-1,3)
        ids=np.flatnonzero(np.any(energy!=0,axis=1)).astype(np.int32)
        rgb=energy[ids]
        peak=float(hdr.max())
        # A fully black frame is valid when the camera looks down. A
        # non-black road, second light bounce or a misbound USD is not.
        assert len(ids)<.15*len(energy),(n,len(ids),peak)
        if n==0 and not ride:
            assert 100<peak<9000 and len(ids)>250,(n,len(ids),peak)
            assert not np.any(hdr[830:1000,1040:1420]),'non-black tarmac in lamp pass'
        if index==0:
            if cfg.get('require_lamps',True):assert peak>1 and len(ids)>10,(peak,len(ids))
            j('first_frame_passed',frame=n,exposures=8,peak=peak,nonzero=len(ids))
        target=e/f'{n:06d}.npz'
        np.savez_compressed(target,indices=ids,rgb=rgb,shape=np.array(hdr.shape),frame=n)
        with np.load(target,allow_pickle=False) as z:
            assert np.array_equal(z['rgb'],rgb) and np.array_equal(z['indices'],ids)
        j('frame',frame=n,shot=shot,samples=stats,nonzero=len(ids),peak=peak,
          sha256=hashlib.sha256(target.read_bytes()).hexdigest())
        print('OVRTX primary lamp paths',n,len(ids),peak,flush=True)
        if index==0 or (index+1)%16==0 or index==len(plan)-1:
            print('SOURCE FRAME CHECKPOINT',n,flush=True)
j('finished',count=len(frames))
(out/'render.jsonl').write_bytes((e/'render.jsonl').read_bytes())
(out/'render-product.usda').write_bytes((e/'render-product.usda').read_bytes())
