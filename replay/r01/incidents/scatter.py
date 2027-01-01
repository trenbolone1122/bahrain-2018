"""Apply the traced extinction in linear radiance before the camera response.

No mask from reference images. An estimate of single-scattered blue-grey
incident light, and Beer-Lambert attenuation to the first opaque surface.
"""
import json,os,sys
from pathlib import Path
import numpy as np
from PIL import Image
HERE=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(HERE))
from response import linear_response


def transport(hdr,depth,gain,scattering):
    assert hdr.shape==(1080,1920,3) and depth.shape==hdr.shape[:2]
    assert np.isfinite(depth).all() and depth.min()>=0. and np.isfinite(hdr).all()
    out=hdr.copy()
    visible=depth>0
    scatter=np.asarray(scattering,dtype='f4')
    frac=-np.expm1(-depth[visible,None]*gain)
    out[visible]+=frac*(scatter-out[visible])
    assert np.isfinite(out).all() and np.array_equal(hdr[~visible],out[~visible])
    return out


def run():
    jobs=Path('/work/jobs')
    dst=Path(os.environ['BH_OUT'])
    opt=json.loads((Path(os.environ['BH_JOB'])/'options.json').read_text())
    field=jobs/opt['cloud']
    finished=json.loads((field/'result.json').read_text())['ok']
    if not finished:assert opt.get('pilot') and not opt.get('clip')
    cfg=json.loads((HERE/'response-climb.json').read_text())
    src={}
    for name in opt['radiance']:
        job=jobs/name
        assert json.loads((job/'result.json').read_text())['ok']
        config=json.loads((job/'options.json').read_text())
        assert config['bare'] and config['linear'] and config['source']=='roadwear01'
        report=[json.loads(k) for k in (job/'evidence/render.jsonl').read_text().splitlines()]
        assert report[-1]['event']=='finished'
        for row in report:
            if row['event']!='frame':continue
            assert all(x['converged'] for x in row['samples'])
            src[row['frame']]=job/'evidence'/('%06d.npy'%row['frame'])
    stats={}
    mix=opt.get('gain',.89)
    ambient=opt.get('scatter',[.46,.53,.68])
    for n in sorted(src):
        if opt.get('pilot') and n not in opt['keep']:continue
        hdr=np.load(src[n],allow_pickle=False)
        with np.load(field/'field'/('%06d.npz'%n),allow_pickle=False) as f:
            tau=f['tau']
        rgb=transport(hdr,tau,mix,ambient)
        signal=linear_response(rgb,n,cfg)
        if n in opt['keep']:
            Image.fromarray(signal).save(dst/f'{n:06d}.png',compress_level=3)
        if 586<=n<=601:
            Image.fromarray(signal).save(Path(os.environ['BH_JOB'])/f'm{n:06d}.png',compress_level=2)
        stats[n]=dict(max_opacity=float(-np.expm1(-tau.max()*mix)),mean_depth=float(tau.mean()),
                      unchanged=int((tau==0).sum()),peak_delta=float(np.max(abs(hdr-rgb))))
        if n<575:assert stats[n]['peak_delta']==0
    assert set(opt['keep'])<=set(stats)
    print('Exposure checks',len(stats),'gain',mix,flush=True)
    (dst/'scatter.json').write_text(json.dumps(dict(settings=opt,frames=stats),indent=2))


if __name__=='__main__':run()
