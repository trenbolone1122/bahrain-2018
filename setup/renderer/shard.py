"""Render overlapping frame intervals with OVRTX and verify recombination.

The smoke-test scene is 50 fps at 1920 x 1080. No clock is re-timed at a join.
All output outside the explicit return directory stays on the worker volume.
"""
import argparse
from collections import defaultdict
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import time

import numpy as np
from PIL import Image


def partition(first, last, lane, count):
    n = last - first + 1
    if not 0 <= lane < count <= n:
        raise ValueError("Invalid inclusive frame span or worker number")
    # One extra verification exposure on the right of each interior boundary.
    return list(range(first + n*lane//count, min(last+1, first + n*(lane+1)//count + 1)))


def render(args):
    from ovrender import render_frames
    if not args.stage.is_file():
        raise FileNotFoundError(args.stage)
    frames = partition(args.start,args.end,args.lane,args.count)
    args.out.mkdir(exist_ok=False,parents=True)
    result = args.return_dir or args.out/'return'
    result.mkdir(exist_ok=True,parents=True)
    gpu = subprocess.check_output(['nvidia-smi','--query-gpu=uuid,name,driver_version',
                                   '--format=csv,noheader'],text=True).strip().splitlines()
    if len(gpu)!=1 or 'RTX PRO 6000' not in gpu[0]:
        raise RuntimeError("Expose exactly one RTX PRO 6000 to each renderer")
    identity, name, version = gpu[0].split(', ')
    # Only a non-identifying digest is needed to check distinct devices.
    data = dict(lane=args.lane, count=args.count, device=name, driver=version,
                device_tag=hashlib.sha256(identity.encode()).hexdigest()[:16],
                frames=frames, started=time.time(), stage=args.stage.name,
                root_sha256=hashlib.sha256(args.stage.read_bytes()).hexdigest())
    summary = render_frames(args.stage, out=args.out, frames=frames, fps=50,
          width=1920, height=1080, subframes=3, shutter=.0095, spp=args.spp,
          spi=min(16,args.spp), denoise=True, cache='/tmp/bh-shaders',
          output='jpg', quality=96)
    events = [json.loads(s) for s in (args.out/'render.jsonl').read_text().splitlines()]
    rows = [r for r in events if r['event']=='frame']
    if not any(r['event']=='renderer' and r['enable_pathtracing'] and r['active_cuda_gpus']=='0'
               for r in events):
        raise RuntimeError("No path tracer attached to the selected device")
    if not any(r['event']=='open' and r['denoise'] and r['mode']=='PathTracing' for r in events):
        raise RuntimeError("Native denoised path tracing not requested")
    if [r['frame'] for r in rows]!=frames:
        raise RuntimeError("Frame sequence incomplete")
    for r in rows:
        if len(r['samples'])!=3 or not all(i['converged'] for i in r['samples']):
            raise RuntimeError("Invalid shutter exposure")
        if abs(r['samples'][1]['t_s']-r['frame']/50)>1e-8:
            raise RuntimeError("Incorrect clock at a shard boundary")
    native=(args.out/'render-ovrtx.log').read_text(errors='replace')
    errors=[l for l in native.splitlines() if '[Error]' in l or 'OPTIX_ERROR' in l]
    if errors:
        raise RuntimeError(errors[-1][:400])
    data.update(ended=time.time(), summary=summary, native_errors=len(errors),
                frame_start=data['started']+next(e['elapsed_s'] for e in events if e['event']=='first_step'),
                frame_end=data['started']+rows[-1]['elapsed_s'])
    for r in rows:
        f=args.out/r['file']
        with Image.open(f) as im:
            if im.size!=(1920,1080) or np.asarray(im)[::12,::12].std()<3:
                raise ValueError("Invalid picture: "+f.name)
        shutil.copyfile(f,result/f.name)
    shutil.copyfile(args.out/'render.jsonl',result/'render.jsonl')
    (result/'shard.json').write_text(json.dumps(data,indent=2))
    print('SHARD',json.dumps(data),flush=True)


def join(args):
    paths=defaultdict(list)
    data=[]
    for lane in range(args.count):
        base=Path(str(args.prefix)+'-'+str(lane))
        rec=json.loads((base/'shard.json').read_text())
        if rec['frames']!=partition(args.start,args.end,lane,args.count) or rec['lane']!=lane:
            raise RuntimeError(f'Unexpected frame ownership on lane {lane}')
        if rec['native_errors'] or rec['count']!=args.count:
            raise RuntimeError(f'Invalid run on lane {lane}')
        data.append(rec)
        for n in rec['frames']:
            paths[n].append(base/f'{n:06d}.jpg')
    if len({r['root_sha256'] for r in data})!=1:
        raise ValueError("Inconsistent scene roots")
    if sorted(paths)!=list(range(args.start,args.end+1)):
        raise ValueError('Missing frames')
    def overlap(first,last):
        return round(max(0,min(r[last] for r in data)-max(r[first] for r in data)),3)
    report=dict(count=args.count,unique_devices=len({r['device_tag'] for r in data}),
                worker_overlap_s=overlap('started','ended'),frame_loop_overlap_s=overlap('frame_start','frame_end'),
                unique_frames=len(paths),rendered_frames=sum(len(r['frames']) for r in data),
                subframes=sum(r['summary']['subframes'] for r in data), boundary_checks=[],
                native_errors=sum(r['native_errors'] for r in data),lanes=data)
    def pixels(path):
        with Image.open(path) as im:
            im.load()
            if im.size!=(1920,1080):raise ValueError("Resolution mismatch")
            return np.asarray(im.convert('RGB')).astype(np.int16)
    previous=None
    deltas=[]
    for n,files in sorted(paths.items()):
        # Use the copy from the preceding chunk for all common frames.
        frame=pixels(files[0])
        if len(files)>1:
            dif=np.abs(frame-pixels(files[1]))
            report['boundary_checks'].append(dict(frame=n,mean_abs_rgb=float(dif.mean()),
                                                   p99_abs_rgb=float(np.percentile(dif,99))))
        if previous is not None:
            deltas.append(float(np.abs(frame-previous).mean()))
        previous=frame
    report['min_consecutive_mae']=min(deltas)
    report['max_consecutive_mae']=max(deltas)
    report['continuous']=(len(report['boundary_checks'])==args.count-1 and
                          max([b['mean_abs_rgb'] for b in report['boundary_checks']]+[0])<2 and
                          report['min_consecutive_mae']>.05)
    args.out.mkdir(parents=True,exist_ok=False)
    (args.out/'verification.json').write_text(json.dumps(report,indent=2))
    print(json.dumps({k:v for k,v in report.items() if k!='lanes'},indent=2))
    if not report['continuous']:
        raise RuntimeError('Frame join requires inspection')
    for n,files in sorted(paths.items()):
        shutil.copyfile(files[0],args.out/f'{n:06d}.jpg')


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('command',choices=('render','join'))
    p.add_argument('--stage',type=Path)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--return-dir',type=Path)
    p.add_argument('--prefix',type=Path)
    p.add_argument('--lane',type=int)
    p.add_argument('--count',type=int,default=4)
    p.add_argument('--spp',type=int,default=16)
    p.add_argument('--start',type=int,required=True)
    p.add_argument('--end',type=int,required=True)
    a=p.parse_args()
    (render if a.command=='render' else join)(a)
