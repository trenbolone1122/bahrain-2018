"""Sparse fit/lighting diagnostic with the four actual rigs, not the release compositor.

The camera clock and chassis transforms come from their own files. This layer
uses the rig's studio linkage solver and omits spray even in a surface test.
Only the listed shutter windows are keyed. Never render it as a race sequence.
"""
import csv
import json
import os
from pathlib import Path
import sys
import numpy as np
from pxr import Gf, Usd, UsdGeom

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from cars.rig import CarRig
from targets import camera_layer


def make(cache_path,archive,track_path,frames,layer,wet):
    def rel(path):
        return Path(os.path.relpath(path,layer.parent)).as_posix()
    selector='wet' if wet else 'dry'
    manifest=json.loads((archive/'manifest.json').read_text())
    with camera_layer.DEFAULT.open() as source:
        table=list(csv.DictReader(source))
    with np.load(cache_path,allow_pickle=False) as data:
        ticks,ids=data['time'],list(map(int,data['car']))
        pos,quats,speed_angle=data['asset_pos'],data['quat'],data['spin']
        steer,travel=data['wheel_steer'],data['compression']
    assert set(ids)=={44,14,27,31} and np.all(np.diff(ticks)>0)
    stage=Usd.Stage.CreateNew(str(layer))
    root=UsdGeom.Xform.Define(stage,'/World').GetPrim()
    stage.SetDefaultPrim(root)
    root.SetCustomDataByKey('diagnostic','Lighting and import check only. No final suspension, spray or timed pass.')
    camera_layer.write(stage)
    track=UsdGeom.Xform.Define(stage,'/World/Track').GetPrim()
    track.GetReferences().AddReference(rel(track_path),'/World/Track')
    weather=track.GetVariantSet('weather')
    if selector not in weather.GetVariantNames() or not weather.SetVariantSelection(selector):
        raise RuntimeError('Track failed to compose')
    rig=[]
    for ident,spec in manifest.items():
        path='/World/Cars/'+ident
        x=UsdGeom.Xform.Define(stage,path)
        x.GetPrim().GetReferences().AddReference(rel(archive/spec['usd']),'/Car')
        car=CarRig(stage,path,ident)
        car.tires(selector)
        rig.append((ids.index(spec['number']),car,x.AddTranslateOp(),x.AddOrientOp()))
    print('Assembled',len(rig),'cars and track',selector,flush=True)
    for f in frames:
        r=table[f]
        for dt in (-float(r['shutter'])/2,0.,float(r['shutter'])/2):
            sample=float(r['time'])+dt
            k=int(np.searchsorted(ticks,sample))
            if not 0<k<len(ticks):raise ValueError(sample)
            u=(sample-ticks[k-1])/(ticks[k]-ticks[k-1])
            tc=f+dt*50
            for i,car,trans,rot in rig:
                def mix(values):
                    return values[k-1,i]*(1-u)+values[k,i]*u
                a,b=quats[k-1,i],quats[k,i]
                q=a*(1-u)+b*(u if np.dot(a,b)>=0 else -u)
                trans.Set(Gf.Vec3d(*map(float,mix(pos))),tc)
                rot.Set(Gf.Quatf(float(q[3]),Gf.Vec3f(*map(float,q[:3]))).GetNormalized(),tc)
                steering=mix(steer)
                car.drive(tc,mix(speed_angle),steering,mix(travel),float(steering[:2].mean()*10))
    if stage.GetCompositionErrors():raise RuntimeError(str(stage.GetCompositionErrors())[:500])
    stage.GetRootLayer().Save()
    del rig,track,root,stage
    scene=Usd.Stage.Open(str(layer))
    if not scene or scene.GetCompositionErrors():raise RuntimeError('Cannot reopen '+str(layer))
    camera_layer.verify(scene)
    for ident,spec in manifest.items():
        path='/World/Cars/'+ident
        root=scene.GetPrimAtPath(path)
        if root.GetVariantSet('tires').GetVariantSelection()!=selector:
            raise ValueError('Bad tire variant')
        for w in spec['wheels'].values():
            tire=scene.GetPrimAtPath(path+'/'+w['tire'])
            if not tire or not tire.GetChildren():raise ValueError('No tire children')
    evidence=dict(diagnostic=True,car_ids=list(manifest),weather=selector,
                  frames=frames,physics=cache_path.parent.name,linked_layers=len(scene.GetUsedLayers()),
                  size=layer.stat().st_size,path=layer.name,studio_linkage=True)
    print('PILOT',json.dumps(evidence),flush=True)
    return evidence


if __name__=='__main__':
    job=Path(os.environ['BH_JOB'])
    work=Path(os.environ['BH_WORK'])
    out=Path(os.environ['BH_OUT'])
    opt=json.loads((job/'options.json').read_text())
    assert all(json.loads((work/'jobs'/name/'result.json').read_text())['ok']
               for name in ('carmodel01','carrig01','trackusd01'))
    frames=sorted(set(map(int,opt['frames'])))
    results=[make(work/'jobs'/opt['fit']/'race.npz',work/'model/cars',
                  work/'replay/r01/track/Sakhir.usda',frames,
                  job/('wet.usdc' if wet else 'dry.usdc'),wet) for wet in (False,True)]
    (out/'probe.json').write_text(json.dumps(results,indent=2))
