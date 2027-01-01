"""Create reversible calibration layers. Never issue final or edit the source models."""
import json
import os
from pathlib import Path
import sys
import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdLux, Sdf

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from targets import camera_layer
from targets.candidates import candidate
from cars.rig import CarRig, _flex, rot, quat, DRS, FLAP_OPEN_RAD, DEG


def wing(rig, entry, end):
    # Estimated visual endpoints. The flap and its mechanical actuator move together.
    actuator,base,eye=rig.jack
    for f,amount in [(0,0.),(entry-3,0.),(entry,.5),(entry+3,1.),(end,1.),(end+3,.5),(end+6,0.),(1093,0.)]:
        angle=amount*FLAP_OPEN_RAD
        rig.flap.Set(angle*DEG,f)
        pin=DRS+rot(quat(np.array([0.,1.,0.]),angle))@(eye-DRS)
        _flex(actuator,base,eye-base,pin-base,f)


def add_match_layers(job,base,out,options):
    cue_file=job/'lenses.csv'
    src=candidate.source()
    rows=candidate.build(src,options['camera']) if options.get('camera') else src
    cue_file.write_bytes(candidate.as_bytes(rows))
    lens=Usd.Stage.CreateNew(str(job/'lenses.usdc'))
    UsdGeom.Xform.Define(lens,'/World')
    camera_layer.write(lens,cue_file)
    lens.GetRootLayer().Save()
    del lens
    close_after={'W09_44':472,'MCL33_14':386,'VJM11_31':477,'RS18_27':477}
    inputlist=json.loads((base/'return/probe.json').read_text())
    results=[]
    for record in inputlist:
        name=record['weather']
        dry=name=='dry'
        stage_path=job/('matched-'+name+'.usdc')
        stage=Usd.Stage.CreateNew(str(stage_path))
        file=job/record['path'] if options.get('look') else base/record['path']
        stage.GetRootLayer().subLayerPaths=['./lenses.usdc',os.path.relpath(file,job)]
        stage.SetDefaultPrim(stage.GetPrimAtPath('/World'))
        stage.SetTimeCodesPerSecond(50);stage.SetFramesPerSecond(50)
        stage.SetStartTimeCode(0);stage.SetEndTimeCode(1093)
        UsdGeom.SetStageMetersPerUnit(stage,1.)
        UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
        for ident,end in close_after.items():
            rig=CarRig(stage,'/World/Cars/'+ident,ident)
            wing(rig,100,end)
            assert abs(rig.flap.Get(333))>20 and abs(rig.flap.Get(526))<.05
        if not dry and options.get('spray'):
            water=base.parent/options['spray']/'fx/spray.usdc'
            # Soft coverage uses a sibling PNG; the grain variant has explicit scalar opacity.
            assert water.is_file() and water.with_suffix('.film.json').is_file()
            assert json.loads((water.parent.parent/'result.json').read_text())['ok'] is True
            film=json.loads(water.with_suffix('.film.json').read_text())
            assert (film['layer']==water.name and film['status']=='PASS' and film['reopened'] is True
                    and film['emission_lighting'] is False and (
                        (film['mode']=='soft' and film['texture']=='spray.mist.png'
                         and water.with_name(film['texture']).is_file()) or
                        (film['mode']=='grain' and film['texture'] is None
                         and 0.<film['grain_opacity']<1.))), 'Incomplete or unverified spray'
            prim=UsdGeom.Xform.Define(stage,'/World/Spray').GetPrim()
            prim.GetReferences().AddReference(os.path.relpath(water,job),'/World/Spray')
            for nameplate in ('Fan','Mist'):
                pts=stage.GetPrimAtPath('/World/Spray/'+nameplate).GetAttribute('points')
                assert pts.GetNumTimeSamples()>=1094
        if options.get('fill'):
            # Indirect illumination from grandstands, floodlit paddock and airborne dust.
            # Fixed world-space strip. No parenting to cars, lens or paint material.
            for key,xyz,w,h in [('Pit', (241.,-6.,58.),780.,95.),
                                ('Corner',(676.,-36.,54.),176.,156.),
                                ('Exit',(673.,-162.,57.),116.,96.)]:
                light=UsdLux.RectLight.Define(stage,'/World/Bounce/'+key)
                light.CreateColorAttr(Gf.Vec3f(1.,.99,.956))
                light.CreateWidthAttr(w);light.CreateHeightAttr(h)
                light.CreateIntensityAttr(float(options['fill']))
                light.CreateNormalizeAttr(False)
                light.GetPrim().CreateAttribute('visibleInPrimaryRay',Sdf.ValueTypeNames.Bool,custom=False).Set(False)
                light.AddTranslateOp().Set(Gf.Vec3d(*xyz))
        stage.GetRootLayer().Save()
        del stage,rig
        scene=Usd.Stage.Open(str(stage_path))
        if scene.GetCompositionErrors():raise RuntimeError(str(scene.GetCompositionErrors())[:300])
        assert bool(scene.GetPrimAtPath('/World/Spray'))==bool(not dry and options.get('spray'))
        camera_layer.verify(scene,cue_file)
        record.update(path=stage_path.name,camera_revision=options.get('camera','original'),
                      spray=bool(not dry and options.get('spray')),fill=options.get('fill',0),
                      rear_wing='estimated activation; closing frames read from reference')
        results.append(record)
        print('MATCH',record['weather'],len(scene.GetUsedLayers()),'layers',flush=True)
    (out/'probe.json').write_text(json.dumps(results,indent=2))


if __name__=='__main__':
    job=Path(os.environ['BH_JOB'])
    options=json.loads((job/'options.json').read_text())
    add_match_layers(job,job.parent/options['source'],Path(os.environ['BH_OUT']),options)
