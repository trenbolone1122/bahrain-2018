"""Non-destructive, editable shot roots over verified full motion and lighting.

The track reference is replaced, not duplicated. All cameras, linkage and car
motion come from one shared file. No plate, RGB data or 2D alignment is used.
"""
import json
import os
from pathlib import Path
import shutil
import sys

from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), str(ROOT/'setup/targets')]
import camera_layer
from cars.look import jacket
from replay.r01.track.boards import TRACK, ENTRY, PIT, EDITION, projected, relative


def check(ok, why):
    if not ok:
        raise ValueError(why)


def fill(stage, power, specular=None):
    # Preserve the same world-space bounce approximation as the look test.
    for name,p,w,h in [('Pit',(241.,-6.,58.),780.,95.),
                       ('Corner',(676.,-36.,54.),176.,156.),
                       ('Exit',(673.,-162.,57.),116.,96.)]:
        light=UsdLux.RectLight.Define(stage,'/World/Bounce/'+name)
        light.CreateColorAttr(Gf.Vec3f(1.,.99,.956))
        light.CreateWidthAttr(w)
        light.CreateHeightAttr(h)
        light.CreateIntensityAttr(float(power))
        light.CreateNormalizeAttr(False)
        if specular is not None:
            check(0. <= specular <= 1.,'Invalid bounce specular')
            UsdLux.LightAPI(light.GetPrim()).CreateSpecularAttr(float(specular))
            if specular==0.:
                light.GetPrim().CreateAttribute('ghostFactor',Sdf.ValueTypeNames.Float,custom=True).Set(1.)
        light.GetPrim().CreateAttribute('visibleInPrimaryRay',Sdf.ValueTypeNames.Bool,custom=True).Set(False)
        light.AddTranslateOp().Set(Gf.Vec3d(*p))


def wake_layers(stage,work,job,names):
    # Explicit lists, not prepends: the old spray is a reference inside a
    # sublayer. Prepending new geometry would compose two incompatible caches.
    result={}
    for root,source,filename in (
            ('WaterTracks',names['film'],'WaterTracks.usdc'),
            ('Spray',names['primary'],'spray.usdc'),
            ('TrafficSpray',names['field'],'spray.usdc')):
        check(source.isalnum() and source.isascii(),'Invalid input job')
        home=work/'jobs'/source
        check(json.loads((home/'result.json').read_text())['ok'],source+' did not pass')
        data=home/'fx'/filename
        check(data.is_file() and data.stat().st_size>0,'Missing '+str(data))
        prim='/World/'+root
        obj=UsdGeom.Xform.Define(stage,prim).GetPrim()
        ref=Sdf.Reference(relative(data,job),prim)
        check(obj.GetReferences().SetReferences([ref]),'Invalid '+root+' reference')
        check(stage.GetRootLayer().GetPrimAtPath(prim).referenceList.explicitItems==[ref],
              'Layer duplicated or weak')
        result[prim]={'input':source,'size':data.stat().st_size}
    return result


def validate(path, weather, board, camera_file,smoke,wakes=False):
    stage=Usd.Stage.Open(str(path))
    check(stage and not stage.GetCompositionErrors(), 'Unresolved layers')
    camera_layer.verify(stage,camera_file)
    check(stage.GetDefaultPrim().GetPath() == Sdf.Path('/World'),'Default prim')
    check(stage.GetRootLayer().GetPrimAtPath(TRACK).referenceList.explicitItems ==
          [Sdf.Reference(relative(board,path.parent),TRACK)],'One explicit board track required')
    for prim in (TRACK,'/World/Traffic'):
        check(stage.GetPrimAtPath(prim).GetVariantSet('weather').GetVariantSelection()==weather,prim)
    cars=stage.GetPrimAtPath('/World/Cars').GetChildren()
    check(len(cars)==4,'Four foreground cars')
    for car in cars:
        check(car.GetVariantSet('tires').GetVariantSelection()==weather, str(car.GetPath()))
        check(car.GetAttribute('xformOp:translate').GetNumTimeSamples()>=1094, 'Motion missing')
    check(bool(stage.GetPrimAtPath('/World/Incidents'))==(weather=='dry'),'Incident layer')
    check(bool(stage.GetPrimAtPath('/World/Spray'))==(weather=='wet'),'Spray layer')
    for root in ('WaterTracks','TrafficSpray'):
        check(bool(stage.GetPrimAtPath('/World/'+root))==(weather=='wet' and wakes),'Leaked '+root)
    if weather=='wet' and wakes:
        check(not any('warpthin01/' in a.identifier for a in stage.GetUsedLayers()),'Duplicate spray')
        for part in ('Fan','Mist'):
            mesh=UsdGeom.Mesh.Get(stage,'/World/TrafficSpray/'+part)
            check(mesh and mesh.GetPointsAttr().GetNumTimeSamples()>=1096,'Incomplete field wake')
        films=[p for p in Usd.PrimRange(stage.GetPrimAtPath('/World/WaterTracks'))
               if p.IsA(UsdGeom.Mesh) and p.GetAttribute('points').GetNumTimeSamples()>1]
        check(films,'No animated channels')
    if weather=='dry' and smoke!='baseline':
        for suffix in ('Lockup31FL','Looks/Smoke'):
            prim=stage.GetPrimAtPath('/World/Incidents/'+suffix)
            check(not prim or not prim.IsActive(),'Legacy smoke still active')
        for suffix in ('Skids','Traffic'):
            spark=stage.GetPrimAtPath('/World/Incidents/'+suffix)
            check(spark and spark.IsActive(),'Lost dry spark branch '+suffix)
    if weather=='wet':
        for part in ('Fan','Mist'):
            mesh=UsdGeom.Mesh.Get(stage,'/World/Spray/'+part)
            check(mesh.GetPointsAttr().GetNumTimeSamples()>=1096,'Incomplete Warp animation')
    for branch,count in ((PIT,3),(EDITION,35)):
        attr=stage.GetPrimAtPath(branch).GetAttribute('display:drawing')
        check(len(set(attr.Get(t) for t in range(1094)))==count,'Ad state count: '+branch)
    return dict(used_layers=len(stage.GetUsedLayers()), camera_checks=3282,
                traffic_children=len(stage.GetPrimAtPath('/World/Traffic').GetChildren()),
                boards=projected(stage,UsdGeom.Camera.Get(stage,camera_layer.PATH)))


def main():
    work=Path(os.environ['BH_WORK'])
    job=Path(os.environ['BH_JOB'])
    out=Path(os.environ['BH_OUT'])
    options=json.loads((job/'options.json').read_text())
    source=work/'jobs'/options['source']
    for name in (options['source'],'ads02','boards01'):
        check(json.loads((work/'jobs'/name/'result.json').read_text()).get('ok'),name+' is not verified')
    board=work/'replay/r01/track/boards01'/ENTRY
    check(board.is_file(),str(board))
    if options.get('road_finish'):
        from replay.r01.track.road_finish import build
        road=job/'road'
        controls=options.get('surface_settings',{})
        check(set(controls)<={'contrast','dry_rough','wet_rough','coat','wet_base_ior','dry_normal','apron'},'Unexpected road parameter')
        build(board,road,**controls)
        board=road/'SakhirRoad.usda'
        check(board.is_file(),str(board))
        for report in road.glob('*.json'):
            if report.stat().st_size<250000:shutil.copyfile(report,out/report.name)
    if options.get('kerb'):
        from replay.r01.kerb import author
        curb=job/'kerb'
        stats=author.build(board,curb)
        check(stats==author.check(board,curb),'Inconsistent kerb layer')
        (out/'kerb.json').write_text(json.dumps(stats,indent=2,default=str))
        board=curb/author.ENTRY
    if options.get('climb'):
        from replay.r01.track import exit_finish
        folder=job/'climb'
        detail=exit_finish.build(board,folder,**options.get('climb_material',{}))
        board=folder/exit_finish.ENTRY
        check(board.is_file(),'Missing exit road wrapper')
        for report in folder.glob('*.json'):
            if report.stat().st_size<250000:shutil.copyfile(report,out/('climb-'+report.name))
    mode=options.get('smoke','off')
    check(mode in ('off','baseline','thin'),'Unknown smoke option')
    if mode=='off':
        overlay=job/'SmokeOff.usda'
        shutil.copyfile(ROOT/'replay/r01/incidents/SmokeOff.usda',overlay)
    elif mode=='thin':
        from replay.r01.incidents.smoke_lite import build as smoke_build
        overlay=job/'SmokeLite.usdc'
        report=smoke_build(work/'replay/r01/incidents/incidents.usdc',overlay)
        (out/'smoke-study.json').write_text(json.dumps(report,indent=2,default=str))
        check(overlay.is_file(),'Missing sparse smoke override')
    camera_file=source/'return/lenses.csv'
    composition=json.loads((source/'scene/composition.json').read_text())
    check(composition['frames']==1094 and 'warpthin01/' in composition['inputs']['spray'],'Wrong stage')
    checkpoint={}
    records=[]
    for weather in ('dry','wet'):
        path=job/(weather+'.usda')
        paint=jacket(source/'scene'/path.name,path,**options.get('paint',{}))
        if weather=='dry' and mode!='baseline':
            layer=Sdf.Layer.FindOrOpen(str(path))
            layer.subLayerPaths=[relative(overlay,job)]+list(layer.subLayerPaths)
            check(layer.Save(),'Weather override')
            del layer
        stage=Usd.Stage.Open(str(path))
        check(stage.GetPrimAtPath(TRACK).GetReferences().SetReferences(
            [Sdf.Reference(relative(board,job),TRACK)]),'Replace, not append, the track')
        fill(stage,options.get('fill',.17),options.get('wet_fill_specular') if weather=='wet' else None)
        wakes=options.get('wakes')
        if weather=='wet' and wakes:
            links=wake_layers(stage,work,job,wakes)
            if options.get('mist_optics'):
                optics=options['mist_optics']
                check(.1<=optics['alpha']<=.99 and len(optics['tint'])==3,'Mist parameters')
                for plume in ('Spray','TrafficSpray'):
                    shader=stage.GetPrimAtPath('/World/'+plume+'/Looks/Mist/Surface')
                    check(shader and shader.GetAttribute('inputs:opacity').Get()>.9,'Unmatched mist')
                    shader.GetAttribute('inputs:opacity').Set(float(optics['alpha']))
                    shader.GetAttribute('inputs:diffuseColor').Set(Gf.Vec3f(*optics['tint']))
                links['mist']=optics
            (out/'wake-inputs.json').write_text(json.dumps(links,indent=2))
        if options.get('climb_fill'):
            from replay.r01.climb_lighting import attach
            report=attach(stage,power=options['climb_fill'])
            if options.get('climb_visible_diffuse'):
                stage.GetPrimAtPath('/World/Bounce/Climb').GetAttribute('ghostFactor').Set(0.)
                report['ghostFactor']=0.
            if options.get('climb_link'):
                scope=Sdf.Path('/World/Track/Climb')
                check(stage.GetPrimAtPath(scope),'Missing climb receivers')
                origin=Sdf.Path('/World/Bounce/Climb')
                common=Sdf.Path('/World/Bounce/ClimbAmbient')
                check(Sdf.CopySpec(stage.GetRootLayer(),origin,stage.GetRootLayer(),common),'Climb base')
                UsdLux.RectLight.Get(stage,common).GetIntensityAttr().Set(.22)
                report['base']=.22
                api=UsdLux.LightAPI(stage.GetPrimAtPath('/World/Bounce/Climb'))
                group=api.GetLightLinkCollectionAPI()
                group.CreateIncludeRootAttr(False)
                group.CreateExpansionRuleAttr(Usd.Tokens.expandPrims)
                targets=[scope]
                if weather=='wet' and wakes:targets.append(Sdf.Path('/World/WaterTracks'))
                group.CreateIncludesRel().SetTargets(targets)
                report['receivers']=list(map(str,targets))
            (out/(weather+'-climb-light.json')).write_text(json.dumps(report,indent=2,default=str))
        check(stage.GetRootLayer().Save(),'Save stage')
        del stage
        text=path.read_text()
        check('__modal/' not in text and '@/work/' not in text,'Private worker path')
        checkpoint[weather]=validate(path,weather,board,camera_file,mode,bool(wakes))
        checkpoint[weather]['lockup']=mode if weather=='dry' else 'none'
        checkpoint[weather]['paint']=paint
        records.append(dict(path=path.name,weather=weather,frames=list(range(1094)),studio_linkage=False))
        shutil.copyfile(path,out/path.name)
    check(checkpoint['dry']['boards']==checkpoint['wet']['boards'],'Weather shifted LED panels')
    (out/'probe.json').write_text(json.dumps(records))
    (out/'audit.json').write_text(json.dumps(checkpoint,indent=2,allow_nan=False))
    print('Checked both weather passes, shared motion, cameras, traffic and animated panels.')


if __name__=='__main__':
    main()
