"""Wet material and geometry overrides only; never change approved vehicle motion."""
from pathlib import Path
import json,csv,os
import numpy as np
from PIL import Image
from pxr import Usd,UsdGeom,UsdShade,Sdf,Gf
def build(j,kind):
    out=j/'return';jobs=j.parent
    read=lambda p:json.loads(p.read_text())
    sources=[('straight','ogstraightvaluesmaster03/master.usdc',0,720),('verge','ogstraightvaluesmasterverge02/verge.usdc',720,960),('crest','ogstraightvaluesmastercrest02/crest.usdc',960,1061)]
    layers=[('Spray','nybhprimary01','spray.usdc'),('TrafficSpray','nybhtraffic01','spray.usdc'),('WaterTracks','filmwake02','WaterTracks.usdc')]
    for _,d,_ in layers:assert read(jobs/d/'result.json')['ok'],d
    if j.name.endswith('02'):
        from water_batch import repack
        repack(j)
    if j.name.endswith(('03','04')):
        base=jobs/'nybhwetstage02'
        assert read(base/'result.json')['ok']
        audit=read(base/'return/batching.json')
        assert audit['output_triangles']==audit['input_triangles']==3518348
        (out/'batching.json').write_bytes((base/'return/batching.json').read_bytes())
    # Preserve the source depth atlas. Convert film controls to a broken clear
    # coat and finite roughness over the full-resolution production grain.
    tex=jobs.parent/'replay/r01/track/textures/Sakhir_film.png'
    image=np.asarray(Image.open(tex).convert('RGB'))
    assert image.shape==(2458,8192,3)
    road=np.empty_like(image)
    for n in range(0,len(image),64):
        s=slice(n,n+64);a=image[s].astype('f4')/255
        road[s,:,0]=np.clip(.345+.60*a[:,:,0],.36,.88)*255
        road[s,:,1]=np.clip(.76*a[:,:,1],0,.92)*255
        road[s,:,2]=np.clip(.074+.87*a[:,:,2],.09,.5)*255
    Image.fromarray(road).save(j/'Film.png',compress_level=2)
    report={}
    for name,src,lo,hi in sources:
        file=j/(name+'.usda');st=Usd.Stage.CreateNew(str(file));L=st.GetRootLayer()
        L.subLayerPaths=['../'+src]
        st.SetDefaultPrim(st.GetPrimAtPath('/World'))
        st.SetTimeCodesPerSecond(50);st.SetFramesPerSecond(50);st.SetStartTimeCode(0);st.SetEndTimeCode(1060)
        UsdGeom.SetStageMetersPerUnit(st,1.);UsdGeom.SetStageUpAxis(st,'Z')
        assert not st.GetCompositionErrors()
        cars=st.GetPrimAtPath('/World/Cars').GetChildren()
        assert len(cars)==4
        anchors={str(c.GetPath()):UsdGeom.Xformable(c).ComputeLocalToWorldTransform(lo) for c in cars}
        for c in cars:
            var=c.GetVariantSet('tires')
            assert var.SetVariantSelection('wet') and var.GetVariantSelection()=='wet'
        for key in ['Track','Traffic']:
            var=st.GetPrimAtPath('/World/'+key).GetVariantSet('weather')
            assert var.SetVariantSelection('wet') and var.GetVariantSelection()=='wet'
        for key in ('OriginalContact','SupplementalContact','Incidents'):
            p=st.GetPrimAtPath('/World/'+key)
            if p:p.SetActive(False)
        for prim,d,entry in layers:
            path='/World/'+prim
            p=UsdGeom.Xform.Define(st,path).GetPrim()
            p.SetActive(True)
            ref='./Batched.usdc' if prim=='WaterTracks' and (j/'Batched.usdc').is_file() else '../'+d+'/fx/'+entry
            if prim=='WaterTracks' and j.name.endswith(('03','04')):ref='../nybhwetstage02/Batched.usdc'
            assert p.GetReferences().SetReferences([Sdf.Reference(ref,path)])
            assert p.GetChildren(),path
        count=0
        for sec in ['Circuit','Pavement','Pits']:
            for m in st.GetPrimAtPath('/World/Track/'+sec+'/Looks').GetChildren():
                cat=m.GetCustomDataByKey('bridge:finish')
                if cat not in ['ASPHALT','ROADPAINT'] or not m.GetChild('Film'):continue
                surface=UsdShade.Shader(m.GetChild('Surface'))
                film=UsdShade.Shader(m.GetChild('Film'))
                film.GetInput('file').Set(Sdf.AssetPath('./Film.png'))
                for key,channel in zip(['roughness','clearcoat','clearcoatRoughness'],'rgb'):
                    assert surface.GetInput(key).ConnectToSource(film.CreateOutput(channel,Sdf.ValueTypeNames.Float))
                alb=m.GetChild('LockColor')
                if alb and cat=='ASPHALT':
                    a=alb.GetAttribute('inputs:scale')
                    if a and a.Get():
                        col=a.Get()
                        a.Set(Gf.Vec4f(*[float(k)*.68 for k in col[:3]],1))
                count+=1
        assert count>=150,count
        extra=0
        if name=='crest' and j.name.endswith(('03','04')):
            # The detailed 4K crest was made as a dry-only overlay. Its shader is
            # not underneath Sakhir's weather switch. Retain normals and wear, and
            # recover a roughness field from the same 4K binder texture.
            T=Sdf.ValueTypeNames
            for mat in st.GetPrimAtPath('/World/Track/Climb/Looks').GetChildren():
                label=mat.GetName()
                if not label.startswith(('Binder_','Line')):continue
                ink=label.startswith('Line')
                surface=UsdShade.Shader(mat.GetChild('Surface'))
                tex=UsdShade.Shader(mat.GetChild('Albedo'))
                old=tex.GetInput('scale').Get()
                gain=.87 if ink else .55
                tex.GetInput('scale').Set(Gf.Vec4f(*[float(k)*gain for k in old[:3]],1.))
                surface.CreateInput('clearcoat',T.Float).Set(.43 if ink else .67)
                surface.CreateInput('clearcoatRoughness',T.Float).Set(.20 if ink else .14)
                if not ink:
                    binder=UsdShade.Shader.Define(st,mat.GetPath().AppendChild('WetBinder'))
                    binder.CreateIdAttr('UsdUVTexture')
                    srcfile=tex.GetInput('file').Get().resolvedPath
                    assert srcfile and Path(srcfile).exists()
                    binder.CreateInput('file',T.Asset).Set(Sdf.AssetPath(os.path.relpath(srcfile,j)))
                    binder.CreateInput('sourceColorSpace',T.Token).Set('raw')
                    binder.CreateInput('st',T.Float2).ConnectToSource(UsdShade.Shader(mat.GetChild('Coordinates')).GetOutput('result'))
                    binder.CreateInput('scale',T.Float4).Set(Gf.Vec4f(.58,.58,.58,1))
                    binder.CreateInput('bias',T.Float4).Set(Gf.Vec4f(.15,.15,.15,0))
                    surface.GetInput('roughness').ConnectToSource(binder.CreateOutput('r',T.Float))
                    extra+=1
                else:surface.GetInput('roughness').Set(.48)
            assert extra>=40,extra
        assert not st.GetCompositionErrors() and L.Save()
        reopened=Usd.Stage.Open(str(file))
        assert reopened and not reopened.GetCompositionErrors()
        for path,old in anchors.items():
            car=reopened.GetPrimAtPath(path)
            assert car.GetVariantSet('tires').GetVariantSelection()=='wet'
            assert UsdGeom.Xformable(car).ComputeLocalToWorldTransform(lo)==old
            for w in ['FL','FR','RL','RR']:
                assert reopened.GetPrimAtPath(path+'/Corners/'+w+'/Upright/Axle/Spin/Tire')
        for path in ['Spray','TrafficSpray']:
            for part in ['Fan','Mist']:
                a=UsdGeom.Mesh.Get(reopened,'/World/'+path+'/'+part).GetPointsAttr()
                assert a.GetNumTimeSamples()==1096 and np.isfinite(np.asarray(a.Get(lo))).all()
        report[name]=dict(source=src,frames=[lo,hi-1],materials=count,crest_binders=extra,tyres='wet',corners=16,identical_root_transforms=True,stage_reopened=True)
        print('WET STAGE',name,report[name],flush=True)
        del st,reopened
    (out/'stage.json').write_text(json.dumps(report,indent=2))
    for f in j.glob('*.usda'):(out/f.name).write_bytes(f.read_bytes())
