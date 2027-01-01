"""Dry scene jacket, separate from the existing production shots."""
from pathlib import Path
import os,json
import numpy as np
from PIL import Image
from scipy import ndimage
from pxr import Usd,UsdGeom,UsdLux,UsdShade,Sdf,Gf,Vt,UsdUtils
job=Path(os.environ['BH_JOB']);out=job/'return';jobs=job.parent
read=lambda f:json.loads(f.read_text())
cfg=read(job/'options.json');T=Sdf.ValueTypeNames
track='/World/Track/'
def part(src,tag,paths):
    # Isolate individual terrain opinions, not their complete race dependencies.
    original=Sdf.Layer.FindOrOpen(str(jobs/src))
    dest=Sdf.Layer.CreateNew(str(job/(tag+'.usdc')))
    for tail in paths:
        path=track+tail
        if original.GetPrimAtPath(path):
            Sdf.CreatePrimInLayer(dest,Sdf.Path(path).GetParentPath())
            assert Sdf.CopySpec(original,path,dest,path)
    assert dest.rootPrims,src
    UsdUtils.ModifyAssetPaths(dest,lambda x:os.path.relpath(Sdf.ComputeAssetPathRelativeToLayer(original,x),job) if x and not x.startswith('anon:') else x)
    dest.timeCodesPerSecond=50;dest.framesPerSecond=50
    assert dest.Save()
    return job/(tag+'.usdc')
def concrete():
    # Periodic concrete colour, pore relief and roughness, charted in metres.
    rnd=np.random.default_rng(44);size=4096
    def band(x,y):
        f=rnd.standard_normal((y,x),dtype='f4')
        return ndimage.zoom(f,(size/y,size/x),mode='grid-wrap',grid_mode=True,order=1)
    coarse=band(16,14)*.065+band(44,5)*.027+band(180,9)*.023+band(189,173)*.041
    grain=.046*band(722,755)+.052*band(4096,4096)
    pore=np.clip((band(2145,2122)-1.4)*.32,0,.55)
    dye=np.clip(.793+coarse+grain-pore,.21,1.)
    fine=grain-pore
    dx=np.roll(fine,1,1)-np.roll(fine,-1,1)
    dy=np.roll(fine,-1,0)-np.roll(fine,1,0)
    nz=1/np.sqrt(1+dx*dx+dy*dy)
    for name,a in [('Cast',np.repeat(dye[:,:,None],3,axis=2)),('Relief',.5+.5*np.dstack((dx*nz,dy*nz,nz)))]:
        Image.fromarray(np.uint8(np.clip(a*255+.5,0,255))).save(job/(name+'.png'),compress_level=1)
def weather(st):
    tally={};mapping={}
    for zone in ('Pits','Barriers','Environment','Grandstands','Circuit','Pavement','Spectators'):
        root=st.GetPrimAtPath(track+zone)
        mats=[p for p in Usd.PrimRange(root) if p.IsA(UsdShade.Material)]
        for p in mats:
            kind=p.GetCustomDataByKey('bridge:finish')
            surf=UsdShade.Material(p).ComputeSurfaceSource()[0]
            if not surf:continue
            inp=surf.GetInput('diffuseColor')
            if not inp:continue
            if kind in ('TURF','RUNOFF'):
                albedo=UsdShade.Shader(p.GetChild('Albedo'))
                if not albedo:continue
                amp=albedo.GetInput('scale');v=np.array(amp.Get(),float)
                if kind=='TURF':v[:3]*=[1.27,1.36,1.16]
                else:v[:3]*=[.80,.86,.77]
                amp.Set(Gf.Vec4f(*v))
            elif kind=='GLASS' and zone in ('Grandstands','Pits') and not inp.HasConnectedSource() and inp.Get():
                inp.Set(Gf.Vec3f(*(np.array(inp.Get())*[.32,.36,.40])))
            elif kind in ('FABRIC','SKIN') and zone=='Spectators' and not inp.HasConnectedSource() and inp.Get():
                v=np.array(inp.Get(),dtype=float);inp.Set(Gf.Vec3f(*(v*(.89-.23*min(1.,v.mean()))).tolist()))
            elif kind=='CONCRETE' and zone in ('Grandstands','Pits','Environment','Barriers','Circuit') and not inp.HasConnectedSource() and inp.Get():
                path=str(p.GetPath());mapping[path]=zone
                uv=UsdShade.Shader.Define(st,path+'/MasonryChart');uv.CreateIdAttr('UsdPrimvarReader_float2')
                uv.CreateInput('varname',T.Token).Set('masonryUV')
                for label,node,scale,bias in [('Cast',inp,tuple(inp.Get())+(1.,),(0.,)*4),
                    ('Relief',surf.CreateInput('normal',T.Normal3f),(2.,2.,2.,1.),(-1.,-1.,-1.,0.))]:
                    sh=UsdShade.Shader.Define(st,path+'/'+label);sh.CreateIdAttr('UsdUVTexture')
                    sh.CreateInput('file',T.Asset).Set(Sdf.AssetPath('./'+label+'.png'))
                    sh.CreateInput('sourceColorSpace',T.Token).Set('raw')
                    sh.CreateInput('st',T.Float2).ConnectToSource(uv.CreateOutput('result',T.Float2))
                    for k in ['wrapS','wrapT']:sh.CreateInput(k,T.Token).Set('repeat')
                    sh.CreateInput('scale',T.Float4).Set(Gf.Vec4f(*scale))
                    sh.CreateInput('bias',T.Float4).Set(Gf.Vec4f(*bias))
                    node.ConnectToSource(sh.CreateOutput('rgb',T.Float3))
            else:continue
            key=zone+'/'+kind;tally[key]=tally.get(key,0)+1
        if zone=='Spectators':continue
        for p in Usd.PrimRange(root):
            if not p.IsA(UsdGeom.Mesh):continue
            mat=UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()[0]
            if not mat or str(mat.GetPath()) not in mapping:continue
            mesh=UsdGeom.Mesh(p)
            xyz=np.asarray(mesh.GetPointsAttr().Get())
            u=np.column_stack((xyz[:,0]+.71*xyz[:,1],xyz[:,2]+.63*xyz[:,1]-.49*xyz[:,0]))/6.4
            UsdGeom.PrimvarsAPI(p).CreatePrimvar('masonryUV',T.TexCoord2fArray,UsdGeom.Tokens.vertex).Set(Vt.Vec2fArray.FromNumpy(np.ascontiguousarray(u,'f4')))
            tally['wall_meshes']=tally.get('wall_meshes',0)+1
    for p in Usd.PrimRange(st.GetPrimAtPath(track+'StandLamps')):
        if not p.IsA(UsdLux.RectLight):continue
        lamp=UsdLux.RectLight(p);power=lamp.GetIntensityAttr().Get()
        if abs(power-3016)<1:lamp.CreateDiffuseAttr(.48)
        if power>=1500 and lamp.GetColorAttr().Get()[1]<.55:lamp.CreateDiffuseAttr(.69)
    def fill(name,loc,wh,w,targets):
        lamp=UsdLux.RectLight.Define(st,'/World/Bounce/'+name)
        lamp.CreateWidthAttr(wh[0]);lamp.CreateHeightAttr(wh[1])
        lamp.CreateIntensityAttr(w);lamp.CreateSpecularAttr(0.);lamp.CreateNormalizeAttr(False)
        lamp.AddTranslateOp().Set(Gf.Vec3d(*loc))
        p=lamp.GetPrim();p.CreateAttribute('visibleInPrimaryRay',T.Bool,custom=True).Set(False)
        p.CreateAttribute('ghostFactor',T.Float,custom=True).Set(0.)
        link=UsdLux.LightAPI(p).GetLightLinkCollectionAPI()
        link.CreateIncludeRootAttr(False);link.CreateExpansionRuleAttr(Usd.Tokens.expandPrims)
        link.CreateIncludesRel().SetTargets([Sdf.Path(track+z+'/Geometry') for z in targets])
    fill('PitWall',(230.,-9.6,5.8),(438.,4.2),2.85,['Pavement','Pits'])
    fill('Apron',(146.,-22.8,8.),(264.,13.),1.33,['Pits'])
    return tally
def check(path,ride):
    st=Usd.Stage.Open(str(path));assert st and not st.GetCompositionErrors()
    assert st.GetPrimAtPath('/World/Track').GetVariantSet('weather').GetVariantSelection()=='dry'
    assert not st.GetPrimAtPath('/World/Spray') and not st.GetPrimAtPath('/World/WaterTracks')
    cam='/World/Cars/W09_44/ReplayCam' if ride else '/World/ShotCam'
    assert st.GetPrimAtPath(cam).IsActive()
    cp='/World/Cars/W09_44/Cockpit/'
    for k in ['Halo','Steering/GloveL','Steering/GloveR','Helmet/Shell','Helmet/Visor','SleeveL','SleeveR','Steering/Controls','MirrorL','MirrorR','HarnessAndSuit']:
        assert st.GetPrimAtPath(cp+k),k
    if ride:
        assert st.GetPrimAtPath(cp+'Steering').GetAttribute('xformOp:orient').GetNumTimeSamples()==2283
        assert st.GetPrimAtPath(cp+'Steering/GloveL/Geometry/FABRIC_0000').GetAttribute('points').GetNumTimeSamples()>300
        assert any(p.GetAttribute('points').GetNumTimeSamples()>=168 for p in st.GetPrimAtPath(cp+'Steering/Controls/Geometry').GetChildren() if p.IsA(UsdGeom.Mesh))
    cast=UsdGeom.PointInstancer.Get(st,track+'Spectators/Copies')
    assert len(cast.GetPositionsAttr().Get(0))==52167 and cast.GetOrientationsAttr().GetNumTimeSamples()==(111 if ride else 269)
    data={};meshes={};binding={}
    for zone in ('Circuit','Pavement','Climb','Pits','Barriers','Grandstands','Foliage','Environment','Spectators','Signage','Display','Floodlights','StandLamps'):
        root=st.GetPrimAtPath(track+zone);assert root
        count=0
        for p in Usd.PrimRange(root):
            if p.IsA(UsdGeom.Mesh):
                count+=1
                if zone in ('Climb','Circuit','Pavement'):
                    mat=UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()[0]
                    if mat:
                        k=str(mat.GetPath());binding[k]=binding.get(k,0)+1
                continue
            if p.IsA(UsdShade.Shader):
                a=p.GetAttribute('inputs:file')
                if not a or not a.Get():continue
                asset=a.Get().resolvedPath
                assert asset,(p.GetPath(),a.Get())
                if asset.endswith('.png') and asset not in data:
                    with Image.open(asset) as im:data[asset]=list(im.size)
        meshes[zone]=count
    for tile in ['Gravel','GravelN','Binder','BinderN','Runoff','Turf','AsphaltColor','AsphaltNormal','Cast','Relief']:
        assert any(k.endswith('/'+tile+'.png') and min(v)>=4096 for k,v in data.items()),(tile,data)
    assert sum('Gravel' in k for k in binding)>0 and sum('TURF' in k for k in binding)>0
    assert sum(1 for p in st.GetPrimAtPath(track+'Circuit/Geometry').GetChildren() if p.GetName().startswith('ASPHALT_T1Shoulder_'))==21
    print('PASS composition',path.name,len(binding),meshes)
    return dict(assets=data,mesh_groups=meshes,ground_bindings=binding,camera=cam)
def main():
    concrete()
    geo=['Pavement','Circuit']
    base=jobs/'ogstraightvaluesmaster03/master.usdc'
    verge=part('ogstraightvaluesmasterverge01/verge.usdc','green',geo)
    crest=part('ogstraightvaluesmastercrest01/crest.usdc','climb',['Climb'])
    pit=part('ogstraightvalues06/Enamel.usda','lines',['Pavement'])
    tar=part('ogstraightvalues02/values.usdc','binder',geo)
    kerb=jobs/'roadwear01/kerb/KerbEdits.usdc'
    cast=jobs/cfg['cast'];assert read(cast/'result.json')['ok']
    result={}
    for ride in (False,True):
        name='ride' if ride else 'live'
        if name not in cfg['views']:continue
        orig=jobs/'raceonboard01/onboard.usda' if ride else base
        layers=[cast/(name+'Crowd.usdc'),verge,kerb,crest]
        if ride:
            glove=jobs/cfg['hands'];assert read(glove/'result.json')['ok']
            layers=[glove/'fingers.usdc']+layers+[pit,tar]
        # The old verge and climb fill are isolated to their measured receivers.
        for section in ['verge','crest']:
            path=jobs/('ogstraightvaluesmaster'+section+'02')/(section+'.usdc')
            l=Sdf.Layer.FindOrOpen(str(path));d=Sdf.Layer.CreateNew(str(job/(name+section+'.usdc')))
            Sdf.CreatePrimInLayer(d,'/World')
            assert Sdf.CopySpec(l,'/World/Bounce',d,'/World/Bounce') and d.Save()
            layers.append(Path(d.identifier))
        layers.append(orig)
        dst=job/(name+'.usdc');st=Usd.Stage.CreateNew(str(dst));L=st.GetRootLayer()
        L.subLayerPaths=[os.path.relpath(p,job) for p in layers]
        st.SetDefaultPrim(st.GetPrimAtPath('/World'))
        UsdGeom.SetStageUpAxis(st,'Z');UsdGeom.SetStageMetersPerUnit(st,1.)
        st.SetTimeCodesPerSecond(50);st.SetFramesPerSecond(50);st.SetStartTimeCode(0);st.SetEndTimeCode(438 if ride else 1060)
        if ride:
            c=UsdGeom.Camera.Get(st,'/World/Cars/W09_44/ReplayCam')
            c.CreateHorizontalApertureAttr(.1344).Set(.1344);c.CreateVerticalApertureAttr(.0756).Set(.0756)
            st.GetPrimAtPath('/World/Track/Night').GetAttribute('xformOpOrder').Set(Vt.TokenArray())
        print('STAGE',name)
        tally=weather(st);print('CHECK finish',tally)
        assert not st.GetCompositionErrors() and L.Save()
        del st,L
        result[name]=dict(**check(dst,ride),finish=tally)
        (out/(name+'-inspection.json')).write_text(json.dumps(result[name],indent=2))
main()
