"""Bind the original Bahrain camera code to linear renderer output."""
from pathlib import Path
import argparse
import hashlib
import json
import os
import subprocess as sp
import sys
import tempfile
import numpy as np
from PIL import Image

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
sys.path.insert(0,str(ROOT))
from queue_plan import frames_for


def compile_sensor(folder):
    exe=Path(folder)/'sensor'
    # Import just the original camera coordinate math. No device program,
    # acceleration structure, raygen, shader pipeline or OptiX runtime here.
    cu=(ROOT/'apex/optix_device.cu').read_text()
    assert hashlib.sha256(cu.encode()).hexdigest()=='6bad3c09df1cb1b115678144497cdaedfe484ff5293d216bc309df6f71abc5e0'
    first=cu.index('FN F2 f2(')
    lens=cu.index('FN F2 undistort(')
    (Path(folder)/'lens_only.h').write_text(cu[first:cu.index('\n',first)]+'\n'+cu[lens:cu.index('\n}',lens)+2])
    sp.run(['g++','-O3','-std=c++17','-pipe','-pthread','-ffp-contract=off','-I'+str(folder),'-I'+str(ROOT/'apex'),
            HERE/'native_camera.cpp','-o',exe],check=True)
    return exe


def weave(exe,st,job):
    from pxr import Gf,Sdf,Usd,UsdShade,UsdGeom,Vt
    sys.path.insert(0,str(ROOT/'setup/bridge'))
    from bridge import _sampler
    parent='/World/Cars/W09_44/Cockpit/Halo'
    data=np.frombuffer(sp.check_output([exe,'carbon','4096']),np.uint8).reshape(4096,4096,6)
    for key,pix in [('Normal',data[:,:,:3]),('Roughness',data[:,:,3]),
                    ('Diffuse',data[:,:,4]),('Reflectance',data[:,:,5])]:
        Image.fromarray(pix).save(job/('Halo'+key+'.png'),compress_level=2)
    t=Sdf.ValueTypeNames
    root='/World/OnboardLooks/Twill'
    mat=UsdShade.Material.Define(st,root)
    sh=UsdShade.Shader.Define(st,root+'/Surface')
    sh.CreateIdAttr('UsdPreviewSurface')
    sh.CreateInput('metallic',t.Float).Set(0.)
    sh.CreateInput('clearcoat',t.Float).Set(.08)
    sh.CreateInput('clearcoatRoughness',t.Float).Set(.54)
    sh.CreateInput('useSpecularWorkflow',t.Int).Set(1)
    reader=UsdShade.Shader.Define(st,root+'/Coordinates')
    reader.CreateIdAttr('UsdPrimvarReader_float2')
    reader.CreateInput('varname',t.String).Set('st')
    uv=reader.CreateOutput('result',t.Float2)
    def use(name,scale,bias=None):
        return _sampler(st,Sdf.Path(root+'/'+name),uv,'./Halo'+name+'.png',scale,True,bias)
    sh.CreateInput('normal',t.Normal3f).ConnectToSource(use('Normal',(2,2,2,1),(-1,-1,-1,0)))
    use('Roughness',(1,1,1,1))
    sh.CreateInput('roughness',t.Float).ConnectToSource(UsdShade.Shader.Get(st,root+'/Roughness').CreateOutput('r',t.Float))
    sh.CreateInput('specularColor',t.Color3f).ConnectToSource(use('Reflectance',(.05,.05,.05,1)))
    color=[((v/255.+.055)/1.055)**2.4 for v in (22,20,15)]
    sh.CreateInput('diffuseColor',t.Color3f).ConnectToSource(use('Diffuse',(*color,1)))
    mat.CreateSurfaceOutput().ConnectToSource(sh.CreateOutput('surface',t.Token))
    bound=[]
    for p in Usd.PrimRange(st.GetPrimAtPath(parent)):
        if not p.IsA(UsdGeom.Mesh):continue
        api=UsdShade.MaterialBindingAPI(p)
        old=api.ComputeBoundMaterial()[0]
        if not old or old.GetPrim().GetCustomDataByKey('bridge:finish')!='CARBON':continue
        var=UsdGeom.PrimvarsAPI(p).GetPrimvar('st')
        xy=np.asarray(var.Get()).copy()
        extent=np.ptp(xy,axis=0)
        assert np.isfinite(xy).all() and extent.max()>.01 and extent.min()>.003
        var.Set(Vt.Vec2fArray.FromNumpy(np.ascontiguousarray(xy/.128,dtype='f4')))
        api.Bind(mat,UsdShade.Tokens.strongerThanDescendants)
        assert api.ComputeBoundMaterial()[0].GetPath()==mat.GetPath()
        bound.append((str(p.GetPath()),extent.tolist()))
    assert any('/Hoop/' in p for p,_ in bound),bound
    return dict(meshes=bound,roughness_byte_range=[int(data[:,:,3].min()),int(data[:,:,3].max())],
                pitch_mm=2.,texture=4096,shader='sh::prepare CARBON_, directional roughness projected onto hoop')


def optics(exe,base,out,ids,replay=True):
    # All source-frame numbers, not relative preview or full-film indices.
    rows=[]
    for n in ids:
        src=n+1114 if replay else n
        _,width,_,onboard,dt,exposure=frames_for(src,1920,128,replay)
        assert width==1920 and (not replay or (dt==.0095 and onboard and exposure==1.53))
        light=np.load(base/f'{n:06}.npy',allow_pickle=False)
        assert light.shape in ((1080,1920,3),(1512,2688,3)) and light.dtype==np.float32 and np.isfinite(light).all()
        operation='gate' if light.shape[1]==2688 else 'expose'
        raw=sp.check_output([exe,operation,str(src),str(exposure)],input=light.tobytes())
        rgb=np.frombuffer(raw,np.uint8).reshape(1080,1920,3)
        dest=out/f'optics-{n:06}.jpg'
        assert not dest.exists()
        Image.fromarray(rgb).save(dest,quality=98,subsampling=0)
        rows.append(dict(frame=n,source_frame=src,exposure=exposure,shutter=dt,
                         gate=operation,source_size=list(light.shape[1::-1]),
                         high_sky=np.median(rgb[:95,620:1300],axis=(0,1)).tolist(),
                         road_region=np.median(rgb[355:480,580:1120],axis=(0,1)).tolist()))
    names=['bh_optics.h','shading.cuh','bh_response.h','bh_onboard.h','optix_device.cu']
    hashes={n:hashlib.sha256((ROOT/'apex'/n).read_bytes()).hexdigest() for n in names}
    (out/'optics.json').write_text(json.dumps(dict(frames=rows,sha256=hashes),indent=2))


def assemble(exe,job,out,opt):
    from pxr import Usd,UsdLux,UsdGeom,Sdf
    sys.path.insert(0,str(HERE/'track'))
    import surfaces
    base=job.parent/opt['source']
    assert json.loads((base/'result.json').read_text())['ok']
    probe=json.loads((base/'return/probe.json').read_text())
    assert len(probe)==1 and probe[0]['camera']=='/World/Cars/W09_44/ReplayCam'
    dst=job/'onboard.usda'
    assert not dst.exists()
    st=Usd.Stage.CreateNew(str(dst))
    layers=[base/probe[0]['path']]
    if 'instruments' in opt:
        dash=job.parent/opt['instruments']
        assert json.loads((dash/'result.json').read_text())['ok']
        layers.insert(0,dash/'onboard.usdc')
    st.GetRootLayer().subLayerPaths=[os.path.relpath(f,job) for f in layers]
    st.SetDefaultPrim(st.GetPrimAtPath('/World'))
    UsdGeom.SetStageUpAxis(st,'Z')
    UsdGeom.SetStageMetersPerUnit(st,1.)
    st.SetTimeCodesPerSecond(50.);st.SetFramesPerSecond(50.)
    st.SetStartTimeCode(0.);st.SetEndTimeCode(438.)
    # sh::tracePath, evaluated for escaping rays including the lit air
    # column. Never a gradient pasted over the scene. Azimuth-invariant.
    height=2048
    sky=np.frombuffer(sp.check_output([exe,'dome',str(height)]),'<f4').reshape(height,3)
    assert sky.min()>=0. and sky[height//2,1]>.035
    exr=job/'air.exr'
    surfaces.night_sky(exr,w=4096,h=height,radiance=sky)
    dome=UsdLux.DomeLight.Get(st,'/World/Track/Night')
    assert dome and dome.GetTextureFileAttr().Get().resolvedPath
    dome.GetTextureFileAttr().Set(Sdf.AssetPath('./air.exr'))
    if opt.get('weave'):
        (out/'halo.json').write_text(json.dumps(weave(exe,st,job),indent=2))
    assert not st.GetCompositionErrors() and st.GetRootLayer().Save()
    st=Usd.Stage.Open(str(dst))
    assert not st.GetCompositionErrors() and st.GetPrimAtPath('/World/Cars/W09_44/Cockpit/Halo')
    assert st.GetPrimAtPath('/World/Cars/W09_44/OnboardImpacts')
    assert not st.GetPrimAtPath('/World/Incidents/Skids').IsActive()
    assert Path(UsdLux.DomeLight.Get(st,'/World/Track/Night').GetTextureFileAttr().Get().resolvedPath)==exr
    (out/'onboard.csv').write_bytes((base/probe[0]['timeline']).read_bytes())
    probe[0].update(path=dst.name,timeline='return/onboard.csv')
    (out/'probe.json').write_text(json.dumps(probe))
    (out/'sky.json').write_text(json.dumps(dict(zenith=sky[0].tolist(),horizon=sky[height//2].tolist(),
                       air='Apex sh::tracePath; open-air rays only',layers=st.GetRootLayer().subLayerPaths[:])))


if __name__=='__main__':
    job=Path(os.environ['BH_JOB'])
    out=Path(os.environ['BH_OUT'])
    opt=json.loads((job/'options.json').read_text())
    with tempfile.TemporaryDirectory() as tmp:
        exe=compile_sensor(tmp)
        if sys.argv[1]=='assemble':assemble(exe,job,out,opt)
        elif sys.argv[1] in ('expose','trackside'):optics(exe,job/'evidence',out,opt['frames'],sys.argv[1]=='expose')
        else:raise ValueError(sys.argv[1])
