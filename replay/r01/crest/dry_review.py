"""Reinstate the T3-4 shoulder geometry on the locked dry stage, not the old lighting.
The gravel is a static material with normal relief, not particle dynamics.
All terrain variation lives in metres. No camera or broadcast image feeds the maps.
"""
from pathlib import Path
import hashlib, json, os, sys
import numpy as np
from scipy import ndimage as nd
from PIL import Image
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade
root=Path(__file__).resolve().parents[3]
sys.path[:0]=[str(root),str(root/'setup/bridge')]
from replay.r01.track import exit_finish as ex
from bridge import _sampler

T=Sdf.ValueTypeNames
N=4096
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()

def maps(job,source):
    rng=np.random.default_rng(33620)
    def save(name,buf):
        assert buf.shape==(N,N,3) and np.isfinite(buf).all()
        Image.fromarray(np.ascontiguousarray(np.rint(buf).clip(0,255),dtype='u1')).save(job/name,compress_level=1)
    def color(name,base,gain):
        lin=np.empty((N,N,3),dtype='f4')
        for i,x in enumerate(base):lin[:,:,i]=np.clip(gain*x,.004,1.)
        encoded=255*(1.055*lin**(1/2.4)-.055)
        save(name,encoded)
    def normals(name,h):
        x=(np.roll(h,1,axis=1)-np.roll(h,-1,axis=1))*.5
        y=(np.roll(h,-1,axis=0)-np.roll(h,1,axis=0))*.5
        div=127.5/np.sqrt(1.+x*x+y*y)
        save(name,127.5+np.dstack((x*div,y*div,div)))
    with Image.open(source) as im:
        assert im.size==(N,N)
        a=np.array(im.convert('L'),dtype='f4')
    a=(a-a.mean())/max(1.,a.std())
    def band(k):
        noise=rng.standard_normal((k,k),dtype=np.float32)
        return nd.zoom(noise,N/k,order=1,mode='grid-wrap',grid_mode=True)
    macro=band(16)*.070+band(49)*.064+band(143)*.053
    color('Binder.png',(.185,.179,.173),np.clip(1.+macro+.134*a,.35,1.9))
    normals('BinderN.png',nd.gaussian_filter(a,.74,mode='wrap')*.27+.047*a)
    # A periodic 5.24 m bed of differently sized chips. Seed fields control
    # chip axes, rounding, colour, relief and pockets of settled fines.
    idx=np.arange(N)
    seeds=rng.random((N,N),dtype=np.float32)<.0055
    dist,nearest=nd.distance_transform_edt(~np.pad(seeds,94,mode='wrap'),return_indices=True)
    iy,ix=[q[94:-94,94:-94]-94 for q in nearest]
    x=(idx[None,:]-ix).astype('f4')
    y=(idx[:,None]-iy).astype('f4')
    del nearest,dist
    ix=ix%N;iy=iy%N
    def centres():return rng.random((N,N),dtype=np.float32)[iy,ix]
    angle=centres()*np.pi
    c,s=np.cos(angle),np.sin(angle)
    u=(x*c+y*s)/(4.+centres()*7.)
    v=(y*c-x*s)/(3.3+centres()*5.)
    del x,y,angle,c,s
    r=np.sqrt(u*u+v*v)+.036*a
    face=np.clip((1.-r)*3.5,0,1)
    h=face*(.65+.72*centres())+.43*np.clip(1.-r,0,1)+.053*a
    normals('GravelN.png',nd.gaussian_filter(h,.63,mode='wrap')*1.35)
    albedo=1+face*(.33*(centres()-.5)+.073)-.10*(1-face)+.061*a+.042*band(54)+.033*band(162)
    color('Gravel.png',(.782,.679,.452),np.clip(albedo,.42,1.36))
    color('Enamel.png',(.962,.963,.976),np.clip(.992+.021*a+.016*macro,.69,1.02))
    print('Baked 4K mineral, asphalt and enamel channels',int(seeds.sum()),flush=True)
    return dict(aggregate_centres=int(seeds.sum()),tile_m=5.24,dimension=N,
                tiles={f.name:sha(f) for f in sorted(job.glob('*.png'))})

def material(st,path,texture,gain,rough,relief):
    mat=UsdShade.Material.Define(st,path)
    sh=UsdShade.Shader.Define(st,path.AppendChild('Surface'))
    sh.CreateIdAttr('UsdPreviewSurface')
    sh.CreateInput('useSpecularWorkflow',T.Int).Set(1)
    sh.CreateInput('specularColor',T.Color3f).Set(Gf.Vec3f(.014 if texture=='Gravel' else .028))
    sh.CreateInput('roughness',T.Float).Set(float(rough))
    sh.CreateInput('metallic',T.Float).Set(0.)
    sh.CreateInput('clearcoat',T.Float).Set(0.)
    uv=UsdShade.Shader.Define(st,path.AppendChild('Coordinates'))
    uv.CreateIdAttr('UsdPrimvarReader_float2')
    uv.CreateInput('varname',T.Token).Set('st2' if texture=='Gravel' else 'st')
    tx=uv.CreateOutput('result',T.Float2)
    rgb=_sampler(st,path.AppendChild('Albedo'),tx,'./'+texture+'.png',(gain,gain,gain,1))
    sh.CreateInput('diffuseColor',T.Color3f).ConnectToSource(rgb)
    name='GravelN' if texture=='Gravel' else 'BinderN'
    bump=_sampler(st,path.AppendChild('Relief'),tx,'./'+name+'.png',
                  (2*relief,2*relief,2.,1.),True,(-relief,-relief,-1.,0.))
    sh.CreateInput('normal',T.Normal3f).ConnectToSource(bump)
    mat.CreateSurfaceOutput().ConnectToSource(sh.CreateOutput('surface',T.Token))
    return path

def surface(st):
    UsdGeom.Scope.Define(st,ex.ROOT)
    UsdGeom.Scope.Define(st,ex.LOOKS)
    paint=[material(st,p,'Enamel',v,.62+.28*(1.-v),.46) for v,p in ex.LINE_TONES]
    gravel=[material(st,Sdf.Path(ex.LOOKS+f'/Gravel_{i:03d}'),'Gravel',i*.01,.942,1.) for i in range(28,113,3)]
    asphalt=[material(st,Sdf.Path(ex.LOOKS+f'/Binder_{i:03d}'),'Binder',i*.01,.806+.084*i*.01,.88)
             for i in range(34,117,2)]
    info=ex.geometry(st,asphalt,gravel,ex.LIMITS,wear=1.)
    assert sum(x['triangles'] for x in info.values())==372400
    return info

def build():
    job=Path(os.environ['BH_JOB']); out=job/'return'
    parent=job.parent/'ogstraightvaluesmaster03'
    master=parent/'master.usdc'
    read=lambda f:json.loads(f.read_text())
    audit=read(parent/'return/master.json')
    assert read(parent/'result.json')['ok'] and sha(master)==audit['sha256']
    table=read(job.parent/'roadwear01/return/climb-climb.json')
    assert table['triangles']==372400 and table['wear']==1. and table['station']==list(ex.LIMITS)
    report=maps(job,job.parent.parent/'replay/r01/track/textures/road.png')
    file=job/'crest.usdc'
    stage=Usd.Stage.CreateNew(str(file))
    layer=stage.GetRootLayer()
    layer.subLayerPaths=['../ogstraightvaluesmaster03/master.usdc']
    stage.SetDefaultPrim(stage.GetPrimAtPath('/World'))
    UsdGeom.SetStageUpAxis(stage,'Z');UsdGeom.SetStageMetersPerUnit(stage,1.)
    stage.SetTimeCodesPerSecond(50);stage.SetFramesPerSecond(50)
    stage.SetStartTimeCode(0);stage.SetEndTimeCode(1060)
    assert not stage.GetPrimAtPath(ex.ROOT)
    assert not stage.GetPrimAtPath('/World/Bounce')
    assert stage.GetPrimAtPath('/World/Track').GetVariantSet('weather').GetVariantSelection()=='dry'
    report['mesh']=surface(stage)
    assert not stage.GetCompositionErrors() and layer.Save()
    assert not layer.GetPrimAtPath('/World/ShotCam') and not layer.GetPrimAtPath('/World/Cars')
    assert not layer.GetPrimAtPath('/World/Track/Floodlights')
    del layer,stage
    st=Usd.Stage.Open(str(file))
    assert not st.GetCompositionErrors() and sha(master)==audit['sha256']
    assert st.GetPrimAtPath(ex.ROOT)
    checked=0
    for p in Usd.PrimRange(st.GetPrimAtPath(ex.ROOT)):
        if not p.IsA(UsdGeom.Mesh):continue
        mesh=UsdGeom.Mesh(p)
        mat=UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()[0]
        assert mat and str(mat.GetPath()).startswith(ex.LOOKS+'/')
        v=np.array(mesh.GetPointsAttr().Get())
        assert np.isfinite(v).all() and v[:,2].min()>0
        for leaf in ('Albedo','Relief'):
            node=mat.GetPrim().GetChild(leaf)
            asset=node.GetAttribute('inputs:file').Get()
            assert Path(asset.resolvedPath).is_file(),asset
        checked+=len(mesh.GetFaceVertexCountsAttr().Get())
    assert checked==372400
    report.update(base_sha256=audit['sha256'],sha256=sha(file),triangles=checked,
                  stations=table['station'],source_frames=[960,1060],new_lights=0,physics=audit['physics'])
    (out/'terrain.json').write_text(json.dumps(report,indent=2))
    (out/'probe.json').write_text(json.dumps([dict(path=file.name,weather='dry',frames=list(range(960,1061)))]))
    print('Reopened terrain on dry master:',checked,'triangles; base digest unchanged',flush=True)

if __name__=='__main__':build()
