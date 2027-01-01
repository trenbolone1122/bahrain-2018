"""S4 only. Restore the fitted kerb and separate the runoff mat from living turf."""
import hashlib,json,os,sys
from pathlib import Path
import numpy as np
from PIL import Image
from scipy import ndimage as nd
from pxr import Gf,Sdf,Usd,UsdGeom,UsdShade,Vt
sys.path.insert(0,str(Path(__file__).resolve().parents[3]))
from replay.r01.kerb import author

T=Sdf.ValueTypeNames
def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def load(p):return json.loads(p.read_text())

def ground_tiles(source,job):
    # Keep the original spatial frequency and individual fibres. Add
    # metre-scale patchiness on the same repeating 8 m world projection.
    rng=np.random.default_rng(3804)
    with Image.open(source) as src:
        assert src.width>=4096 and src.height>=4096,src.size
        g=np.asarray(src.convert('L'),dtype='f4')
    g=(g-g.mean())/max(1.,g.std())
    def field(k):
        x=rng.standard_normal((k,k),dtype='f4')
        return nd.zoom(x,g.shape[0]/k,order=1,mode='grid-wrap',grid_mode=True)
    a=field(7)*.078+.058*field(32)+.081*field(130)
    for name,rgb,macro,fine in [('Turf',(.185,.305,.048),1.0,.166),('Runoff',(.247,.363,.101),.60,.11)]:
        color=np.empty((*g.shape,3),dtype='u1')
        for i,b in enumerate(rgb):
            lin=np.clip(b*(1.+a*macro+(fine+.026*(i!=1))*g),.0032,.92)
            color[:,:,i]=np.rint(255.*(1.055*lin**(1/2.4)-.055)).astype('u1')
        Image.fromarray(color).save(job/(name+'.png'),compress_level=1)
    return list(g.shape)

def matte(surf,r,k):
    for name,value in (('roughness',r),('clearcoat',0.)):
        inp=surf.CreateInput(name,T.Float)
        if inp.HasConnectedSource():inp.DisconnectSource()
        inp.Set(value)
    surf.CreateInput('useSpecularWorkflow',T.Int).Set(1)
    surf.CreateInput('specularColor',T.Color3f).Set(Gf.Vec3f(k))

def build():
    job=Path(os.environ['BH_JOB']);out=job/'return'
    opt=load(job/'options.json')
    master=job.parent/'ogstraightvaluesmaster03/master.usdc'
    base=load(master.parent/'return/master.json')
    assert sha(master)==base['sha256']
    # Re-use the previously validated kerb delta only. No lights, trial
    # track wrapper, camera shifts, wet surface layers or car overrides.
    kerb=job.parent/'roadwear01/kerb'/author.DELTA
    audit=load(job.parent/'roadwear01/return/kerb.json')
    assert kerb.exists() and audit['support_meshes']==21 and audit['mat_faces']==832
    dst=job/'verge.usdc'
    st=Usd.Stage.CreateNew(str(dst));L=st.GetRootLayer()
    L.subLayerPaths=[os.path.relpath(p,job) for p in [kerb,master]]
    st.SetDefaultPrim(st.GetPrimAtPath('/World'))
    UsdGeom.SetStageMetersPerUnit(st,1.);UsdGeom.SetStageUpAxis(st,'Z')
    st.SetTimeCodesPerSecond(50);st.SetFramesPerSecond(50)
    st.SetStartTimeCode(0);st.SetEndTimeCode(1060)
    assert not st.GetCompositionErrors()
    count={};source=None;report={}
    for section in ['Circuit','Pavement']:
        path='/World/Track/'+section
        for mat in st.GetPrimAtPath(path+'/Looks').GetChildren():
            kind=mat.GetCustomDataByKey('bridge:finish')
            surf=UsdShade.Shader(mat.GetChild('Surface'))
            if not surf:continue
            if kind in ('RUNOFF','TURF'):
                alb=UsdShade.Shader(mat.GetChild('Albedo'))
                if not alb:continue
                image=alb.GetInput('file')
                if not source:
                    source=Path(image.Get().resolvedPath)
                    print('Verge asset:',source.name,flush=True)
                    report['resolution']=ground_tiles(source,job)
                old=np.asarray(alb.GetInput('scale').Get()[:3])
                if kind=='RUNOFF':
                    tile='Runoff';factor=float(np.clip(old[1]/.94,.26,1.12))**2
                else:
                    tile='Turf';factor=float(np.clip(old[1]/1.08,.6,1.25))
                factor*=float(opt.get('green',1.))
                image.Set(Sdf.AssetPath('./'+tile+'.png'))
                alb.CreateInput('bias',T.Float4).Set(Gf.Vec4f(0.,0.,0.,0.))
                alb.GetInput('scale').Set(Gf.Vec4f(factor,factor,factor,1.))
                matte(surf,.965 if kind=='TURF' else .917,.002)
                normal=surf.GetInput('normal')
                if kind=='RUNOFF' and normal and normal.HasConnectedSource():normal.DisconnectSource()
            elif kind=='ROADPAINT':
                alt=surf.GetInput('diffuseColor')
                if alt.HasConnectedSource() or alt.Get() is None:continue
                color=np.array(alt.Get())
                if color[0]>.24 and color[1]<.07:
                    color*=np.array([1.48,.47,.67])
                elif color.min()>.48:
                    color=np.minimum(.97,color*1.46)
                else:continue
                matte(surf,.785,.006)
                alt.Set(Gf.Vec3f(*map(float,color)))
            elif kind=='ASPHALT' and mat.GetChild('LockColor'):
                tex=UsdShade.Shader(mat.GetChild('LockColor'))
                sc=tex.GetInput('scale');a=np.asarray(sc.Get()[:3])
                if a.max()>.79:
                    gain=float(opt.get('paving',1.42))*np.clip((a.mean()/.99)**.32,.77,1.1)
                    sc.Set(Gf.Vec4f(*map(float,a*gain),1.))
            else:continue
            count[kind]=count.get(kind,0)+1
    print('Revised material counts',count,flush=True)
    assert count['TURF'] and count['RUNOFF'] and count['ROADPAINT'] and count['ASPHALT']
    patched=0
    for p in st.GetPrimAtPath('/World/Track/Circuit/Geometry').GetChildren():
        if not p.GetName().startswith(author.PREFIX):continue
        q=np.array(UsdGeom.Mesh(p).GetPointsAttr().Get(),dtype='f4')
        uv=np.ascontiguousarray((q[:,:2]+[128,16])/[896,32],dtype='f4')
        var=UsdGeom.PrimvarsAPI(p).CreatePrimvar('lockST',T.TexCoord2fArray,UsdGeom.Tokens.vertex)
        var.Set(Vt.Vec2fArray.FromNumpy(uv));patched+=1
    assert patched==audit['support_meshes'],patched
    assert not L.GetPrimAtPath('/World/Cars') and not L.GetPrimAtPath('/World/ShotCam')
    assert not L.GetPrimAtPath('/World/Track/Floodlights') and L.Save()
    del st,L
    check=Usd.Stage.Open(str(dst))
    assert not check.GetCompositionErrors() and sha(master)==base['sha256']
    assert check.GetPrimAtPath('/World/Track').GetVariantSet('weather').GetVariantSelection()=='dry'
    report.update(counts=count,kerb=audit,kerb_sha256=sha(kerb),base_sha256=sha(master),sha256=sha(dst),
                  tiles={x.name:sha(x) for x in job.glob('*.png')},physics=base['physics'],settings=opt)
    (out/'terrain.json').write_text(json.dumps(report,indent=2))
    (out/'probe.json').write_text(json.dumps([dict(path=dst.name,weather='dry',frames=list(range(720,960)))]))
    print('Reopened S4; 240 eligible frames, support charts',patched,flush=True)

if __name__=='__main__':build()
