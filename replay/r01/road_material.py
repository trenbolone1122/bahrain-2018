"""Isolate the grazing response of the original pit-exit pigment in native OVRTX."""
from pathlib import Path
import os,json
import numpy as np
from pxr import Usd, UsdShade, UsdGeom, Sdf, Vt, Gf

job=Path(os.environ['BH_JOB'])
out=job/'return'
base=job.parent/'ogstraightvalues06'
read=lambda p:json.loads(p.read_text())
assert read(base/'result.json')['ok']
path=read(base/'return/line.json')['materials'][0]
probe=read(base/'return/probe.json')[0]
specs=[]
for label in ('Diffuse','Coating','NoInterface','Geometric'):
    f=job/(label+'.usdc')
    st=Usd.Stage.CreateNew(str(f))
    layer=st.GetRootLayer()
    layer.subLayerPaths=[os.path.relpath(base/probe['path'],job)]
    st.SetDefaultPrim(st.GetPrimAtPath('/World'))
    st.SetTimeCodesPerSecond(50);st.SetFramesPerSecond(50)
    st.SetStartTimeCode(0);st.SetEndTimeCode(1060)
    UsdGeom.SetStageMetersPerUnit(st,1.);UsdGeom.SetStageUpAxis(st,'Z')
    mat=UsdShade.Material.Get(st,path)
    sh=UsdShade.Shader.Get(st,path+'/Surface')
    assert mat and sh and sh.GetInput('diffuseColor').HasConnectedSource()
    mesh=UsdGeom.Mesh.Get(st,read(base/'return/line.json')['meshes'][0]['mesh'])
    assert UsdShade.MaterialBindingAPI(mesh.GetPrim()).ComputeBoundMaterial()[0].GetPath()==mat.GetPath()
    xyz=np.array(mesh.GetPointsAttr().Get())
    ns=np.array(mesh.GetNormalsAttr().Get())
    mask=(xyz[:,0]>540)&(xyz[:,0]<643)&(abs(xyz[:,1]-.449)<.25)
    assert mask.sum()>100
    print('Divider',label,int(mask.sum()),'N',ns[mask].mean(0),'XYZ',xyz[mask].mean(0),flush=True)
    if label in ('Diffuse','Coating'):
        # Use OVRTX's own MDL compiler and native DF. The original clear-paint
        # tint goes through the measured ROADPAINT_ bake in the first UV set.
        orig=UsdGeom.PrimvarsAPI(mesh).GetPrimvar('paintST')
        uv=UsdGeom.PrimvarsAPI(mesh).GetPrimvar('st')
        assert uv.GetInterpolation()==orig.GetInterpolation() and uv.Set(orig.Get())
        coating='df::weighted_layer(weight: 0.04,layer: df::microfacet_ggx_smith_bsdf(roughness_u: 0.4624,roughness_v: 0.4624,tint:color(1.0)),base:substrate)' if label=='Coating' else 'substrate'
        module='''mdl 1.7;
import ::df::*;
import ::tex::*;
import ::state::*;
export material PaintedLine(uniform texture_2d paint = texture_2d()) =
let {
    color pigment=tex::lookup_color(paint, float2(state::texture_coordinate(0).x,state::texture_coordinate(0).y));
    bsdf substrate=df::diffuse_reflection_bsdf(tint:pigment,roughness:0.4);
} in material(surface:material_surface(scattering: '''+coating+'''));
'''
        (job/(label+'.mdl')).write_text(module)
        native=UsdShade.Shader.Define(st,path+'/EnamelMDL')
        assert native.SetSourceAsset(Sdf.AssetPath('./'+label+'.mdl'),'mdl')
        assert native.SetSourceAssetSubIdentifier('PaintedLine','mdl')
        asset=native.CreateInput('paint',Sdf.ValueTypeNames.Asset)
        asset.Set(Sdf.AssetPath('../ogstraightvalues06/Color.png'))
        asset.GetAttr().SetColorSpace('sRGB')
        mat.CreateSurfaceOutput('mdl').ConnectToSource(native.CreateOutput('out',Sdf.ValueTypeNames.Token))
    elif label=='NoInterface':
        sh.CreateInput('ior',Sdf.ValueTypeNames.Float).Set(1.)
        sh.GetInput('normal').DisconnectSource()
        sh.GetInput('normal').Set(Gf.Vec3f(0,0,1))
    else:
        # Diagnostic only: detect ray offsets or overlap with the pavement.
        q=xyz+ns*.012
        mesh.GetPointsAttr().Set(Vt.Vec3fArray.FromNumpy(q.astype('f4')))
        mesh.GetExtentAttr().Set(Vt.Vec3fArray.FromNumpy(np.stack([q.min(0),q.max(0)]).astype('f4')))
    assert not st.GetCompositionErrors() and layer.Save()
    specs.append(dict(probe,method=label,path=f.name))
(out/'probe.json').write_text(json.dumps(specs))
