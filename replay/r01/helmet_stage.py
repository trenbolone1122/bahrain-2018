"""Rebind original shell pigments by verified source-triangle order, not by car paint."""
from pathlib import Path
import os, json, shutil, hashlib
import numpy as np
from pxr import Usd,UsdGeom,UsdShade,Gf,Sdf,Vt

job=Path(os.environ['BH_JOB'])
out=job/'return'
base=job.parent/'ogstraightvalues04'
read=lambda p:json.loads(p.read_text())
assert read(base/'result.json')['ok']
probe=read(base/'return/probe.json')
assert len(probe)==1 and not probe[0].get('camera') and probe[0]['weather']=='dry'
dst=job/'helmets.usdc'
st=Usd.Stage.CreateNew(str(dst))
layer=st.GetRootLayer()
layer.subLayerPaths=[os.path.relpath(base/probe[0]['path'],job)]
st.SetDefaultPrim(st.GetPrimAtPath('/World'))
UsdGeom.SetStageMetersPerUnit(st,1.)
UsdGeom.SetStageUpAxis(st,'Z')
st.SetTimeCodesPerSecond(50);st.SetFramesPerSecond(50)
st.SetStartTimeCode(0);st.SetEndTimeCode(1060)
assert not st.GetCompositionErrors() and not st.GetPrimAtPath('/World/Cars/W09_44/ReplayCam')
cars=read(base/'return/exterior-seat.json')['cars']
assert len(cars)==14
report={}
checks=[]
for root in cars:
    n=int(root.split('_')[-1])
    src=Path('/shells')/f'{n}.bin'
    raw=np.fromfile(src,dtype='<f4').reshape(-1,15)
    assert len(raw)>5000 and np.isfinite(raw).all()
    shell=st.GetPrimAtPath(root+'/Cockpit/Helmet/Shell/Geometry')
    assert shell,root
    candidates=[]
    for prim in shell.GetChildren():
        if not prim.IsA(UsdGeom.Mesh):continue
        api=UsdShade.MaterialBindingAPI(prim)
        mat=api.ComputeBoundMaterial()[0]
        if mat.GetPrim().GetCustomDataByKey('bridge:finish')!='PAINT':continue
        prev=mat.ComputeSurfaceSource()[0].GetInput('diffuseColor').Get()
        assert np.allclose(prev,[.46,.48,.50]),(root,prev)
        candidates.append(prim)
    assert candidates,root
    offset=0
    palette,totals={},{}
    maxdiff=0.
    for prim in sorted(candidates,key=lambda p:int(p.GetName().rsplit('_',1)[1])):
        m=UsdGeom.Mesh(prim)
        idx=np.asarray(m.GetFaceVertexIndicesAttr().Get()).reshape(-1,3)
        xyz=np.asarray(m.GetPointsAttr().Get())[idx].reshape(-1,9)
        block=raw[offset:offset+len(idx)]
        print('Verify',n,prim.GetName(),len(raw),offset,len(idx),flush=True)
        assert len(block)==len(idx)
        diff=float(np.max(abs(xyz-block[:,:9])))
        assert diff<.00001,(n,diff,xyz[0],block[0,:9])
        maxdiff=max(maxdiff,diff)
        offset+=len(idx)
        colors,labels,counts=np.unique(block[:,9:],axis=0,return_inverse=True,return_counts=True)
        labels=labels.reshape(-1)
        api=UsdShade.MaterialBindingAPI(prim)
        assert not api.GetMaterialBindSubsets()
        for i,color in enumerate(colors):
            key=tuple(map(float,color))
            if key not in palette:
                path=root+'/Looks/SourceHelmet_%02d'%len(palette)
                assert not st.GetPrimAtPath(path)
                mat=UsdShade.Material.Define(st,path)
                mat.GetPrim().SetCustomDataByKey('bridge:finish','PAINT')
                shader=UsdShade.Shader.Define(st,path+'/Surface')
                shader.CreateIdAttr('UsdPreviewSurface')
                shader.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*key[:3]))
                for prop,val in zip(('roughness','metallic','clearcoat','clearcoatRoughness'),(*key[3:],.03)):
                    shader.CreateInput(prop,Sdf.ValueTypeNames.Float).Set(val)
                mat.CreateSurfaceOutput().ConnectToSource(shader.CreateOutput('surface',Sdf.ValueTypeNames.Token))
                palette[key]=mat
                totals[key]=0
            mat=palette[key]
            totals[key]+=int(counts[i])
            if i==np.argmax(counts):
                assert api.Bind(mat)
            faces=Vt.IntArray.FromNumpy(np.flatnonzero(labels==i).astype('i4'))
            sub=api.CreateMaterialBindSubset('Original_%02d'%i,faces)
            assert UsdShade.MaterialBindingAPI.Apply(sub.GetPrim()).Bind(mat)
            checks.append((sub.GetPath(),mat.GetPath(),int(counts[i])))
        api.SetMaterialBindSubsetsFamilyType(UsdGeom.Tokens.partition)
        valid,msg=UsdGeom.Subset.ValidateFamily(m,UsdGeom.Tokens.face,UsdShade.Tokens.materialBind)
        assert valid,msg
    assert offset==len(raw) and len(totals)>=2,(n,offset,len(raw),totals)
    report[n]=dict(faces=offset,binding_error_m=maxdiff,triangle_sha256=hashlib.sha256(src.read_bytes()).hexdigest(),
                   materials=[dict(parameters=k,faces=v) for k,v in totals.items()])
    print('Original paint',n,offset,len(totals),maxdiff,flush=True)
assert layer.Save()
verify=Usd.Stage.Open(str(dst))
assert not verify.GetCompositionErrors()
for path,mat,num in checks:
    p=verify.GetPrimAtPath(path)
    assert UsdShade.MaterialBindingAPI(p).ComputeBoundMaterial()[0].GetPath()==mat
    assert len(UsdGeom.Subset(p).GetIndicesAttr().Get())==num
for key in ('inputs','paving','conversion','exterior-seat'):
    shutil.copyfile(base/'return'/(key+'.json'),out/(key+'.json'))
probe[0]['path']=dst.name
(out/'probe.json').write_text(json.dumps(probe))
(out/'helmets.json').write_text(json.dumps(report,indent=2))
print('All source shell triangles bound',sum(v['faces'] for v in report.values()),flush=True)
