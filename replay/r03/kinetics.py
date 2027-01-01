import os,json,csv,struct,subprocess as sp,zipfile,sys
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from pxr import Usd,UsdGeom,Sdf,Vt
import cabin
job=Path(os.environ['BH_JOB']);jobs=job.parent;out=job/'return'
opt=json.loads((job/'options.json').read_text())
exe='/tmp/anim'
def compile():
    with zipfile.ZipFile(cabin.BUNDLE) as z:
        assert tuple(z.namelist())==cabin.SRC
        z.extractall('/tmp/base')
    import shutil
    for path in Path('/src/apex').iterdir():
        target=Path('/tmp/base')/path.name
        if target.exists():assert target.read_bytes()==path.read_bytes(),path
        elif path.suffix in ('.h','.cpp'):shutil.copyfile(path,target)
    flags=['g++','-std=c++17','-O2','-pipe','-pthread','-ffp-contract=off','-fdata-sections','-ffunction-sections','-I/tmp/base','-I/src/apex','-I/src/cars','-I/src/setup/bridge']
    def obj(f):
        name='/tmp/'+Path(f).stem+'.o'
        sp.run(flags+['-c',f,'-o',name],check=True)
        return name
    with ThreadPoolExecutor(9) as ex:
        objs=list(ex.map(obj,['replay/r03/motion.cpp','/tmp/base/scene.cpp']+['/tmp/base/bh_'+n+'.cpp' for n in ('motion','people','track','stands','pit','barrier','surface')]))
    sp.run(flags+['-Wl,--gc-sections',*objs,'-o',exe],check=True)
    print('CHECK builders ready',flush=True)
def xyz(a):return Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(a,dtype='f4'))
def layer(name):
    st=Usd.Stage.CreateNew(str(job/(name+'.usdc')))
    st.SetTimeCodesPerSecond(50);st.SetFramesPerSecond(50)
    return st
def crowd():
    src=Usd.Stage.Open(str(jobs/'ogstraightvaluesmaster03/master.usdc'))
    path='/World/Track/Spectators/Copies'
    inst=UsdGeom.PointInstancer.Get(src,path);p0=np.array(inst.GetPositionsAttr().Get())
    ids=np.array(inst.GetProtoIndicesAttr().Get());n=len(ids)
    assert n==52167
    table=np.dtype([('model','<i4'),('m','<f8',(3,4))])
    fn=Path('replay/r01/track/placements.py').read_text()
    ns=dict(np=np);exec(fn[fn.index('def _xyzw'):fn.index('def _usd_matrix')],ns)
    allposes={}
    for name,file in [('live',Path('setup/targets/cameras.csv')),('ride',jobs/'raceonboard01/return/onboard.csv')]:
        rows=list(csv.DictReader(file.open()))[:1061 if name=='live' else 439]
        keys=sorted(set([0,len(rows)-1,*range(0,len(rows),4)]+([304,305,306,307] if name=='live' else [])))
        sec=[8.9]+[float(rows[k]['time']) for k in keys]
        st=layer(name+'Crowd')
        dst=UsdGeom.PointInstancer(st.OverridePrim(path))
        loc=dst.CreatePositionsAttr();rot=dst.CreateOrientationsAttr();prec=dst.CreateOrientationsfAttr()
        moved=np.zeros(n,bool);peak=0.
        with cabin.stream(exe,'crowd',np.asarray(sec,'<f8').tobytes()) as f:
            for k in [-1]+keys:
                assert cabin.count(f)==n
                a=np.frombuffer(f.read(n*table.itemsize),table)
                assert np.array_equal(a['model'],ids),'unexpected fan order'
                p=a['m'][:,:,3];q=ns['_xyzw'](a['m'][:,:,:3])
                if k<0:
                    error=float(abs(p-p0).max());assert error<.0001,error
                    ref=q;continue
                cos=np.sum(q*ref,axis=-1)
                q[cos<0]*=-1
                diff=2*np.arccos(abs(cos).clip(0,1));moved|=diff>.001;peak=max(peak,float(diff.max()))
                loc.Set(xyz(p),k)
                rot.Set(Vt.QuathArray.FromNumpy(np.ascontiguousarray(q,'f2')),k)
                prec.Set(Vt.QuatfArray.FromNumpy(np.ascontiguousarray(q,'f4')),k)
                if not k%200:print('CHECK people',name,k,len(keys))
        assert not moved[0::3].any() and moved[2::3].all()
        assert st.GetRootLayer().Save()
        allposes[name]=dict(people=n//3,transforms=n,keys=len(keys),max_bind_error_m=error,moving_heads=int(moved[2::3].sum()),moving_torsos=int(moved[1::3].sum()),max_angle_rad=peak)
        print('PASS crowd',name,allposes[name])
    (out/'cast.json').write_text(json.dumps(allposes,indent=2))
def glove():
    base=cabin.stage_for(str(jobs/'raceonly01/onboard.usda'))
    meshes,buf,be=cabin.bind(base,exe,1)
    cut=0
    def skip(k):
        num=struct.unpack_from('<I',buf,k)[0];k+=4
        for _ in range(num):
            k+=8+4*struct.unpack_from('<I',buf,k+4)[0]
        return k
    cut=skip(skip(0));mapping=buf[cut:skip(cut)]
    ref=cabin.stage_for(str(jobs/'raceonboard01/onboard.usda'))
    st=layer('fingers')
    root=cabin.CAB+'/Steering'
    orient=ref.GetPrimAtPath(root).GetAttribute('xformOp:orient')
    ticks=[218,233,246,256,268,288]
    readings=list(csv.DictReader((jobs/'ogdash02/return/readings.csv').open()))
    assert [k for k in range(1,len(readings)) if readings[k]['gear']!=readings[k-1]['gear']]==ticks
    keys=sorted(set(t+.25*i for t in ticks for i in range(-12,16)))
    # Inspect authored unit quaternions only. Interpolate the one-axis angle
    # for the two rig evaluations. Do not replace any source steering samples.
    ot=orient.GetTimeSamples()
    raw=np.array([cabin.angle(orient.Get(k)) for k in ot])
    steer=np.interp(keys,ot,np.unwrap(raw))
    assert abs(steer).max()<1.2
    def newmesh(path):
        ov=st.OverridePrim(path)
        return [ov.CreateAttribute(s,Sdf.ValueTypeNames.Normal3fArray if s=='normals' else Sdf.ValueTypeNames.Point3fArray if s=='points' else Sdf.ValueTypeNames.Float3Array,custom=False) for s in ('points','normals','extent')]
    def write(attrs,p,n,t):
        for attr,v in zip(attrs,(p,n,np.array([p.min(0),p.max(0)]))):attr.Set(xyz(v),t)
    changed=[];audit={}
    for mesh,num in meshes[2]:
        orig=UsdGeom.Mesh.Get(ref,mesh.GetPath());attrs=newmesh(mesh.GetPath())
        source=[orig.GetPointsAttr(),orig.GetNormalsAttr(),orig.GetExtentAttr()]
        for a,b in zip(attrs,source):
            for t in b.GetTimeSamples():a.Set(b.Get(t),t)
        changed.append((orig,num,attrs))
    print('CHECK glove copied',len(changed),len(keys))
    with cabin.stream(exe,'shift',cabin.encode(steer)+np.array(keys,'<f8').tobytes()+mapping) as f:
        for t in keys:
            v,d=map(float,cabin.array(f,2));gear=cabin.count(f)
            audit[t]=dict(pull=v,index_tip_mm=1000*d,gear=gear,vertices=0,mesh_peak_mm=0.)
            rest=[cabin.array(f,6*n).reshape(2,n,3) for _,n,_ in changed]
            for (mesh,n,attrs),r in zip(changed,rest):
                posed=cabin.array(f,6*n).reshape(2,n,3)
                delta=posed-r;dist=np.linalg.norm(delta[0],axis=1)
                audit[t]['vertices']+=int((dist>1e-5).sum())
                audit[t]['mesh_peak_mm']=max(audit[t]['mesh_peak_mm'],1000*float(dist.max()))
                p=np.array(mesh.GetPointsAttr().Get(t))+delta[0];normal=np.array(mesh.GetNormalsAttr().Get(t))+delta[1]
                if v>0:normal/=np.maximum(1.e-8,np.linalg.norm(normal,axis=1)[:,None])
                write(attrs,p,normal,t)
    for i,t in enumerate(ticks):
        print('CHECK shift',t,audit[t])
        assert audit[t]['gear']==7-i and audit[t]['pull']>.98 and audit[t]['vertices']>50 and audit[t]['index_tip_mm']>1
        assert not audit[t-3]['pull'] and not audit[t+3.75]['pull']
    with cabin.stream(exe,'paddle') as f:
        nf=cabin.count(f);pivot=cabin.array(f,3);axis=cabin.array(f,3);angle=cabin.array(f,1)[0]
        points=cabin.array(f,nf*9).reshape(-1,3)
    tree=cKDTree(points);matched=0;groups=0;peak=0
    for prim in ref.GetPrimAtPath(root+'/Controls/Geometry').GetChildren():
        if not prim.IsA(UsdGeom.Mesh):continue
        mesh=UsdGeom.Mesh(prim);p=np.array(mesh.GetPointsAttr().Get())
        m=tree.query(p,distance_upper_bound=.000002)[0]<.000002
        if not m.any():continue
        idx=np.array(mesh.GetFaceVertexIndicesAttr().Get()).reshape(-1,3)
        sel=m[idx].all(axis=1)
        if not sel.any():continue
        mask=np.unique(idx[sel]);assert not np.intersect1d(mask,idx[~sel]).size
        matched+=int(sel.sum());groups+=1
        normals=np.array(mesh.GetNormalsAttr().Get());assert normals.shape==p.shape
        assert not mesh.GetPointsAttr().GetNumTimeSamples()
        attrs=newmesh(prim.GetPath())
        for t in keys:
            R=Rotation.from_rotvec(axis*angle*audit[t]['pull'])
            posed=p.copy();norm=normals.copy()
            posed[mask]=pivot+R.apply(p[mask]-pivot);norm[mask]=R.apply(normals[mask])
            peak=max(peak,float(np.max(np.linalg.norm(posed[mask]-p[mask],axis=1))))
            write(attrs,posed,norm,t)
    print('CHECK paddle',matched,nf,groups,peak)
    assert matched==nf and peak>.001 and st.GetRootLayer().Save()
    report=dict(shifts=[dict(stage=t,source=t+1114,output=t+1061,**audit[t]) for t in ticks],bind_mm=be*1000,paddle_faces=nf,paddle_materials=groups,paddle_travel_mm=peak*1000,keys=audit)
    (out/'shifts.json').write_text(json.dumps(report,indent=2))
    print('PASS six pull-release cycles')
compile()
if opt.get('cast'):crowd()
else:glove()
