"""Reconstruct shutter-integrated titanium impacts on the dry onboard shot.

All geometry is in the moving car frame. Nothing is drawn on a finished
image. The original camera, gloved hands and nearby mirror can occlude it.
"""
import csv
import io
import json
import os
from pathlib import Path
import subprocess as sp
import tempfile
import numpy as np
from pxr import Usd,UsdGeom,UsdShade,Gf,Vt,Sdf
from author import HERE,ROOT,rails,as_vecs

CAR='/World/Cars/W09_44'
JET=CAR+'/OnboardImpacts'
TRI=np.dtype([('band','<i4'),('xyz','<f4',(3,3))])


def generate(stage,physics,times,frames,shutters=None,*,contact_table=None):
    data,_=rails(physics)
    pkt=io.BytesIO()
    pkt.write(np.array([len(data),len(frames)],'<i8').tobytes())
    pkt.write(data.tobytes())
    car=stage.GetPrimAtPath(CAR)
    centre=Gf.Matrix4d(1.).SetTranslate(Gf.Vec3d(3.725,0.,0.))
    for n in frames:
        pkt.write(np.asarray([n,times[n]],'<f8').tobytes())
        if shutters is not None:
            pkt.write(np.asarray([shutters[n]],'<f8').tobytes())
            continue
        for edge in [-.2375,.2375]:
            mat=centre*UsdGeom.XformCache(float(n+edge)).GetLocalToWorldTransform(car)
            x=np.asarray(mat).T[:3]
            assert abs(np.linalg.det(x[:,:3])-1.)<1.e-5
            pkt.write(np.ascontiguousarray(x,dtype='<f8').tobytes())
    with tempfile.TemporaryDirectory(prefix='onboard-chips-') as tmp:
        exe=Path(tmp)/'exposure'
        inc=[]
        if contact_table is not None:
            # Author an extra contact layer. Compile the locked implementation,
            # substituting its input table only, never altering the source tree.
            import hashlib
            assert shutters is not None
            src=(ROOT/'apex/bh_sparks.cpp').read_bytes()
            assert hashlib.sha256(src).hexdigest()=='f82c1211510db7341a8f963e9c05f39c1f15434b73ad6b4d77485f75f99cfb0a'
            start=src.index(b'const Burst BURSTS[] = {')+len(b'const Burst BURSTS[] = {')
            end=src.index(b'\n};',start)
            # Zero-length entries occupy unused seed slots, so no added
            # particle reuses an original contact's random sequence.
            rows=['{20,225,225,0,0,0,0},']*128
            for row in contact_table:
                assert len(row)==10 and row[0] in (10,27) and 380<row[1]<row[2]<414
                assert np.isfinite(row).all()
                rows.append('{%d,'%row[0]+','.join(str(float(x))+'f' for x in row[1:])+'},')
            (Path(tmp)/'bh_sparks.cpp').write_bytes(src[:start]+'\n'.join(rows).encode()+src[end:])
            inc=['-I'+tmp]
        sp.run(['g++','-pipe','-std=c++17','-O2','-pthread','-ffp-contract=off',
               '-ffunction-sections','-fdata-sections','-Wl,--gc-sections',*inc,'-I'+str(ROOT/'apex'),
               HERE/'onboard.cpp', ROOT/'apex/bh_motion.cpp', ROOT/'apex/scene.cpp','-o',exe],check=True)
        with tempfile.TemporaryFile() as stream:
            stream.write(pkt.getvalue());stream.seek(0)
            with sp.Popen([exe]+(['--trackside'] if shutters is not None else []),stdin=stream,stdout=sp.PIPE) as proc:
                for n in frames:
                    count,nt=map(int,np.frombuffer(proc.stdout.read(8),'<i4'))
                    assert count in (0,18) and 0<=nt<3000000
                    light=np.frombuffer(proc.stdout.read(count*12),'<f4').reshape(-1,3)
                    tris=np.frombuffer(proc.stdout.read(nt*40),TRI)
                    assert len(tris)==nt and np.isfinite(tris['xyz']).all()
                    if nt:assert 0<=tris['band'].min() and tris['band'].max()<count
                    yield n,light,tris
                assert proc.stdout.read(1)==b'' and proc.wait()==0


def glow(stage,idx,rgb,gain,parent=JET):
    path=parent+'/Looks/Hot%02d'%idx
    mat=UsdShade.Material.Define(stage,path)
    sh=UsdShade.Shader.Define(stage,path+'/Surface')
    sh.CreateIdAttr('UsdPreviewSurface')
    sh.CreateInput('diffuseColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(.012))
    sh.CreateInput('roughness',Sdf.ValueTypeNames.Float).Set(.86)
    sh.CreateInput('emissiveColor',Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*map(float,rgb*gain)))
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(),'surface')
    return mat


def block(stage,group,rows,inks,parent=JET):
    # Constant topology in short runs. Empty slots collapse on the actual
    # rigid parent. No linear interpolation across adjacent exposures.
    for band,mat in enumerate(inks):
        active=[(n,xyz['xyz'][xyz['band']==band]) for n,xyz in rows]
        size=max(len(a) for _,a in active)
        if not size:continue
        obj=UsdGeom.Mesh.Define(stage,parent+f'/Run{group:02d}/Intensity{band:02d}')
        obj.CreateSubdivisionSchemeAttr('none')
        # The old OptiX integrator emitted from both sides. Apex builds its
        # closed tube rings with inward-facing normals. OVRTX distinguishes
        # the emitting side, so reverse winding, never the trajectory.
        obj.CreateDoubleSidedAttr(False)
        obj.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(size,3,'i4')))
        indices=np.arange(size*3,dtype='i4').reshape(-1,3)[:,[0,2,1]].ravel()
        obj.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(indices))
        UsdShade.MaterialBindingAPI.Apply(obj.GetPrim()).Bind(mat)
        vis=obj.CreateVisibilityAttr()
        vis.Set('invisible',-1.)
        pts=obj.CreatePointsAttr()
        bounds=obj.CreateExtentAttr()
        for n,a in active:
            if not len(a):continue
            pos=np.zeros((size*3,3),'f4')
            pos[:len(a)*3]=a.reshape(-1,3)
            vec=as_vecs(pos)
            extent=as_vecs(np.array([pos.min(0),pos.max(0)]))
            vis.Set('inherited',float(n)-.499)
            vis.Set('invisible',float(n)+.499)
            for tc in (n-.25,n+.25):
                pts.Set(vec,float(tc));bounds.Set(extent,float(tc))


def build(base,job,physical,frames,gain):
    out=job/'return'
    assert json.loads((base/'result.json').read_text())['ok']
    probe=json.loads((base/'return/probe.json').read_text())
    assert len(probe)==1 and probe[0]['camera']==CAR+'/ReplayCam'
    assert set(frames)<=set(probe[0]['frames']) and frames==sorted(set(frames))
    timeline=base/probe[0]['timeline']
    with timeline.open() as stream:
        times=[float(r['time']) for r in csv.DictReader(stream)]
    assert len(times)==439 and abs(times[90]-4.2)<1.e-8
    dst=job/'onboard.usdc'
    assert not dst.exists() and 0.<gain<=.1
    stage=Usd.Stage.CreateNew(str(dst))
    stage.GetRootLayer().subLayerPaths=[os.path.relpath(base/probe[0]['path'],job)]
    stage.SetDefaultPrim(stage.GetPrimAtPath('/World'))
    stage.SetTimeCodesPerSecond(50.);stage.SetFramesPerSecond(50.)
    stage.SetStartTimeCode(0.);stage.SetEndTimeCode(438.)
    UsdGeom.SetStageUpAxis(stage,'Z');UsdGeom.SetStageMetersPerUnit(stage,1.)
    assert stage.GetPrimAtPath(CAR+'/Cockpit/Halo')
    for branch in ('Skids','Traffic'):
        p=stage.GetPrimAtPath('/World/Incidents/'+branch)
        assert p
        p.SetActive(False)
    frame=UsdGeom.Xform.Define(stage,JET)
    frame.AddTranslateOp().Set(Gf.Vec3d(3.725,0.,0.))
    UsdGeom.Scope.Define(stage,JET+'/Looks')
    summary={}; rows=[]; inks=[]; group=-1
    for n,light,tris in generate(stage,physical,times,frames):
        if n//16!=group:
            if rows and inks:block(stage,group,rows,inks)
            group=n//16; rows=[]
        if len(light) and not inks:inks=[glow(stage,i,rgb,gain) for i,rgb in enumerate(light)]
        rows.append((n,tris))
        summary[str(n)]={'source':1114+n,'triangles':len(tris),'time':times[n]}
    if rows and inks:block(stage,group,rows,inks)
    assert len(inks)==18 and not stage.GetCompositionErrors()
    assert stage.GetRootLayer().Save()
    reopened=Usd.Stage.Open(str(dst))
    assert not reopened.GetCompositionErrors() and reopened.GetPrimAtPath(JET)
    assert not reopened.GetPrimAtPath('/World/Incidents/Skids').IsActive()
    assert reopened.GetPrimAtPath(CAR+'/ReplayCam')
    assert not reopened.GetPrimAtPath('/World/Spray')
    for n in (90,91,94,105,106):
        if n in frames:assert summary[str(n)]['triangles']>0
    probe[0].update(path=dst.name,frames=frames,timeline='return/onboard.csv')
    (out/'onboard.csv').write_bytes(timeline.read_bytes())
    (out/'probe.json').write_text(json.dumps(probe))
    info=dict(frames=summary,gain=gain,bytes=dst.stat().st_size,source=base.name,
              note='Authored impact times and trajectories under fitted car motion. No telemetry or source plates.')
    (out/'chips.json').write_text(json.dumps(info,indent=2))
    print('Onboard chip pass',info,flush=True)


if __name__=='__main__':
    job=Path(os.environ['BH_JOB'])
    opts=json.loads((job/'options.json').read_text())
    build(job.parent/opts['source'],job,job.parent/'physfit02/race.npz',opts['frames'],opts['gain'])
