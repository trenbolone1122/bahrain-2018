"""Dry 30-second picture edit, with a car-parented camera for the second angle.

There is no raster reference on this worker. The replay re-samples the race
cache itself, including time omitted by the original trackside camera switch.
"""
from pathlib import Path
import os, json, csv, math
import numpy as np
from pxr import Usd, UsdGeom, Gf, Sdf
import compose

COUNT=439
LIVE=1061
FIRST=1114
CAM='/World/Cars/W09_44/ReplayCam'
DT=.0095


def replay_seconds(tc):
    f=np.asarray(tc,dtype=float)+FIRST
    adj=np.zeros_like(f)
    for repeat in (1465.,1478.,1512.,1554.):
        x=np.clip((f-repeat+9.)/18.,0.,1.)
        adj+=x*x*(3.-2.*x)
    return (f-994.-adj)/50.


def frame_plan(dst):
    with open(compose.PROJECT/'setup/targets/cameras.csv') as fp:
        live=list(csv.DictReader(fp))[:LIVE]
    assert len(live)==LIVE and int(live[-1]['frame'])==1060
    rows=[(i,i,r['shot'],i,r['time'],r['shutter']) for i,r in enumerate(live)]
    rows.extend((LIVE+k,FIRST+k,'ONBOARD',k,float(replay_seconds(k)),DT) for k in range(COUNT))
    assert len(rows)==1500 and rows[-1][1]==1552
    with dst.open('w',newline='') as fp:
        w=csv.writer(fp)
        w.writerow(['frame','reference_frame','shot','stage_frame','race_time','shutter'])
        w.writerows(rows)
    return rows


class Camera:
    @staticmethod
    def write(stage,path):
        # bh_onboard.h uses a front-axle origin. All car assets have been
        # translated by the wheelbase exactly once in cars/parts.h.
        eye=Gf.Vec3d(3.725-1.825382,.113484,1.119851)
        pan,tilt,roll=-.028047,-.259092,-.005451
        d=Gf.Vec3d(math.cos(tilt)*math.cos(pan),math.cos(tilt)*math.sin(pan),math.sin(tilt))
        up=Gf.Cross(Gf.Cross(d,Gf.Vec3d(0,0,1)).GetNormalized(),d).GetNormalized()
        up=Gf.Rotation(d,math.degrees(roll)).TransformDir(up)
        mat=Gf.Matrix4d().SetLookAt(eye,eye+d,up).GetInverse()
        c=UsdGeom.Camera.Define(stage,CAM)
        p=c.GetPrim()
        p.AddAppliedSchema('OmniSensorGenericCameraCoreAPI')
        p.CreateAttribute('omni:sensor:frameRate',Sdf.ValueTypeNames.Double2,custom=False).Set(Gf.Vec2d(0,1))
        c.MakeMatrixXform().Set(mat)
        c.CreateHorizontalApertureAttr(.096)
        c.CreateVerticalApertureAttr(.054)
        c.CreateFocalLengthAttr(.027/math.tan(.802913/2))
        c.CreateFStopAttr(0.)
        c.CreateFocusDistanceAttr(1.55)
        c.CreateClippingRangeAttr(Gf.Vec2f(.018,3000.))
        c.CreateShutterOpenAttr(0.)
        c.CreateShutterCloseAttr(0.)
        for key,value in [('exposure',0.),('exposure:fStop',1.),('exposure:iso',100.),
                          ('exposure:responsivity',1.),('exposure:time',1.)]:
            p.CreateAttribute(key,Sdf.ValueTypeNames.Float,custom=False).Set(value)


def build(work, job, out):
    base=work/'jobs/roadwear01'
    assert json.loads((base/'result.json').read_text())['ok']
    paths=compose.Paths(out=job,manifest=work/'model/cars/manifest.json',
        physics=work/'jobs/physfit02/race.npz',links=work/'jobs/linksrace01/race_links.npz',
        cameras=work/'jobs/paritystage01/lenses.csv',track=work/'replay/r01/track/look01/SakhirPilot.usda')
    source=list(compose.load(paths,True))
    clock=source[1]
    clock.frames=COUNT
    clock.end=COUNT-1
    clock.t=replay_seconds(np.arange(COUNT))
    # Keep native solver samples and both shutter edges. The inverse returns
    # monotonically increasing picture ticks even where the original repeats.
    edge=DT*25.
    probe=np.arange(COUNT)[:,None]+np.array([-edge,0.,edge])
    t_src=source[2]['time']
    grid=np.linspace(-edge,clock.end+edge,100001)
    t_grid=replay_seconds(grid)
    assert np.all(np.diff(t_grid)>0.)
    native=t_src[(t_src>t_grid[0])&(t_src<t_grid[-1])]
    points=np.sort(np.r_[probe.ravel(),np.interp(native,t_grid,grid)])
    points=points[np.r_[True,np.diff(points)>1.e-7]]
    source[3]=np.column_stack((points,replay_seconds(points)))
    assert np.min(np.diff(source[3][:,1]))>0
    body=job/'replay-motion.usdc'
    compose.motion_layer(body,paths,source,Camera)
    temp=Usd.Stage.Open(str(body))
    assert temp.RemovePrim('/World/Track')
    temp.GetRootLayer().Save()
    del temp
    stage=Usd.Stage.CreateNew(str(job/'onboard.usda'))
    sl=stage.GetRootLayer()
    sl.subLayerPaths=['./replay-motion.usdc',paths.relative(base/'dry.usda')]
    # Static kit, paint and hand-measured lighting are shared with the live shot.
    sl.subLayerOffsets[1]=Sdf.LayerOffset(-282.,1.)
    compose.metadata(stage,clock)
    stage.SetDefaultPrim(stage.GetPrimAtPath('/World'))
    stage.GetPrimAtPath('/World/ShotCam').SetActive(False)
    compose.composition_ok(stage)
    assert sl.Save()
    del stage,sl
    stage=Usd.Stage.Open(str(job/'onboard.usda'))
    compose.composition_ok(stage)
    assert not stage.GetPrimAtPath('/World/Spray') and not stage.GetPrimAtPath('/World/WaterTracks')
    assert stage.GetPrimAtPath('/World/Track/Climb')
    assert stage.GetPrimAtPath('/World/Cars/W09_44/Cockpit/Halo')
    lens=UsdGeom.Camera.Get(stage,CAM)
    assert lens and lens.GetPrim().GetParent().GetName()=='W09_44'
    def validate():
        expected=compose.resample(source[2],clock.t)['asset_pos']
        worst=0.
        for j,asset in enumerate(compose.IDS):
            p=stage.GetPrimAtPath(compose.car_path(asset))
            assert p.GetVariantSet('tires').GetVariantSelection()=='dry'
            pos=p.GetAttribute('xformOp:translate')
            xyz=np.array([pos.Get(float(i)) for i in range(COUNT)])
            worst=max(worst,float(np.abs(xyz-expected[:,j]).max()))
        assert worst<1.e-5,worst
        return worst
    stats=dict(fps=50,frames=1500,duration=30.,live=LIVE,replay=COUNT,source_intervals=[[0,1060],[1114,1552]],
        replay_keys=len(points),position_error=validate(),camera=CAM,halo=True,
        note='Dry, without transition frames. Linear perspective check; optical distortion pending.')
    (out/'edit.json').write_text(json.dumps(stats,indent=2))
    frame_plan(out/'edit.csv')
    with (out/'onboard.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['frame','shot','time','shutter'])
        w.writerows((n,'ONBOARD',float(t),DT) for n,t in enumerate(clock.t))
    record=[dict(path='onboard.usda',weather='dry',frames=list(range(COUNT)),camera=CAM,timeline='return/onboard.csv')]
    (out/'probe.json').write_text(json.dumps(record))
    print('RACE_ONLY',stats,flush=True)


if __name__=='__main__':
    build(*[Path(os.environ[v]) for v in ('BH_WORK','BH_JOB','BH_OUT')])
