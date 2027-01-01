"""Re-integrate existing launches. No change to tyre motion or emitted mass.
Side pan only. Prescribed upwash in the diffuser and rear wing wake, not measured CFD.
"""
import json,os,csv,hashlib,shutil,sys
from pathlib import Path
import numpy as np
import warp as wp
sys.path.insert(0,'/src/setup/warpfx/newwake')
from solve import WakePass,require,FPS
from spray import WarpPass

@wp.func
def air_flow(age:float, lag:float, y:float, z:float, flow:wp.vec4, eddy:wp.vec4):
    speed=flow[0]
    aft=wp.max(0.0,lag-flow[2])
    rear=wp.clamp(.5+.4*(lag-flow[2]),0.,1.)
    intensity=(.54+.46*wp.clamp((speed-14.)/50.,0.,1.))*(1.-.42*eddy[3])
    travel=wp.exp(-.020*wp.max(0.,lag)-.29*age)
    cycle=flow[3]+.21*lag
    side=wp.clamp(4.0*y,-1.,1.)
    # Wheel wash near the ground separates both skirts from the diffuser.
    ground=wp.exp(-3.6*wp.max(z,0.)-.155*wp.max(lag,0.))
    kick=ground*side*(.172+.045*wp.sin(2.3*cycle))
    # Rising outboard flow rolls inwards across the top of each shoulder.
    width=.75+.025*aft
    offset=.70+.012*aft
    height=.66+.023*aft
    dy=wp.abs(y)-offset
    dz=z-height
    q=width/(width*width+dy*dy+dz*dz)
    gyre=.179*rear*intensity
    lift=dy*q*gyre
    cap=wp.clamp((z-.82)*.87,0.,1.)*wp.clamp((aft-2.)*.165,0.,1.)
    cross=(-dz*q*gyre-.073*intensity*cap)*side
    core=wp.exp(-1.5*y*y)
    jet=wp.exp(-.68*dy*dy-.088*z*z)
    sheet=wp.exp(-1.44*wp.abs(y)-.82*z)
    # Correlated perturbations convect down each trail; use the original
    # per-emission eddy seeds for finer-scale breakup.
    curl=wp.sin(eddy[2]+8.1*age)
    arc=wp.sin(cycle+1.9*z+.64*y)
    puff=wp.cos(1.22*cycle-.8*z+1.44*y)
    axial=.088+rear*(.137+.132*core)+.021*arc
    vy=kick+cross+.051*eddy[0]+.023*arc+.018*curl+.008*side*jet
    vz=.012+.015*sheet+rear*intensity*(.066*jet+.012+.006*core)
    vz+=lift+.040*eddy[1]+.027*puff+.012*curl-.044*cap
    vz*=1.-.24*wp.clamp((speed-53.)/29.,0.,1.)
    # Air just aft of the diffuser lifts fine water into the wake. The
    # wheel skirt is still ejected by the original velocity and gravity.
    # Roughly one car width to entrain the shoulder; broadening downstream
    # prevents two disconnected towers from forming behind the rear tyres.
    capture=wp.clamp((lag-flow[2]+.36)/1.85,0.,1.)
    capture=capture*capture*(3.-2.*capture)
    breadth=1.15+.054*aft
    body=wp.exp(-.50*y*y/(breadth*breadth))
    ceiling=.70+.31*aft
    rise=wp.clamp((ceiling+.40-z)/1.12,0.,1.)
    suction=wp.exp(-.073*aft)
    guide=wp.clamp((z-.25)*1.37,0.,1.)*wp.exp(-.098*aft)
    # Use a continuous range of entrainment strengths from the original
    # launch seeds. Two narrow strata would leave a hollow gap under the crest.
    pickup=.5+.5*eddy[1]
    entrain=.052+1.13*pickup+.089*wp.sin(eddy[2]+.56*age)
    axial+=capture*body*(.116+.115*suction)*(.7+.5*pickup)
    vy=vy*(1.-.19*capture)-.05*side*guide+.037*arc*capture
    vz+=capture*body*rise*entrain*(.065+.259*suction+.045*arc+.041*puff)
    vz-=.083*wp.clamp(z-.63*ceiling-.28,0.,1.)
    return wp.vec3(axial,vy,vz)*(speed*travel)

@wp.kernel
def advect(mesh: wp.uint64, dt: float, steps: int, stride: int,
           camera: wp.array(dtype=float), first: wp.array(dtype=int),
           origin: wp.array(dtype=wp.vec3), launch: wp.array(dtype=wp.vec3),
           props: wp.array(dtype=wp.vec4), tangent: wp.array(dtype=wp.vec3),
           normal: wp.array(dtype=wp.vec3), flow: wp.array(dtype=wp.vec4),
           eddy: wp.array(dtype=wp.vec4), count: wp.array(dtype=int),
           impact: wp.array(dtype=float), points: wp.array(dtype=wp.vec3),
           velocities: wp.array(dtype=wp.vec3)):
    i = wp.tid()
    x0 = origin[i]
    x = x0
    v = launch[i]
    p = props[i]
    f = flow[i]
    t = tangent[i]
    n = normal[i]
    left = wp.cross(n, t)
    drag = 0.00045/p[2]
    samples = int(0)
    for step in range(steps):
        age = float(step)*dt
        if age >= p[1]:
            break
        h = wp.min(dt, p[1]-age)
        delta = x-x0
        lag = f[0]*age - wp.dot(delta, t)
        y = f[1] + wp.dot(delta, left)
        z = wp.dot(delta, n)
        wind = air_flow(age, lag, y, z, f, eddy[i])
        gas = t*wind[0] + left*wind[1] + n*wind[2]
        rel = v-gas
        # Quadratic sphere drag in the local moving air, not against the
        # stationary road. Use the physical diameter, never the glint size.
        v_next = gas + (rel + wp.vec3(0.0, 0.0, -9.81*h))/(1.0+h*drag*wp.length(rel))
        dx = v_next*h
        length = wp.max(1.0e-10, wp.length(dx))
        hit = wp.mesh_query_ray(mesh, x, dx/length, length)
        limit = float(1.0)
        if hit.result:
            limit = wp.clamp(hit.t/length, 0.0, 1.0)
            impact[i] = age + h*limit
        sample = camera[first[i]+samples]
        if sample <= p[0] + age + h*limit and samples < stride:
            alpha = wp.clamp((sample-p[0]-age)/h, 0.0, 1.0)
            out = i*stride + samples
            points[out] = x + dx*alpha
            velocities[out] = v + (v_next-v)*alpha
            samples = samples+1
        if hit.result:
            break
        v = v_next
        x = x + dx
    count[i] = samples

def digest(path):
    with path.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def read(p):return json.loads(p.read_text())
class Rerun(WakePass):
    def __init__(self,p,faces):
        WarpPass.__init__(self,'cuda:0',p,faces)
        self.wake=sys.modules[__name__]
        assert self.device.is_cuda and 'RTX PRO 6000' in self.device.name and wp.__version__=='1.19.0'
def pack_side(d, frame, sec, source, wet, packet, release, result, low, high):
    """Transfer only active samples to the cache. No frame-spaced emission."""
    x, v, props, axis, normal, flow, eddy = release
    first, count, impact, p, velocity = result
    n = len(frame)
    order = np.argsort(first, kind="stable").astype(np.int32)
    starts = np.r_[0, np.cumsum(np.bincount(first, minlength=n+1))]
    ends = np.bincount(first+count, minlength=n+1)
    live = starts[1:n+1]-np.cumsum(ends[:n])
    offsets = np.r_[0, np.cumsum(live)]
    require(int(offsets[-1]) == int(count.sum()) and np.all(live[low:high+1] > 0), "Lost motion data")
    total = int(offsets[-1])
    points = np.empty((total, 3), np.float32)
    vel = np.empty_like(points)
    ids = np.empty(total, np.int32)
    age = np.empty(total, np.float32)
    duration = np.where(impact > 0., impact, props[:, 1])
    for i in range(n):
        if live[i]==0:continue
        active = order[starts[max(0, i-p.shape[1]+1)]:starts[i+1]]
        a = active[first[active]+count[active] > i]
        step = i-first[a]
        sl = slice(offsets[i], offsets[i+1])
        points[sl] = p[a, step]
        vel[sl] = velocity[a, step]
        ids[sl] = a
        elapsed = sec[i]-d["time"][0]-props[a, 0].astype(np.float64)
        require(elapsed.min() >= -1.e-5 and np.max(elapsed-duration[a]) < 1.e-5,
                f"Sample outside physical lifetime at frame {i}")
        age[sl] = np.maximum(elapsed, 0.)
    return dict(t=sec, frame=frame, fps=np.int32(FPS), offsets=offsets,
                points=points, velocities=vel, ids=ids, kind=wet[ids], age=age,
                emission_ids=np.arange(len(source), dtype=np.int32),
                source_interval=source//d["width"].size,
                emitter=(source % d["width"].size).astype(np.int16), emission_kind=wet,
                birth_s=props[:, 0].astype(np.float64)+d["time"][0], lifetime_s=props[:, 1],
                diameter_m=props[:, 2], depth_mm=props[:, 3], impact_age_s=impact,
                launch_position=x, launch_velocity=v, axis=axis, normal=normal, flow=flow, eddy=eddy,
                first=first, count=count, packet_l=packet, car=d["car"], wheel=d["wheel"])

def run():
    job=Path(os.environ['BH_JOB']);out=job/'return';jobs=job.parent
    old=jobs/read(job/'options.json')['births']
    assert read(old/'result.json')['ok']
    record=read(old/'return/provenance.json')
    tmp=Path('/tmp')/job.name;tmp.mkdir()
    initial=tmp/'initial.npz'
    shutil.copyfile(old/'fx/droplets.npz',initial)
    assert digest(initial)==record['raw_sha256']
    film=jobs/'filmwake02/fx/displacement.npz'
    assert digest(film)==record['water_sha256']
    with np.load(film,allow_pickle=False) as a:clock=a['time']
    with np.load(initial,allow_pickle=False) as a:
        b={k:a[k] for k in a.files if k not in ('points','velocities','age','ids','kind','offsets')}
    # Keep the original clock including pre-roll. Suppress unrelated births
    # using the immutable lifetime, before computing any trajectories.
    low=850;high=959
    selected=(b['birth_s']<=b['t'][high]+.01)&(b['birth_s']+b['lifetime_s']>=b['t'][low]-.01)
    ids0=np.flatnonzero(selected)
    for k in ('launch_position','launch_velocity','birth_s','packet_l','emission_kind','diameter_m','depth_mm','emitter','source_interval','axis','normal','flow','eddy','lifetime_s','first'):
        b[k]=b[k][selected]
    road=np.load('setup/targets/road.npz',allow_pickle=False)
    device=Rerun(road['points'],road['indices'])
    prop=np.stack([b['birth_s']-clock[0],b['lifetime_s'],b['diameter_m'],b['depth_mm']],axis=1).astype('f4')
    launch=[b[k] for k in ('launch_position','launch_velocity')]+[prop]+[b[k] for k in ('axis','normal','flow','eddy')]
    n=len(prop);seconds=b['t']-clock[0]
    ids=np.linspace(0,n-1,2048,dtype=int)
    probe=[v[ids] for v in launch]
    a=device.integrate(seconds,probe);r=device.integrate(seconds,probe)
    assert all(np.array_equal(v,w) and np.isfinite(v).all() for v,w in zip(a,r))
    assert np.all(a[0]==b['first'][ids]) and a[1].sum()>0
    print('FIRST UNIT PASS',device.info,2048,int(a[1].sum()),flush=True)
    result=device.integrate(seconds,launch)
    assert np.array_equal(result[0],b['first']) and np.all(result[1][ids]==a[1])
    print('INTEGRATED',n,int(result[1].sum()),flush=True)
    wheels=4*len(b['car'])
    inputs=dict(time=clock,car=b['car'],wheel=b['wheel'],width=np.ones(wheels))
    source=b['source_interval']*wheels+b['emitter']
    data=pack_side(inputs,b['frame'],b['t'],source,b['emission_kind'],b['packet_l'],launch,result,low,high)
    for k in ('launch_position','launch_velocity','birth_s','packet_l','emission_kind','diameter_m','depth_mm','emitter','source_interval','axis','normal','flow','eddy','lifetime_s','first'):
        assert np.array_equal(data[k],b[k]),k
    for k in ('points','velocities','age','impact_age_s'):assert np.isfinite(data[k]).all()
    assert (data['count'].sum()==len(data['points']) and (np.diff(data['offsets'])[low:high+1]>0).all())
    assert abs(data['packet_l'].sum(dtype=float)-b['packet_l'].sum(dtype=float))<.00001
    with (out/'advected.csv').open('w') as f:
        w=csv.writer(f);w.writerow(['frame','race_s','live','fan','mist','live_litres','speed_mean_m_s','world_z_max_m','height_p95_m','width_p95_m'])
        for i,t in enumerate(b['t']):
            if not low<=i<=high:continue
            u=slice(data['offsets'][i],data['offsets'][i+1]);ix=data['ids'][u];mask=b['emission_kind'][ix]
            xyz=data['points'][u];vel=data['velocities'][u]
            delta=xyz[::8]-b['launch_position'][ix[::8]]
            up=b['normal'][ix[::8]];side=np.cross(up,b['axis'][ix[::8]])
            elev=np.sum(delta*up,axis=1)
            lateral=np.sum(delta*side,axis=1)+b['flow'][ix[::8],1]
            w.writerow([i,t,len(ix),int((mask==0).sum()),int((mask==1).sum()),b['packet_l'][ix].sum(dtype=float),np.linalg.norm(vel,axis=1).mean(),xyz[:,2].max(),np.percentile(elev,95),np.diff(np.percentile(lateral,[2.5,97.5]))[0]])
    data['birth_source_id']=ids0
    dest=job/'fx';dest.mkdir()
    path=tmp/'droplets.npz';np.savez(path,**data)
    shutil.copyfile(path,dest/path.name)
    sha=digest(path);assert digest(dest/path.name)==sha
    report=dict(side_frames=[low,high],device=device.info,launch_source=old.name,group=record['group'],launch_cache_sha256=record['raw_sha256'],raw_sha256=sha,water_sha256=record['water_sha256'],solver_sha256=digest(Path(__file__)),emissions=n,represented_l=data['packet_l'].sum(dtype=float).item(),sampled_positions=len(data['points']),frames=len(b['t']),hz=240,road_hits=int((data['impact_age_s']>0).sum()),unchanged_birth_data=True,probe_n=2048,repeat_bitwise=True,description='Re-advected original launches in a prescribed rising rear wake for the side pan. Same launch speed, per-packet litres, lifetime, diameter, gravity, drag law and road impacts test. Not measured CFD. CSV height/width are sampled every eighth active packet in its launch coordinates.')
    (out/'provenance.json').write_text(json.dumps(report,indent=2))
    ix=np.linspace(0,n-1,8192,dtype=int)
    np.savez_compressed(out/'parcel_sample.npz',**{k:data[k][ix] for k in ('emission_ids','emitter','packet_l','birth_s','launch_position','launch_velocity','diameter_m','impact_age_s','count','emission_kind')})
    print('VERIFIED',n,len(data['points']),sha,flush=True)
if __name__=='__main__':run()
