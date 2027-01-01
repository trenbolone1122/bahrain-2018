"""Four-car controller for the Bahrain OVPhysX scene.

Only writes after launch: wheel controls and the aerodynamic load.
The reference describes the track of the centre of the front axle, not the
motion of the centre of mass. Positions are never copied into a result cache.
"""
from contextlib import ExitStack
import csv
import hashlib
import json
import os
from pathlib import Path
import numpy as np

import runtime
import scene as s


CARS = np.array([44, 14, 31, 27])
ORIGIN = np.array([710., -10., 3.])
LF, LR = s.WB-s.COM[0], s.COM[0]
IZ = 1340.
MW = (s.WHEEL_MOI / s.RADIUS**2).sum()
REST = s.REST_MASS*s.G
PRE = .6


def dot(a, b):
    return (a*b).sum(axis=-1)


def length(a):
    return np.sqrt(dot(a, a))


def left(f):
    return np.stack((-f[...,1],f[...,0]), axis=-1)


def forward(q):
    x, y, z, w = np.moveaxis(q, -1, 0)
    f = np.stack((1-2*(y*y+z*z), 2*(x*y+z*w)), axis=-1)
    return f / length(f)[..., None]


def manifest_check(path):
    cars = json.loads(path.read_text())
    for name, number in zip(("W09_44","MCL33_14","VJM11_31","RS18_27"), CARS):
        c = cars[name]
        wh = [c["wheels"][w] for w in s.WHEELS]
        if (c["number"] != number or c["meters_per_unit"] != 1
                or tuple(c["wheel_order"]) != s.WHEELS or c["wheelbase_m"] != s.WB
                or not np.allclose(c["body_offset_m"],s.COM,rtol=0,atol=1e-6)
                or not np.allclose([w["center_m"] for w in wh],s.HUB,rtol=0,atol=1e-6)
                or not np.allclose([w["loaded_radius_m"] for w in wh],s.RADIUS,rtol=0,atol=1e-6)
                or not np.allclose([w["tread_width_m"] for w in wh],s.WIDTH,rtol=0,atol=1e-6)):
            raise ValueError("Incompatible physics rig: "+name)
    return cars


class Road:
    def __init__(self, path):
        with np.load(path) as mesh:
            points = mesh["points"].astype(np.float64)
            self.tri = points[mesh["indices"]]
            # Rows of cross-track rays in setup/targets/export.cpp. Kerbs
            # have additional vertices; the station planes use asphalt only.
            k = np.arange(-760,2401)
            keep = ~((((k<1160)|(k>1960))&(k%2!=0)) | ((k>=-388)&(k<=600)&(k%4!=0)))
            self.s = .5*k[keep]
            rows = points[:13*len(self.s)].reshape(-1,13,3)
            self.edge = rows[:,1,:2]
            tangent = -left(rows[:,11,:2]-self.edge)
            self.f = tangent/length(tangent)[:,None]

    def plane(self, xy):
        # Exact initial road height and normal at the body centre. Subsequent
        # queries and contact forces are entirely the vehicle SDK's job.
        A, B, C = self.tri.transpose(1,0,2)
        e, g = B-A, C-A
        n = np.cross(e,g)
        if not (n[:,2]>0).all():
            raise ValueError("Reversed or degenerate road face")
        height, normal = [], []
        for p in xy:
            offset = p-A[:,:2]
            u = -dot(offset,left(g))/n[:,2]
            v = dot(offset,left(e))/n[:,2]
            z = np.where((u>=-1e-7)&(v>=-1e-7)&(u+v<=1.0000001),
                         A[:,2]+u*e[:,2]+v*g[:,2], -np.inf)
            j = int(np.argmax(z))
            if not np.isfinite(z[j]):
                raise ValueError("No initial road support at "+str(p))
            height.append(z[j])
            normal.append(n[j]/length(n[j]))
        return np.array(height), np.array(normal)

    def station(self, p, seed):
        # Project measured XY into the nearest transverse station planes.
        # The target only seeds the bracket, not the resulting station.
        estimate = seed
        for _ in range(5):
            i = np.clip(np.searchsorted(self.s,estimate)-1,0,len(self.s)-2)
            a = dot(p-self.edge[i],self.f[i])
            b = dot(p-self.edge[i+1],self.f[i+1])
            estimate = self.s[i] + np.diff(self.s)[i]*a/np.maximum(a-b,1.e-4)
        return estimate


class Targets:
    def __init__(self, path):
        data = np.loadtxt(path, delimiter=",", skiprows=1).reshape(-1,4,26)
        self.t = data[:,0,1]
        self.hz = round(1/np.median(np.diff(self.t)))
        if (self.hz not in (120,240) or not np.isfinite(data).all()
                or not np.isclose(self.t[0],-4.) or not np.isclose(self.t[-1],18.65)
                or np.max(abs(data[:,:,1]+4.-np.arange(len(data))[:,None]/self.hz))>1.e-8
                or not np.all(data[:,:,2]==CARS)):
            raise ValueError("Unexpected race clock or car order")
        self.p, self.s = data[:,:,3:5], data[:,:,22]
        # Differentiate local cubic fits, not the quantized steering or pedal
        # columns of the source animation. Use a 150 ms window at either rate.
        width = round(.075*self.hz)
        offsets = np.arange(-width,width+1)
        j = np.clip(np.arange(len(data)),width,len(data)-1-width)
        blocks = self.p[j[:,None]+offsets]
        mat = np.vander(offsets/self.hz,4,increasing=True)
        c = np.einsum("kr,trcd->ktcd",np.linalg.pinv(mat),blocks)
        d = (np.arange(len(data))-j)[:,None,None]/self.hz
        self.v = c[1]+d*(2*c[2]+3*d*c[3])
        self.a = 2*c[2]+6*d*c[3]

    def sample(self, times):
        tick = (np.asarray(times)-self.t[0])*self.hz
        j = np.clip(np.floor(tick+1e-7).astype(int),0,len(self.t)-2)
        w = np.clip(tick-j,0,1)[:,None,None]
        v = self.v[j]*(1-w)+self.v[j+1]*w
        a = self.a[j]*(1-w)+self.a[j+1]*w
        p = (self.p[j]*(1-w)+self.p[j+1]*w
             +w*(1-w)*((1-w)*self.v[j]-w*self.v[j+1]+(2*w-1)*(self.p[j+1]-self.p[j])*self.hz)/self.hz)
        # Extrapolate only before the beginning of the unfilmed warm-up.
        dt = np.minimum(tick,0)[:,None,None]/self.hz
        return p+dt*(v+.5*dt*a), v+dt*a, a


def launch(road, p, v, downforce):
    # Wheel spin is read-only. Seed the free chassis once, including the
    # momentum it will give the wheels through tire contact during pre-roll.
    speed = length(v)
    f = v/speed[:,None]
    xy = p - f*(LF + .04*speed*MW/s.MASS)[:,None]
    z,n = road.plane(xy)
    aero_sag = downforce*speed**2*s.MASS/s.STIFFNESS.sum()
    pos = np.column_stack((xy,z+s.COM[2]-aero_sag))
    vel = np.column_stack((v,-dot(v,n[:,:2])/n[:,2]))*(1+MW/s.MASS)
    x = vel / length(vel)[:,None]
    y = np.cross(n,x)
    qw = .5*np.sqrt(1+x[:,0]+y[:,1]+n[:,2])
    quat = np.column_stack((qw,(y[:,2]-n[:,1])/(4*qw),(n[:,0]-x[:,2])/(4*qw),
                           (x[:,1]-y[:,0])/(4*qw)))
    return pos,quat,vel


def aero(v, args):
    drag = -args.drag*length(v)[:,None]*v
    return s.MASS*np.column_stack((drag,-args.downforce*dot(v,v)))


def angle_for_force(r, iz_load, vx, vy, yaw_rate, fy):
    """Approximate inverse of the stock combined-slip front tire response.

    This only chooses a steering input. PhysX uses its own per-substep loads,
    longitudinal slip, velocity and suspension state to compute the forces.
    """
    # See NVIDIA PhysX VhTireFunctions.cpp, computeTireForceMichiganModel.
    tire_load = iz_load[:,:2]*REST[:2]
    limit = np.maximum(r["mu"][:,:2]*tire_load,10.)
    lat = 125000.*(1-np.maximum(1-iz_load[:,:2]/2.4,0)**3)
    slip = r["slip"][:,:2]
    u = vx[:,None]-yaw_rate[:,None]*s.HUB[:2,1]
    beta = np.arctan2(vy[:,None],u)
    ratio = np.hypot(u,vy[:,None])/(np.hypot(u,vy[:,None])+2.)
    centre = np.arctan2(vy,vx)
    lo,hi = centre-.145,centre+.145
    for _ in range(14):
        steer = .5*(lo+hi)
        q = np.tan(steer[:,None]-beta)*ratio
        k = np.hypot(lat*q,128000.*slip)/limit
        nu = np.where(k<=2*np.pi,.5*(1+lat/128000.-(1-lat/128000.)*np.cos(.5*k)),1.)
        force = limit*(1-np.maximum(1-k/3,0)**3)/np.maximum(np.hypot(slip,nu*q),1.e-8)
        lateral = (force*nu*q).sum(axis=1)
        longitudinal = (force*slip).sum(axis=1)
        below = lateral*np.cos(steer)+longitudinal*np.sin(steer)<fy
        lo,hi = np.where(below,steer,lo),np.where(below,hi,steer)
    return np.clip(.5*(lo+hi),-s.MAX_STEER,s.MAX_STEER)


def control(r, dt, p, v, a, air, elapsed, lsd=False):
    f = forward(r["quat"])
    l = left(f)
    vx = dot(r["vel"][:,:2],f)
    vy = dot(r["vel"][:,:2],l)
    wz = r["angvel"][:,2]
    front_velocity = r["vel"][:,:2] + l*(wz*LF)[:,None]
    # The semi-implicit integrator stores the velocity of the just-finished
    # displacement, centred half a time step before the current position.
    demand = a + 110.*(p-r["front_pos"][:,:2]) + 19.*(v-.5*dt*a-front_velocity)
    external = (air[:,:2]+r["suspension_force"][:,:,:2].sum(axis=1))/s.MASS
    ax = dot(demand-external,f)+LF*wz**2
    ay = dot(demand-external,l)
    # Project the desired acceleration at the *front* axle, allowing the
    # rear contact force from the prior step to supply its share of yaw.
    fy_r = dot(r["tire_force"][:,2:,:2].sum(axis=1),l)
    if lsd:
        yaw_moment = -np.sum(dot(r["tire_force"][...,:2],f[:,None,:])*s.HUB[:,1],axis=1)
        ay -= LF*yaw_moment/IZ
    fy_f = (ay - (1/s.MASS-LF*LR/IZ)*fy_r)/(1/s.MASS+LF*LF/IZ)
    iz_load = .2308+(3-.2308)/3*np.clip(r["load"]/REST,0,3)
    u = vx+.5*dt*(dot(demand,f)+wz*(vy+LF*wz))
    w = vy+LF*wz+.5*dt*(dot(demand,l)-wz*vx)
    delta = angle_for_force(r,iz_load,u,w,wz,fy_f)
    wheel_accel = dot(demand,f)+LF*wz**2+wz*vy
    rolling = MW*wheel_accel + (s.WHEEL_DAMP*r["wheel_speed"]/s.RADIUS).sum(axis=1)
    effort = ax*s.MASS+fy_f*np.tan(delta)+rolling
    demand_brake = np.maximum(-effort,0.)
    # A single control acts on both wheels on each axle. Blend measured
    # load bias with the inside-wheel limit while braking into a turn.
    load = iz_load*REST
    pair = load.reshape(-1,2,2)
    available = .65*pair.min(axis=2)+.35*pair.mean(axis=2)
    bias = np.clip(available[:,0]/available.sum(axis=1),.38,.72)
    brake = demand_brake[:,None]*np.stack((bias,1-bias),axis=1)
    brake *= s.RADIUS[::2]/(2*s.BRAKES[::2])
    accel = np.maximum(effort,0.)*s.RADIUS[2]/s.PEAK
    # Use the driver's pedal commands to release an axle during incipient
    # lock or spin. Neither wheel velocities nor tire forces are written.
    slide = r["slip"].reshape(-1,2,2)
    brake *= np.clip(1+(slide.min(axis=2)+.12)*8,0,1)
    if not lsd:
        accel *= np.clip(1-(slide[:,1].max(axis=1)-.115)*9,0,1)
    apply = np.clip((elapsed-.10)/.08,0,1)
    return dict(accelerator=np.clip(accel,0,1)*apply,
                brake0=np.clip(brake[:,0],0,1)*apply,brake1=np.clip(brake[:,1],0,1)*apply,
                steer=delta/s.MAX_STEER*apply)


def differential(command, r):
    """Load-sensitive rear torque split, with a 4.5:1 maximum bias.

    A capped pedal demand enters; two non-negative hub torques leave. Estimate
    combined-slip headroom from the previous measured load and slip angle at
    each wheel. Do not increase the total, or drive either front wheel.
    """
    if r is None:
        return np.full((len(CARS),2),.5)
    iz = .2308+(3-.2308)/3*np.clip(r["load"][:,2:]/REST[2:],0,3)
    limit = np.maximum(r["mu"][:,2:]*iz*REST[2:],1.)
    lat = 151000.*(1-np.maximum(1-iz/2.4,0)**3)
    alpha = np.tan(r["slip_angle"][:,2:])
    slip = .119
    k = np.hypot(lat*alpha,142000.*slip)/limit
    nu = np.where(k<=2*np.pi,.5*(1+lat/142000.-(1-lat/142000.)*np.cos(.5*k)),1.)
    capacity = limit*(1-np.maximum(1-k/3,0)**3)*slip/np.hypot(slip,nu*alpha)
    capacity = (capacity*s.RADIUS[2:] + s.WHEEL_DAMP*r["wheel_speed"][:,2:])
    # Bias is scheduled by the rear normal loads and constrained by available
    # traction. Never transfer torque from the front; only trim the throttle.
    nominal = .5+.92*(limit[:,0]/limit.sum(axis=1)-.5)
    max_torque = np.minimum(capacity.sum(axis=1),5.5*capacity.min(axis=1))
    demand = np.minimum(command["accelerator"]*s.PEAK,max_torque)
    command["accelerator"] = demand/s.PEAK
    allowed = capacity/np.maximum(demand[:,None],1.)
    share = np.clip(nominal,np.maximum(1./5.5,1.-allowed[:,1]),np.minimum(4.5/5.5,allowed[:,0]))
    return np.stack((share,1-share),axis=1)


def simulate(args, Fleet, path, road, targets, hz, t0, t1):
    dt = 1./hz
    count = round(PRE*hz)
    times = t0+np.arange(-count,round((t1-t0)*hz)+1)/hz
    p,v,a = targets.sample(times)
    centres,orientations,initial_velocity = launch(road,p[0],v[0],args.downforce)
    lsd = args.drive == "lsd"
    path.write_text(s.vehicles(hz,CARS,centres,orientations,args.road,ORIGIN,args.grip,raw=lsd))
    print("Starting CPU vehicle solve",hz,"Hz",times[0],"to",times[-1],flush=True)
    with runtime.simulation(path) as px, ExitStack() as stack:
        fleet = Fleet(px,stack,CARS,origin=ORIGIN,raw=lsd)
        fleet.body.write(linearVelocity=initial_velocity)
        records = []
        r = None
        for i in range(len(times)-1):
            if r is None:
                command = {k:np.zeros(len(CARS)) for k in fleet.controls}
                force = aero(initial_velocity[:,:2],args)
            else:
                force = aero(r["vel"][:,:2],args)
                command = control(r,dt,p[i],v[i],a[i],force,i*dt,lsd)
            split = differential(command,r) if lsd else None
            r = fleet.step(command,dt,force,split)
            r["aero_force"] = force
            if i+1>=count:
                records.append(r)
            if (i+1)%(hz*2)==0 or i+1 in (1,count):
                error = length(p[i+1]-r["front_pos"][:,:2])
                print("t",round(times[i+1],4),"speed",length(r["vel"]).round(3),
                      "XY residual",error.round(4),"contacts",int(r["contact"].sum()),
                      "peak slip",round(float(abs(r["slip"]).max()),4),flush=True)
            if i>count and np.min(r["pos"][:,2]) < -5:
                raise RuntimeError(f"Car left road mesh at t={times[i+1]}; check steering and grip")
        return fleet.capture(records,times[count:]), fleet.max_error


def clearance(data, cars):
    # Separating-axis lower bound between full-width swept chassis rectangles
    # at each time sample. Conservative: includes the empty corners of wings.
    f = forward(data["quat"])
    l = left(f)
    a = cars["W09_44"]["overhang_m"]
    half = .5*(s.WB+a["front"]+a["rear"])
    centres = data["asset_pos"][...,:2] + f*(half-a["rear"])
    margin = 1.e6
    for i in range(len(CARS)):
        for j in range(i):
            gap = []
            for axis in (f[:,i],l[:,i],f[:,j],l[:,j]):
                span = lambda k: half*abs(dot(f[:,k],axis))+1.*abs(dot(l[:,k],axis))
                gap.append(abs(dot(centres[:,i]-centres[:,j],axis))-span(i)-span(j))
            best = np.max(gap,axis=0)
            k = int(np.argmin(best))
            if best[k] < margin:
                margin = best[k]
                closest = dict(pair=[int(CARS[i]),int(CARS[j])],time_s=data["time"][k],
                               separation_lower_bound_m=margin)
    return closest


def crossings(data, road, targets, ref_file):
    with ref_file.open(newline="") as f:
        ref = {int(r["car_b"]):float(r["time"]) for r in csv.DictReader(f)
               if r["event"]=="axles_level" and r["car_a"]=="44"}
    t = data["time"]
    seed = np.stack([np.interp(t,targets.t,col) for col in targets.s.T],axis=1)
    station = road.station(data["front_pos"][...,:2],seed)
    events = []
    for j,other in enumerate(CARS[1:],start=1):
        delta = station[:,0]-station[:,j]
        for k in np.where(np.signbit(delta[:-1])!=np.signbit(delta[1:]))[0]:
            tpass = t[k] - delta[k]*(t[k+1]-t[k])/(delta[k+1]-delta[k])
            events.append(dict(other=int(other),forward=bool(delta[k+1]>0),
                               time_s=tpass,target_s=ref[other],error_frames_50hz=(tpass-ref[other])*50))
    return sorted(events,key=lambda x:x["time_s"])


def metrics(data, targets, cars, events, errors, fine, coarse):
    t = data["time"]
    p,v,_ = targets.sample(t)
    visible = t>=-3.36
    xy = length(data["front_pos"][...,:2]-p)
    total = xy[visible]
    f = forward(data["quat"])
    vel = data["vel"][...,:2]+left(f)*(data["angvel"][...,2]*LF)[...,None]
    speed = length(vel)
    miss = abs(length(v)-speed)
    contact = data["contact"]
    slide = abs(data["slip"])
    free = (data["throttle"]<.01)&(data["brake_rear"]<.01)&(data["brake"]<.01)
    pair = clearance(data,cars)
    angles = np.arctan2(f[...,1],f[...,0])
    q = data["quat"]
    roll = np.arctan2(2*(q[...,3]*q[...,0]+q[...,1]*q[...,2]),1-2*(q[...,0]**2+q[...,1]**2))
    pitch = np.arcsin(np.clip(2*(q[...,3]*q[...,1]-q[...,2]*q[...,0]),-1,1))
    diff = data["compression"][...,:2].mean(axis=2)-data["compression"][...,2:].mean(axis=2)
    braking = (t>6.7)&(t<7.35)
    before = (t>5.5)&(t<6.1)
    transfer = diff[braking].mean(axis=0)-diff[before].mean(axis=0)
    def peak(a):
        i,j = np.unravel_index(np.argmax(a*visible[:,None]),a.shape)
        return dict(max=a[i,j],t=t[i],car=int(CARS[j]),p95=np.percentile(a[visible],95))
    # Both runs have independently settled before the braking interval.
    ti = np.rint((fine["time"][::2]-coarse["time"][0])*120).astype(int)
    ok = fine["time"][::2]>=5.95
    delta = lambda key: fine[key][::2][ok]-coarse[key][ti[ok]]
    drift = length(delta("front_pos")[...,:2])
    convergence = dict(clock_s=[5.95,8.8],samples=int(ok.sum()),hz=[120,240],
                       front_xy_max_m=drift.max(),front_xy_p95_m=np.percentile(drift,95),
                       velocity_max_mps=length(delta("vel")).max(),
                       compression_max_mm=1000*abs(delta("compression")).max(),
                       fine_contact_fraction=fine["contact"].mean())
    details = dict(car=CARS,samples=len(t),time_s=[t[0],t[-1]],
                   xy_error_m=peak(xy),xy_rms_m=np.sqrt(np.mean(total**2)),
                   xy_error_by_car_max_m=total.max(axis=0),speed_error_mps=peak(miss),
                   speed_range_mps=[speed.min(),speed.max()],events=events,closest=pair,
                   contact_fraction=contact.mean(),wheel_samples=contact.size,
                   first_shot_wheel_speed_rad_s=data["wheel_speed"][visible][0],
                   peak_slip=peak(np.max(slide,axis=2)),max_slip_angle_rad=abs(data["slip_angle"]).max(),
                   slip_p95=np.percentile(slide,95),free_samples=int(free.sum()*4),
                   free_slip_p95=np.percentile(slide[free],95) if free.any() else None,
                   roll_range_deg=np.degrees([roll.min(),roll.max()]),
                   pitch_range_deg=np.degrees([pitch.min(),pitch.max()]),
                   yaw_range_deg=np.degrees([angles.min(),angles.max()]),
                   brake_transfer_mm=1000*transfer,
                   compression_range_mm=1000*np.array([data["compression"].min(),data["compression"].max()]),
                   wheel_speed_range_rad_s=[data["wheel_speed"].min(),data["wheel_speed"].max()],
                   normal_load_range_n=[data["load"].min(),data["load"].max()],
                   actual_mu_range=[data["mu"].min(),data["mu"].max()],
                   steer_range_rad=[data["wheel_steer"].min(),data["wheel_steer"].max()],
                   control_peaks={k:abs(data[k]).max() for k in ("throttle","brake","brake_rear","steer")},
                   refinement=convergence)
    checks = dict(readback=errors<1.e-5,contacts=contact.mean()>.998,
                  launch=np.min(data["wheel_speed"][visible][0])>130.,
                  pass_order=[e["other"] for e in events if e["forward"]]==[14,31,27] and len(events)==3,
                  pass_timing=all(abs(e["error_frames_50hz"])<1.0 for e in events),
                  separation=pair["separation_lower_bound_m"]>0.,
                  track=total.max()<.30 and np.percentile(total,95)<.08,
                  rolling=np.min(data["wheel_speed"])>10. and slide.max()<.30,
                  braking_transfer=np.min(transfer)>.001,
                  finer_step=drift.max()<.12 and fine["contact"].mean()>.998)
    if "drive_torque" in data:
        # Torque is write-only in raw-wheel mode. Check a different observable:
        # I*delta_omega/dt + drag + signed tire moment against commanded shaft
        # torque. Tire force reports the final vehicle substep, not the mean,
        # so this is an independent consistency check rather than an identity.
        omega = data["wheel_speed"]
        load = dot(data["tire_force"],data["wheel_dir"])*s.RADIUS
        inertia = s.WHEEL_MOI*np.diff(omega,axis=0)/np.diff(t)[:,None,None]
        measured = inertia+.75*load[1:]+.25*load[:-1]+s.WHEEL_DAMP*omega[1:]
        cmd = (data["drive_torque"]-data["brake_torque"])[1:]
        error = abs(cmd-measured)
        details.update(mapped_pedal_and_actual_steer_max_error=errors,
                       torque_proof="mapped f32 writes; tire moment + damping + angular impulse",
                       torque_balance_rms_nm=np.sqrt(np.mean(error**2)),
                       torque_balance_p95_nm=np.percentile(error,95),
                       torque_balance_max_nm=error.max())
        checks["torque_response"] = (np.percentile(error,95)<30 and np.sqrt(np.mean(error**2))<60
                                     and not np.any(data["drive_torque"][...,:2]))
    else:
        details["input_readback_max"] = errors
    return details, checks


def drive(args, out, report, Fleet, save_report):
    cars = manifest_check(args.manifest)
    road = Road(args.road)
    targets = Targets(args.targets)
    reference_error = abs(road.station(targets.p,targets.s)-targets.s).max()
    if reference_error>.01:
        raise ValueError("Target station planes do not match the road")
    data,err = simulate(args,Fleet,out.with_suffix(".usda"),road,targets,args.hz,-4.,18.65)
    np.savez_compressed(out,**data)
    if os.environ.get("BH_OUT"):
        dest = Path(os.environ["BH_OUT"])
        # Exact copies for camera projection QA; not a replacement race cache.
        np.savez_compressed(dest/"projection.npz",**{k:data[k] for k in
                            ("time","car","front_pos","asset_pos","quat")})
        # Small diagnostic trace at 30 Hz; full-rate evidence is in race.npz.
        np.savez_compressed(dest/"driver.npz",**{k:data[k][::args.hz//30] for k in
                            ("time","vel","angvel","wheel_steer","throttle","brake","brake_rear",
                             "slip","slip_angle","load","compression","contact")})
    other = 240 if args.hz==120 else 120
    test,err2 = simulate(args,Fleet,out.with_name(f"braking_{other}.usda"),road,targets,other,5.5,8.8)
    np.savez_compressed(out.with_name(f"braking_{other}.npz"),**test)
    coarse,fine = (data,test) if args.hz==120 else (test,data)
    if args.hz==240:
        mask = (data["time"]>=5.5)&(data["time"]<8.801)
        fine = {k:a[mask] for k,a in data.items() if len(a)==len(mask)}
    events = crossings(data,road,targets,args.targets.with_name("crossings.csv"))
    details,checks = metrics(data,targets,cars,events,max(err,err2),fine,coarse)
    report.update(details)
    report.update(status="PASS" if all(checks.values()) else "FAIL",checks=checks,
                  hz=args.hz,pre_roll_s=PRE,origin_m=ORIGIN,station_reference_max_m=reference_error,
                  kinematic_intervals=[],external_guidance="none; COM aerodynamic forces only",
                  mass_kg=s.MASS,drive=args.drive,grip=args.grip,downforce_per_mass_v2=args.downforce,
                  drag_per_mass_v2=args.drag,cache_bytes=out.stat().st_size,
                  cache_sha256=hashlib.sha256(out.read_bytes()).hexdigest())
    save_report(out,report)
