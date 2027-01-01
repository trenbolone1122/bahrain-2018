"""OVPhysX standalone validation and vehicle capture. See --help for entry points."""
import argparse
from contextlib import ExitStack
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import numpy as np

import runtime
import scene as s


def save_report(out, report):
    txt = json.dumps(report, indent=2, allow_nan=False,
                     default=lambda x: x.tolist() if isinstance(x,np.ndarray) else x.item())
    out.with_suffix(".json").write_text(txt+"\n")
    # The managed launcher commits the full directory but only returns files
    # from BH_OUT. Include small proof layers, numerical results and smoke data.
    if os.environ.get("BH_OUT"):
        dest = Path(os.environ["BH_OUT"])
        if dest.resolve() != out.parent.resolve():
            for ext in (".json",".npz",".log",".usda"):
                f = out.with_suffix(ext)
                if f.is_file() and f.stat().st_size <= 2*1024**2:
                    shutil.copyfile(f,dest/f.name)
    print(txt, flush=True)
    if report.get("status") == "FAIL":
        raise RuntimeError(f"{out.stem} validation failed, see {out.with_suffix('.json')}")


def stock(out):
    import ovphysx
    script = Path(ovphysx.__file__).parent/"samples"/"python_samples"/"vehicle_read_write.py"
    p = subprocess.run([sys.executable, "-u", str(script)], stdout=subprocess.PIPE,
                       stderr=subprocess.STDOUT, text=True)
    out.with_suffix(".log").write_text(p.stdout)
    print(p.stdout, flush=True)
    p.check_returncode()
    checks = {"chassis": "/World/Standard position:" in p.stdout,
              "engine": "/World/Standard engineRotationSpeed:" in p.stdout,
              "wheels": p.stdout.count("Wheel rotationSpeed:") == 4}
    save_report(out, dict(status="PASS" if all(checks.values()) else "FAIL", checks=checks,
                         sample=script.name, simulation="CPU", up="Y", forward="Z"))


def sphere(out, hz, device, report):
    path = out.with_suffix(".usda")
    direct = device == "cuda"
    path.write_text(s.sphere_scene(hz, direct))
    expected = "cuda:0" if direct else "cpu"
    if direct:
        import warp as wp
        gpu = wp.get_device(expected)
        if not gpu.is_cuda:
            raise RuntimeError("Requested CUDA device is unavailable")
        report = dict(report, cuda_ordinal=gpu.ordinal, gpu_name=gpu.name,
                      enableGPUDynamics=True, suppressReadback=True)
    times, positions, velocities = [], [], []
    with runtime.simulation(path, direct_gpu=direct) as px, ExitStack() as stack:
        ball = runtime.Rows(stack, px, "RIGID_BODY", "/World/Ball", ["/World/Ball"], expected)
        for tick in range(1, hz*3+1):
            px.step_sync(1./hz)
            if tick % max(1,hz//30) == 0:
                body = ball.read(("position","linearVelocity"))
                positions.append(body["position"][0])
                velocities.append(body["linearVelocity"][0])
                times.append(tick/hz)
        devices = sorted(ball.devices)
        residence = {k:sorted(v) for k,v in ball.devices_by_column.items()}
        if direct:
            wp.synchronize_device(expected)
    pos, vel = np.array(positions), np.array(velocities)
    np.savez_compressed(out, time=np.array(times), pos=pos, vel=vel)
    error = float(np.max(abs(pos[-15:,2]-.25)))
    terminal = float(np.max(np.linalg.norm(vel[-15:],axis=1)))
    verified = residence == {k:[expected] for k in ("position","linearVelocity")}
    ok = verified and pos[0,2] > 1.9 and error < .01 and terminal < .03
    save_report(out, dict(report, status="PASS" if ok else "FAIL", hz=hz, tensor_devices=devices,
                          simulation_mode="DirectGPU" if direct else "CPU", readback=residence,
                          radius_m=.25, first_z_m=pos[0,2], last_z_m=pos[-1,2],
                          tail_max_vertical_error_m=error, tail_max_speed_mps=terminal))


def rotate(q, x):
    """Rotate vectors by an xyzw quaternion with leading-axis broadcasting."""
    uv = 2*np.cross(q[...,:3], x)
    return x + q[...,3:4]*uv + np.cross(q[...,:3],uv)


class Fleet:
    controls = ("accelerator","brake0","brake1","steer")
    def __init__(self, px, stack, cars, origin=0, raw=False):
        self.px, self.origin, self.cars = px, origin, np.asarray(cars)
        paths = [f"/World/Car{n}" for n in cars]
        subs = [f"{p}/{w}" for p in paths for w in s.WHEELS]
        self.body = runtime.Rows(stack, px, "RIGID_BODY", "/World/Car*", paths)
        self.drive = None if raw else runtime.Rows(stack, px, "VEHICLE", "/World/Car*", paths)
        self.wheel = runtime.Rows(stack, px, "VEHICLE_WHEEL", "/World/Car*/**", subs)
        self.max_error = 0.

    def step(self, inputs, dt, force=None, split=None):
        if self.drive is not None:
            self.drive.write(**inputs)
        else:
            # Raw-wheel torque and steering commands are write-only. Verify the
            # requested values in every mapped f32 row before commit, then use
            # actual angle readback and independently check angular impulse.
            drive = np.zeros((len(self.cars),4))
            drive[:,2:] = inputs["accelerator"][:,None]*s.PEAK*split
            brake = np.repeat(np.stack([inputs["brake0"],inputs["brake1"]],axis=1),2,axis=1)*s.BRAKES
            steer = inputs["steer"][:,None]*s.MAX_STEER*[1.,1.,0.,0.]
            mapped = self.wheel.write(mapped_copy=True,driveTorque=drive,
                                      brakeTorque=brake,steerAngle=steer)
            torque = mapped["driveTorque"].reshape(-1,4)
            braking = mapped["brakeTorque"].reshape(-1,4)
            steering = mapped["steerAngle"].reshape(-1,4)
            if (np.max(abs(torque-drive))>.0005 or np.max(abs(braking-brake))>.0005
                    or np.max(abs(steering-steer))>1.e-6):
                raise RuntimeError("Invalid wheel command mapping")
        if force is not None:
            self.body.write(force=force)
        self.px.step_sync(dt)
        body = self.body.read(("position","orientation","linearVelocity","angularVelocity"))
        raw = self.wheel.read(("position","orientation","rotationAngle","rotationSpeed",
                               "wheelSteerAngle","suspensionJounce","isOnGround","groundPlane",
                               "groundHitPosition","suspensionForce","tireLongitudinalDirection",
                               "tireLongitudinalSlip","tireLateralSlip","tireFriction","tireForce"))
        wh = {k:v.reshape((len(self.cars),4)+v.shape[1:]) for k,v in raw.items()}
        extra = {}
        if self.drive is not None:
            ctrl = self.drive.read(self.controls)
        else:
            if np.max(abs(wh["wheelSteerAngle"]-steer))>1.e-6:
                raise RuntimeError("Actual wheel steering does not match the command")
            ctrl = dict(accelerator=torque.sum(axis=1)/s.PEAK,
                        brake0=braking[:,0]/s.BRAKES[0],brake1=braking[:,2]/s.BRAKES[2],
                        steer=wh["wheelSteerAngle"][:,0]/s.MAX_STEER)
            extra = dict(drive_torque=torque,brake_torque=braking)
        err = max(np.abs(ctrl[k]-inputs[k]).max() for k in self.controls)
        self.max_error = max(self.max_error,float(err))
        if self.max_error > 1.e-5:
            raise RuntimeError(f"Control mismatch: wrote {inputs}, got {ctrl}")
        normal = wh["groundPlane"][...,:3]
        contact = wh["isOnGround"].astype(bool)
        hit = wh["groundHitPosition"].astype(np.float64)
        hit[contact] += self.origin
        q = body["orientation"]
        p = body["position"].astype(np.float64)+self.origin
        asset = p - rotate(q, s.COM)
        return dict(pos=p, quat=q, vel=body["linearVelocity"], angvel=body["angularVelocity"],
                    asset_pos=asset, front_pos=asset+rotate(q,np.array([s.WB,0.,0.])),
                    throttle=ctrl["accelerator"], steer=ctrl["steer"], brake=ctrl["brake0"],
                    brake_rear=ctrl["brake1"], wheel_pos=wh["position"].astype(np.float64)+self.origin,
                    wheel_quat=wh["orientation"], wheel_steer=wh["wheelSteerAngle"],
                    rotation_angle=wh["rotationAngle"], wheel_speed=wh["rotationSpeed"],
                    jounce=wh["suspensionJounce"], compression=wh["suspensionJounce"]-s.STATIC,
                    contact=contact, hit=hit, normal=normal, suspension_force=wh["suspensionForce"],
                    load=np.sum(wh["suspensionForce"]*normal,axis=-1),
                    tire_force=wh["tireForce"], wheel_dir=wh["tireLongitudinalDirection"],
                    slip=wh["tireLongitudinalSlip"], slip_angle=wh["tireLateralSlip"],
                    mu=wh["tireFriction"],**extra)

    def capture(self, records, times):
        data = {k:np.stack([r[k] for r in records]) for k in records[0]}
        if not all(np.isfinite(a).all() for a in data.values()):
            raise RuntimeError("Non-finite PhysX output")
        # Lift each native wheel angle to its nearest expected angular travel;
        # unlike unwrap alone this also works above half a turn per substep.
        a = data["rotation_angle"].astype(np.float64)
        expected = np.diff(times)[:,None,None]*data["wheel_speed"][1:]
        da = np.diff(a,axis=0)
        da += 2*np.pi*np.rint((expected-da)/(2*np.pi))
        spin = np.concatenate([a[:1], a[:1]+np.cumsum(da,axis=0)])
        nc = len(self.cars)
        data.update(time=np.asarray(times), car=self.cars, wheel=np.array(s.WHEELS),
                    radius=np.tile(s.RADIUS,(nc,1)), width=np.tile(s.WIDTH,(nc,1)), spin=spin,
                    wheelbase=np.full(nc,s.WB), body_offset=np.tile(s.COM,(nc,1)))
        return data


def demo(out, hz, report):
    path = out.with_suffix(".usda")
    cars = [44]
    path.write_text(s.vehicles(hz, cars, np.array([[0,0,s.COM[2]]]), [0.0]))
    times = np.arange(1,9*hz+1)/hz
    records = []
    with runtime.simulation(path) as px, ExitStack() as stack:
        fleet = Fleet(px, stack, cars)
        for t in times:
            a = .36 if .3 < t <= 3.3 else 0.
            b = .22 if t > 4.2 else 0.
            steer = .075*np.sin(np.pi*(t-2.)/2.) if 2 < t < 4 else 0.
            ctrl = dict(accelerator=[a], brake0=[b], brake1=[.75*b], steer=[steer])
            records.append(fleet.step(ctrl, 1./hz))
        data = fleet.capture(records,times)
    np.savez_compressed(out, **data)
    pos = data["pos"][:,0]
    speeds = np.linalg.norm(data["vel"][:,0],axis=-1)
    j = data["jounce"][:,0]
    differential = j[:,:2].mean(axis=1)-j[:,2:].mean(axis=1)
    transfer = differential[(times>4.25)&(times<5)].mean()-differential[(times>1)&(times<2)].mean()
    fi = int(np.argmax(data["steer"][:,0]))
    steer = float(data["wheel_steer"][fi,0,0])
    checks = dict(readback=fleet.max_error < 1.e-5, travel=pos[-1,0]-pos[0,0] > 12,
                  accelerate=speeds.max()>5, turn=abs(pos[-1,1]-pos[0,1])>1 and abs(steer)>.01,
                  load_transfer=transfer>.0003, stopped=speeds[-hz:].max()<.15,
                  rolling=np.max(abs(data["wheel_speed"]))>8, contacts=data["contact"].mean()>.97)
    save_report(out, dict(report, status="PASS" if all(checks.values()) else "FAIL", checks=checks,
                          hz=hz, samples=len(times), car=cars, max_input_error=fleet.max_error,
                          peak_speed_mps=speeds.max(), final_speed_mps=speeds[-1],
                          peak_positive_steer_input_rad=steer, brake_pitch_transfer_m=transfer,
                          contact_fraction=data["contact"].mean(), drive_delta_m=pos[-1]-pos[0],
                          min_load_n=data["load"].min(), max_load_n=data["load"].max(),
                          rest_positions_m=data["wheel_pos"][-1], rest_compression_m=data["compression"][-1],
                          rest_jounce_m=data["jounce"][-1], initial_quats=data["wheel_quat"][0],
                          max_wheel_speed_rad_s=data["wheel_speed"].max()))


def main():
    arg = argparse.ArgumentParser(description=__doc__)
    arg.add_argument("mode", choices=("stock","smoke","sphere","demo","race"))
    arg.add_argument("--out", type=Path)
    arg.add_argument("--hz", type=int, default=120, choices=(120,240))
    arg.add_argument("--device", choices=("cpu","cuda"), default="cpu")
    arg.add_argument("--targets", type=Path, default=Path("setup/targets/chassis.csv"))
    arg.add_argument("--road", type=Path, default=Path("setup/targets/road.npz"))
    arg.add_argument("--manifest", type=Path, default=Path("cars/manifest.json"))
    arg.add_argument("--drive", choices=("basic","lsd"), default="lsd", help="race differential")
    arg.add_argument("--grip", type=float, default=2.60)
    arg.add_argument("--downforce", type=float, default=.00355, help="downforce / mass / speed squared")
    arg.add_argument("--drag", type=float, default=.0008, help="drag / mass / speed squared")
    args = arg.parse_args()
    if args.mode != "sphere" and args.device != "cpu":
        arg.error("Only the rigid-sphere check supports DirectGPU. Vehicles need CPU state.")
    stem = {"smoke":"demo","sphere":"sphere_"+args.device}.get(args.mode,args.mode)
    out = args.out or Path(__file__).parent/(stem+".npz")
    out.parent.mkdir(parents=True,exist_ok=True)
    if args.mode in ("smoke","stock"):
        stock(out.with_name("vehicle_sample.npz") if args.mode == "smoke" else out)
        if args.mode == "stock":
            return
    report = runtime.configure(args.device)
    if args.mode == "sphere":
        sphere(out,args.hz,args.device,report)
    elif args.mode in ("smoke","demo"):
        if args.mode == "smoke":
            sphere(out.with_name("sphere_cpu.npz"),args.hz,"cpu",report)
        demo(out,args.hz,report)
    else:
        from race import drive
        drive(args,out,report,Fleet,save_report)


if __name__ == "__main__":
    main()
