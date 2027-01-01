"""Single driven hinge for the small setup fixture, independent of any car model.

PhysX owns the four wheels and the chassis. A Newton revolute link follows the
right front wheel height using forward kinematics. It exerts no additional
spring or damper forces and must not be used as a production suspension.
"""
import argparse
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation


def solve(source, output, device):
    import newton
    import warp as wp
    wp.init()
    dev = wp.get_device(device)
    if device.startswith('cuda') and not dev.is_cuda:
        raise RuntimeError('Missing CUDA device')
    with np.load(source,allow_pickle=False) as sim:
        clock=sim['time']
        corner=list(sim['wheel'].astype(str)).index('FR')
        chassis=sim['pos'][:,0]
        rotation=Rotation.from_quat(sim['quat'][:,0])
        travel=sim['compression'][:,0,corner]
        hubs=rotation.inv().apply(sim['wheel_pos'][:,0,corner]-chassis)
    if np.ptp(travel)<.001 or np.max(np.abs(np.diff(clock)-1/120))>1e-7:
        raise ValueError('Expected the 120 Hz test cache with varying compression')
    # Body-local fixture: hinge on a short bracket inside the test chassis.
    # The outer end reaches the hub, lowering by 0.09 m at nominal travel.
    radius=.38
    nominal=np.median(hubs[:,2]-travel)
    pivot=np.array([np.median(hubs[:,0]),np.median(hubs[:,1])+np.sqrt(radius**2-.09**2),
                    nominal+.09])
    angles=np.arcsin((.09-travel)/radius)
    b=newton.ModelBuilder(up_axis=newton.Axis.Z,gravity=(0.,0.,0.))
    def xf(p):
        return wp.transform(wp.vec3(*[float(x) for x in p]),wp.quat_identity())
    link=b.add_link(xform=xf(pivot-[0,radius,0]),mass=1.,
                    inertia=wp.mat33(.02,0.,0.,0.,.02,0.,0.,0.,.02),label='bench_FR')
    hinge=b.add_joint_revolute(parent=-1,child=link,axis=wp.vec3(1.,0.,0.),
             parent_xform=xf(pivot),child_xform=xf([0.,radius,0.]),label='compression_FR')
    b.add_articulation([hinge],label='bench_arm')
    model=b.finalize(device=dev)
    state=model.state()
    state.joint_qd.zero_()
    poses=np.empty((len(clock),7))
    # Read the new body transforms from the solver device, not the analytic input.
    for i,theta in enumerate(angles):
        state.joint_q.assign(np.asarray([theta],dtype=np.float32))
        newton.eval_fk(model,state.joint_q,state.joint_qd,state)
        poses[i]=state.body_q.numpy()[link]
    if not np.isfinite(poses).all() or state.body_q.device!=dev:
        raise ValueError('Invalid pose readback')
    tip=poses[:,:3]
    root=tip+Rotation.from_quat(poses[:,3:]).apply([0,radius,0])
    e=dict(max_pivot_error_m=float(np.max(np.linalg.norm(root-pivot,axis=1))),
           max_length_error_m=float(np.max(np.abs(np.linalg.norm(root-tip,axis=1)-radius))),
           max_hub_z_error_m=float(np.abs(tip[:,2]-hubs[:,2]).max()),
           max_hub_lateral_error_m=float(np.abs(tip[:,1]-hubs[:,1]).max()))
    if max(e.values())>.001 or e['max_hub_z_error_m']>2e-6 or e['max_length_error_m']>2e-6:
        raise ValueError(e)
    output.parent.mkdir(parents=True,exist_ok=True)
    np.savez_compressed(output,time=clock,a_world=chassis+rotation.apply(root),
                        b_world=chassis+rotation.apply(tip),angle_rad=angles)
    report=dict(status='PASS',model='Newton eval_fk, one driven revolute joint',
                corner='FR',samples=len(clock),hz=120,device=str(state.body_q.device),
                card=dev.name,travel_m=float(np.ptp(travel)),angle_range_rad=float(np.ptp(angles)),
                nominal_length_m=radius,**e)
    output.with_suffix('.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report),flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--source',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--device',default='cuda:0')
    a=p.parse_args()
    solve(a.source,a.out,a.device)
