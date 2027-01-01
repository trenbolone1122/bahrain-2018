"""Prepare the 16 measured and 40 kinematic hub rails in standalone USD."""
import argparse
import numpy as np
from common import CAR, CORNER, HZ, FIELD, RACE, check, unit, sha, Path
from replay.r01.traffic.source import FIELD as TNUM, samples


def support(directory, tilt):
    # Same rotating envelope as traffic/author.py, evaluated on the original
    # 120 Hz clock, not interpolated over the broadcast cut.
    from pxr import Usd, UsdGeom
    from scipy.spatial import ConvexHull
    out=np.zeros_like(tilt)
    for weather in ("dry","wet"):
        s=Usd.Stage.Open(str(directory/(weather+".usdc")))
        for k,c in enumerate(CORNER):
            tire=s.GetPrimAtPath("/Tires/"+c)
            x,y,z=np.concatenate([np.asarray(UsdGeom.Mesh(p).GetPointsAttr().Get())
                                  for p in Usd.PrimRange(tire) if p.IsA(UsdGeom.Mesh)]).astype(float).T
            cloud=np.column_stack((np.hypot(x,z),y))
            shape=cloud[ConvexHull(cloud).vertices]
            a=tilt[:,k]
            h=np.column_stack([np.sqrt(1.-a*a),-a]) @ shape.T
            out[:,k]=np.maximum(out[:,k],h.max(axis=1))
    return out


def traffic(d,profiles):
    R,p=d["matrix"][:,:,:3],d["matrix"][:,:,3]
    up=np.einsum("nij,nj->ni",R,d["up_local"])
    hub=p[:,None,:]+np.einsum("nij,nwj->nwi",R,d["hub"])
    basis=np.einsum("nij,nwjk->nwik",R,d["axes"])
    tilt=(basis[:,:,:,1]*d["normal"]).sum(2)
    height=(hub[:,:,2]-d["road_z"])*d["normal"][:,:,2]
    dz=(profiles(tilt)-height)/np.einsum("ni,nwi->nw",up,d["normal"])
    check(abs(dz).max()<.045,"Bad traffic support shift")
    hub=hub+dz[:,:,None]*up[:,None,:]
    v=np.gradient(hub,1/HZ,axis=0)
    # Only the background uses a load proxy. 815 kg reference, static
    # axle split and an explicitly bounded speed-squared underbody estimate.
    normal=815.*9.81+np.minimum(13800.,d["speed"]**2*2.20)
    f=1.70/3.725
    load=normal[:,None]*np.array([f,f,1-f,1-f])*.5
    braking=np.clip(-np.gradient(d["speed"],1/HZ)/34.,0.,1.)
    return dict(wheel_pos=hub,hub_vel=v,direction=basis[:,:,:,0],load=load,
                wheel_speed=np.gradient(d["spin"],1/HZ,axis=0),brake=braking,
                loaded=np.broadcast_to(d["active"][:,None],load.shape))


def prepare(race,field,pose,out):
    check(sha(race)==RACE and sha(field)==FIELD,"Changed race cache")
    with np.load(race,allow_pickle=False) as a, np.load(field,allow_pickle=False) as b:
        t=a["time"].copy()
        check(np.array_equal(t,b["time"]) and np.allclose(t,np.arange(2719)/HZ-4.,atol=1.e-10,rtol=0)
              and tuple(a["car"])==CAR[:4] and tuple(b["car"])==TNUM==CAR[4:]
              and tuple(a["wheel"])==CORNER,"Wrong cache order or step")
        vel=a["vel"][:,:,None,:]+np.cross(a["angvel"][:,:,None,:],a["wheel_pos"]-a["pos"][:,:,None,:])
        measured=dict(wheel_pos=a["wheel_pos"],hub_vel=vel,direction=a["wheel_dir"],
                      loaded=a["contact"].astype(bool)&(a["load"]>1),load=a["load"],
                      wheel_speed=a["wheel_speed"],brake=a["brake"])
        check(np.linalg.norm(measured["direction"],axis=-1).min()>.50,"Missing principal tangent")
        values={k:[v] for k,v in measured.items()}
        for j,n in enumerate(TNUM):
            native=samples(n,t,pose)
            check(np.array_equal(native["active"],b["active"][:,j]) and
                  np.max(abs(native["matrix"]-b["matrix"][:,j]))<.0002,"Traffic rails changed")
            native["matrix"]=b["matrix"][:,j]
            profile=lambda u:support(field.parent/("Car_"+str(n)),u)
            for k,v in traffic(native,profile).items():
                values[k].append(v[:,None])
        vals={k:np.ascontiguousarray(np.concatenate(v,axis=1),bool if k=="loaded" else np.float32)
              for k,v in values.items()}
        for k in ("width","radius"):
            check(np.allclose(a[k],a[k][0]),"Unexpected stagger")
            vals[k]=np.tile(a[k][0],(len(CAR),1)).astype("f4")
    vals["direction"]=unit(vals["direction"])
    vals["load"]=np.where(vals["loaded"],vals["load"],0.)
    check(all(np.isfinite(v).all() for v in vals.values()),"Nonfinite hub rails")
    np.savez(out,time=t,car=np.array(CAR,"i4"),wheel=np.array(CORNER),**vals)
    print("Native hub rails ready:",vals["wheel_pos"].shape,flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for k in ("race","field","pose","out"):
        p.add_argument("--"+k,type=Path,required=True)
    prepare(**vars(p.parse_args()))
