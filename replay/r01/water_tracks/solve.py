"""Validated native-clock tire inputs, CUDA finite volumes, checked handoff."""
import argparse
import numpy as np
from common import (Path,HZ,CAR,CORNER,COUNT,NC,NR,ROAD,RACE,FIELD,DD,DS,
                    sha,write,check,unit,chart,floor_grid,atlas,timing)


def controls(speed,load):
    # Dynamic line load controls the squeeze; speed controls edge width and
    # atomisation fraction. This is an effective film model, not a full CFD tire.
    v=np.clip((speed-6.)/74.,0.,1.)
    f=np.clip((load/3300.)**.55,.25,1.4)
    strength=np.minimum(.865,(.45+.25*v)*(.67+.33*f))
    return np.stack((speed,v,strength,.46-.204*v),axis=-1).astype("f4")


def fixture():
    """Analytical two-pass straight sweep, including a coincident third tire."""
    rows=np.zeros((50,6),"f4")
    rows[:,0]=(np.arange(50)-19.5)*DS
    rows[:,3]=1.
    rows[:,4:]=7.5
    h=np.full((50,NC),.4,"f4")
    area=np.full_like(h,DS*DD)
    xy=np.zeros((3,COUNT,2),"f4")
    forward=np.zeros_like(xy)
    forward[...,0]=1.
    xy[1:,:2,0]=.5
    xy[2,4,0]=.5
    speed=np.zeros((2,COUNT),"f4")
    speed[0,:2]=60.
    speed[1,4]=60.
    source=controls(speed,np.full_like(speed,3300.))
    start=np.zeros((2,COUNT,2),"i4")
    start[...,1]=NC//2-24
    width=np.full(COUNT,.3,"f4")
    # 10 rows x 12 lateral cells. No lookup into the CPU/GPU solver.
    u=np.arange(-5.5,6.,1.)/6.
    cell=np.arange(20,30)[:,None]*NC+np.arange(NC//2-6,NC//2+6)
    press=1-.48*np.clip((abs(u)-.70)/.30,0.,1.)
    rib=.95+.05*np.cos(27.*u+.4*np.sin(.003*cell))
    gain=press*rib*source[0,1,2]
    first=.4*(1.-.14)*gain
    rem=.4-first*np.exp(-1./(HZ*5.6))
    second=(rem-.14*.4)*gain
    vol=lambda x: float(np.sum(x)*DS*DD)
    expected=np.array([[.060,vol(first)],[vol(rem),vol(second)]])
    check(0<expected[1,1]<expected[1,0]<expected[0,0] and expected[0,1]>.020,
          "Invalid analytic repeat pass")
    return (rows,h,area,xy,forward,width,source,start,4096),expected


class Accelerator:
    def __init__(self):
        import warp as wp
        import kernels
        wp.init()
        self.dev=wp.get_device("cuda:0")
        check(self.dev.is_cuda and "RTX PRO 6000" in self.dev.name and
              wp.__version__=="1.19.0","Expected approved Warp CUDA profile")
        self.wp=wp
        self.K=kernels

    def arr(self,a,n=1):
        wp=self.wp
        dtype=(wp.int32,wp.float32,wp.vec2,wp.vec3,wp.vec4)[n]
        return wp.array(np.ascontiguousarray(a,np.int32 if not n else np.float32).reshape(
            -1 if n<2 else (-1,n)),dtype=dtype,device=self.dev)

    def alloc(self,n,dtype,zero=False):
        return (self.wp.zeros if zero else self.wp.empty)(n,dtype=dtype,device=self.dev)

    def launch(self,k,n,*args):
        self.wp.launch(k,dim=n,inputs=list(args),device=self.dev)

    def rays(self,hubs,radius):
        wp=self.wp
        with np.load(ROAD,allow_pickle=False) as r:
            water_mesh=wp.Mesh(points=self.arr(r["points"],3),indices=self.arr(r["indices"],0))
            kinds=r["kind"].ravel()
        shape=hubs.shape[:-1]
        n=hubs.size//3
        outs=[self.alloc(n,v) for v in (wp.int32,wp.vec3,wp.vec3,wp.float32)]
        self.launch(self.K.contact_rays,n,water_mesh.id,self.arr(hubs,3),self.arr(radius),*outs)
        wp.synchronize_device(self.dev)
        face,xyz,normal,gap=[x.numpy().reshape(shape+((3,) if i in (1,2) else ()))
                            for i,x in enumerate(outs)]
        return (face>=0)&(kinds[np.maximum(face,0)]==0),xyz,normal,gap

    def integrate(self,rows,h,area,xy,forward,width,source,start,capacity):
        wp=self.wp
        K=self.K
        steps=len(source)
        nthreads=COUNT*56*48
        base,cell_area=self.arr(h),self.arr(area)
        d=self.arr(h)
        touched=self.alloc(h.size,wp.float32,True)
        owner=self.alloc(h.size,wp.int32,True)
        candidate=self.alloc(nthreads,wp.int32)
        brush=self.alloc(nthreads,wp.vec4)
        weight=self.alloc(nthreads,wp.float32)
        avail,swept,aq,wq,ridge=[self.alloc(steps*COUNT,wp.int32,True) for _ in range(5)]
        count=self.alloc(1,wp.int32,True)
        out=self.alloc(capacity,wp.vec4)
        params=self.arr(source,4)
        search=[len(rows),NC,base,self.arr(rows[:,:4],4),self.arr(xy,2),
                self.arr(forward,2),self.arr(width*.5),params,self.arr(start,0),owner,candidate,brush]
        squeeze=[base,cell_area,params,owner,candidate,brush,d,touched,avail,swept,aq,wq,weight]
        deposit=[NC,capacity,base,cell_area,params,owner,candidate,brush,weight,
                 swept,wq,d,ridge,count,out]
        for k in range(steps):
            self.launch(K.footprint,nthreads,k,*search)
            self.launch(K.squeeze,nthreads,k,*squeeze)
            self.launch(K.deposit,nthreads,k,*deposit)
        wp.synchronize_device(self.dev)
        size=int(count.numpy()[0])
        check(0<size<=capacity and all(v.device==self.dev for v in (d,out,avail,swept,ridge)),
              "History capacity or CUDA device mismatch: "+str(size))
        hist=out.numpy()[:size].copy()
        check(np.isfinite(hist).all() and hist[:,3].min()>=0,"Invalid film thickness")
        a,s,m,r=[(x.numpy().astype("f8")*1e-8).reshape(steps,COUNT).astype("f4")
                 for x in (avail,swept,aq,ridge)]
        depth=np.divide(a,m,out=np.zeros_like(a),where=m>0)
        check(np.all(a>=s) and np.all(s>=r) and np.all(r>=0),"Inconsistent CUDA flux")
        return dict(available_l=a,swept_l=s,ridge_l=r,airborne_l=s-r,depth_mm=depth),hist

    def smoke(self):
        hub=np.array([[.125,.0125,.32741],[.875,-.0125,.32741]],"f4")
        ok,xyz,_,gap=self.rays(hub,np.full(COUNT,.32741,"f4"))
        check(ok.all() and np.max(abs(gap))<.001 and abs(xyz[:,2]).max()<.001,"Ray smoke failed")
        args,oracle=fixture()
        a,h=self.integrate(*args)
        b,_=self.integrate(*args)
        actual=np.array([a[k][[0,1],[1,4]] for k in ("available_l","swept_l")]).T
        err=float(abs(actual-oracle).max())
        check(np.count_nonzero(a["available_l"])==2 and err<.000003 and
              np.max(abs(a["ridge_l"]-a["swept_l"]*args[6][...,3]))<.000005 and
              all(np.array_equal(a[k],b[k]) for k in a) and
              h[:,3].min()<.20 and h[:,3].max()>.40,"Repeat sweep or analytic oracle mismatch")
        report=dict(ok=True,device=str(self.dev),device_name=str(self.dev.name),is_cuda=True,
                    warp=self.wp.__version__,repeat_bitwise_totals=True,max_error_l=err,
                    pass_l=actual.tolist(),coincident_l=float(a["available_l"][0,0]))
        print("CUDA FIXTURE",report,flush=True)
        return report


def run(cache,exe,work):
    accel=Accelerator()
    smoke=accel.smoke()
    write(work/"cuda.json",smoke)
    with np.load(cache,allow_pickle=False) as a:
        d={k:a[k] for k in a}
    rows=chart(exe)
    valid,xyz,n,gap=accel.rays(d["wheel_pos"],d["radius"])
    active=d.pop("loaded")&valid&(abs(gap)<.036)
    check(active[:,:4].all() and active[:,4:].sum(axis=(0,2)).min()>1000,
          "Contact gate failed")
    xyz[~active]=d["wheel_pos"][~active]
    xyz[...,2]-=(~active)*d["radius"][None]
    n[~active]=(0.,0.,1.)
    direction=d.pop("direction")
    f=unit(direction-(direction*n).sum(-1,keepdims=True)*n)
    speed=(f*d["hub_vel"]).sum(-1)
    d.update(contact=active,contact_xyz=xyz,contact_xy=xyz[...,:2],normal=n,forward=f,
             axis=unit(np.cross(n,f)),speed=speed)
    print("Asphalt contacts",active.sum(axis=(0,2)).tolist(),flush=True)
    i,j=atlas(rows,xyz)
    source=controls(np.where(active[1:]&active[:-1],.5*(speed[1:]+speed[:-1]),0.),
                    np.maximum(.5*(d["load"][1:]+d["load"][:-1]),0.))
    start=np.stack(((i[:-1]+i[1:])//2-28,(j[:-1]+j[1:])//2-24),axis=-1)
    wet,area=floor_grid(rows)
    print("Water chart",wet.shape,"wet cells",np.count_nonzero(wet),flush=True)
    cols,hist=accel.integrate(rows,wet,area,d["contact_xy"],unit(f[...,:2]),d["width"],
                              source,start,16000000)
    d.update({k:v.reshape(-1,len(CAR),4) for k,v in cols.items()})
    print("CUDA history",len(hist),flush=True)
    np.save(work/"history.npy",hist,allow_pickle=False)
    np.savez(work/"displacement.npz",**d)


def verify(file):
    with np.load(file,allow_pickle=False) as raw:
        d={k:raw[k] for k in raw}
    dims=(2719,14,4)
    check(tuple(d["car"])==CAR and tuple(d["wheel"])==CORNER and
          d["time"].dtype==np.float64 and np.allclose(d["time"],np.arange(2719)/HZ-4.,rtol=0,atol=1e-9)
          and d["contact"].dtype==bool and d["contact"].shape==dims,"Bad header")
    for name,shape in (("wheel_pos contact_xyz forward normal axis hub_vel",dims+(3,)),
                       ("contact_xy",dims+(2,)),("speed load wheel_speed",dims),
                       ("brake",dims[:2]),("radius width",dims[1:]),
                       ("swept_l available_l airborne_l ridge_l depth_mm",(2718,14,4))):
        for k in name.split():
            check(d[k].shape==shape and d[k].dtype==np.float32 and np.isfinite(d[k]).all(),
                  "Bad array "+k+" "+str(d[k].shape)+" "+str(d[k].dtype))
    ok=d["contact"]
    invalid=~(ok[1:]&ok[:-1])
    a,s,r,b=[d[k] for k in ("available_l","swept_l","ridge_l","airborne_l")]
    check(np.all(a>=s) and np.all(s>=r) and np.all(r>=0.) and np.array_equal(b,s-r)
          and not any(x[invalid].any() for x in (a,s,r,b,d["depth_mm"])) and
          np.all(b.sum(axis=0)>0.) and np.array_equal(d["contact_xy"],d["contact_xyz"][...,:2])
          and np.max(abs(np.cross(d["forward"],d["axis"])-d["normal"]))<.0001,
          "Invalid wheel basis, water creation or inactive interval")
    report=dict(ok=True,sha256=sha(file),bytes=file.stat().st_size,source=RACE,traffic=FIELD,
                frames=len(timing()[0]),cars=list(CAR),contacts=ok.sum(axis=(0,2)).tolist(),
                inactive_intervals=int(invalid.sum()),airborne_l_per_car=b.sum((0,2),dtype="f8").tolist(),
                max_balance_error_l=float(np.max(abs(s-r-b))),
                proxies="Traffic only: speed-based axle loading, deceleration brake, differentiated spin.")
    for key,arr in (("primary",slice(0,4)),("traffic",slice(4,14))):
        report[key]={k:float(d[k][:,arr].sum(dtype="f8")) for k in
                     ("available_l","swept_l","ridge_l","airborne_l")}
        report[key]["max_tick_airborne_l"]=float(b[:,arr].sum((1,2),dtype="f8").max())
        report[key]["max_wheel_tick_airborne_l"]=float(b[:,arr].max())
    print("CACHE PASS",report["sha256"],report["primary"],report["traffic"],flush=True)
    write(file.parent/"displacement-verified.json",report)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("mode",choices=("run","verify"))
    p.add_argument("work",type=Path)
    a=p.parse_args()
    if a.mode=="run":
        run(a.work/"hubs.npz",a.work/"chart",a.work)
    else:
        verify(a.work/"displacement.npz")
