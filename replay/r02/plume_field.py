"""Analytically integrate world-space parcel kernels up to first visible geometry."""
import os,time,hashlib,json
from pathlib import Path
import numpy as np
import warp as wp

@wp.kernel
def pavement(mesh:wp.uint64,cam:wp.array(dtype=wp.vec3),z:wp.array2d(dtype=float)):
    y,x=wp.tid()
    f=cam[4][0]
    v=cam[3]+(cam[1]*(float(x)-959.5)+cam[2]*(float(y)-539.5))/f
    norm=wp.length(v)
    hit=wp.mesh_query_ray(mesh,cam[0],v/norm,2600.)
    t=float(4000.)
    if hit.result:
        t=hit.t/norm
    z[y,x]=t

@wp.kernel
def project(vertices:wp.array(dtype=wp.vec3),ids:wp.array(dtype=int),mats:wp.array(dtype=wp.mat44),
            cam:wp.array(dtype=wp.vec3),xy:wp.array(dtype=wp.vec3)):
    i=wp.tid()
    r=wp.transform_point(mats[ids[i]],vertices[i])-cam[0]
    d=wp.dot(r,cam[3])
    f=cam[4][0]/wp.max(d,0.01)
    xy[i]=wp.vec3(959.5+wp.dot(r,cam[1])*f,539.5+wp.dot(r,cam[2])*f,d)

@wp.kernel
def raster(xy:wp.array(dtype=wp.vec3),faces:wp.array(dtype=int),z:wp.array2d(dtype=float)):
    i=wp.tid()*3
    a=xy[faces[i]]
    b=xy[faces[i+1]]
    c=xy[faces[i+2]]
    if wp.min(a[2],wp.min(b[2],c[2]))<0.1:return
    xl=wp.max(0,int(wp.ceil(wp.min(a[0],wp.min(b[0],c[0])))))
    xr=wp.min(1919,int(wp.floor(wp.max(a[0],wp.max(b[0],c[0])))))
    if xl>xr:return
    yt=wp.max(0,int(wp.ceil(wp.min(a[1],wp.min(b[1],c[1])))))
    yb=wp.min(1079,int(wp.floor(wp.max(a[1],wp.max(b[1],c[1])))))
    if yt>yb:return
    ab=b-a
    ac=c-a
    det=ab[0]*ac[1]-ab[1]*ac[0]
    if wp.abs(det)<1.e-8:return
    for y in range(yt,yb+1):
        for x in range(xl,xr+1):
            u=float(x)-a[0]
            v=float(y)-a[1]
            s=(u*ac[1]-v*ac[0])/det
            t=(v*ab[0]-u*ab[1])/det
            if s>=0. and t>=0. and s+t<=1.:
                d=1./((1.-s-t)/a[2]+s/b[2]+t/c[2])
                wp.atomic_min(z,y,x,d)

@wp.kernel
def optical(p:wp.array(dtype=wp.vec3),vel:wp.array(dtype=wp.vec3),prop:wp.array(dtype=wp.vec4),
            dt:float,cam:wp.array(dtype=wp.vec3),z:wp.array2d(dtype=float),
            fog:wp.array2d(dtype=float),beam:wp.array2d(dtype=float),
            fine:wp.array2d(dtype=float),glint:wp.array2d(dtype=float),phase:wp.array2d(dtype=float),
            layer:wp.array(dtype=wp.vec3),aux:wp.array3d(dtype=float),roll:int):
    i,lane=wp.tid()
    h=prop[i]
    age=h[2]+dt
    if age<0.0 or age>h[3]:return
    loc=p[i]+vel[i]*dt
    r=loc-cam[0]
    d=wp.dot(r,cam[3])
    if d<0.1:return
    f=cam[4][0]/d
    u=959.5+f*wp.dot(r,cam[1])
    v=539.5+f*wp.dot(r,cam[2])
    mist=h[1]
    # The 3-D support grows as each packet disperses. Normalization
    # conserves its integrated optical cross-section as the radius changes.
    spread=wp.sqrt(wp.clamp(age/0.55,0.,1.))
    width=0.009+0.021*mist+(0.029+0.129*mist)*spread
    if roll==1:
        width=.010+.009*mist+(.027+.070*mist)*spread
    sig2=width*width*f*f+0.34
    detail=0.0025+0.003*mist+(.005+.020*mist)*spread
    dsig2=detail*detail*f*f+0.38
    radius=3.15*wp.sqrt(sig2)
    xl=wp.max(0,int(wp.ceil(u-radius)))
    xr=wp.min(1919,int(wp.floor(u+radius)))
    yt=wp.max(0,int(wp.ceil(v-radius)))
    yb=wp.min(1079,int(wp.floor(v+radius)))
    if xl>xr or yt>yb:return
    norm=h[0]*f*f/(6.2831853*sig2)*wp.min(1.,(h[3]-age)/0.036)
    # A correlated 3D incident-light approximation evaluated at moving
    # parcel locations. No random screen texture and no particle duplication.
    main=wp.sin(0.37*loc[0]+.52*loc[1]+.33*loc[2])
    shadow=wp.sin(1.04*loc[0]-.86*loc[1]+1.55*loc[2]+main)
    swirl=wp.sin(3.72*loc[0]+3.25*loc[1]-2.05*loc[2]+1.52*shadow)
    source=1.+.18*main+.14*shadow+.07*swirl
    extra=layer[i]
    height=wp.max(0.,extra[0]+dt*vel[i][2])
    cross=extra[1]
    lag=extra[2]
    young=wp.exp(-12.0*age-2.1*height)
    # The low sheet and the illuminated upper shoulder have different
    # weights in the source. These are moments of the same water packets.
    skin=wp.clamp((wp.abs(cross)-.69)*1.16,0.,1.)
    curl=wp.sin(1.41*loc[0]+3.64*loc[1]+4.23*loc[2]+1.23*main)
    ripple=wp.sin(7.1*loc[1]+6.2*loc[2]-1.18*loc[0]+2.53*curl)
    light=wp.clamp(.23+.55*skin+.23*wp.clamp((height-.6)*.75,0.,1.)+.18*swirl+.12*curl+.08*ripple,.035,1.65)
    # Motion-aligned reconstruction within the sub-shutter sample. Lateral
    # and vertical widths differ, and normalization follows the ellipse.
    vr=wp.dot(vel[i],cam[1])-wp.dot(vel[i],cam[3])*wp.dot(r,cam[1])/d
    vd=wp.dot(vel[i],cam[2])-wp.dot(vel[i],cam[3])*wp.dot(r,cam[2])/d
    speed=wp.sqrt(vr*vr+vd*vd+.000001)
    tx=vr/speed
    ty=vd/speed
    minor2=.235+.00000086*f*f
    major2=minor2+wp.min(0.49*sig2,0.00000054*f*f*speed*speed)
    lineweight=.125*h[0]*f*f*wp.min(1.,(h[3]-age)/.036)/(6.2831853*wp.sqrt(major2*minor2))
    persistence=wp.exp(-.043*wp.max(lag,0.0))
    ratio=sig2/dsig2
    nx=xr-xl+1
    inv=-0.5/sig2
    for k in range(lane,(yb-yt+1)*nx,32):
        x=xl+k%nx
        y=yt+k//nx
        delta=(z[y,x]-d)/width
        if delta > -3.2:
            dx=float(x)-u
            dy=float(y)-v
            dist=(dx*dx+dy*dy)*inv
            if dist > -4.96:
                frac=wp.clamp(0.5+0.3125*delta,0.,1.)
                frac=frac*frac*(3.0-2.0*frac)
                tau=norm*wp.exp(dist)*frac
                if roll==1:
                    wp.atomic_add(aux,y,x,0,.125*tau*young)
                    wp.atomic_add(aux,y,x,1,.125*tau*light)
                    wp.atomic_add(aux,y,x,2,.125*tau*persistence)
                    along=dx*tx+dy*ty
                    across=dx*ty-dy*tx
                    e=-.5*(along*along/major2+across*across/minor2)
                    if e> -5.0:
                        wp.atomic_add(aux,y,x,3,lineweight*wp.exp(e)*frac)
                if mist>0.5:
                    wp.atomic_add(fog,y,x,tau)
                    wp.atomic_add(phase,y,x,tau*source)
                else:
                    wp.atomic_add(beam,y,x,tau)
                if dist*ratio>-5.0:
                    # Fine and diffuse responses are normalized separately.
                    # The resolve uses a convex mix, not a second mass source.
                    df=wp.clamp(0.5+0.3125*delta*width/detail,0.,1.)
                    ray=norm*ratio*wp.exp(dist*ratio)*df*df*(3.-2.*df)
                    if mist>0.5:
                        wp.atomic_add(fine,y,x,ray)
                    else:
                        wp.atomic_add(glint,y,x,ray)

@wp.kernel
def sum_sample(road:wp.array2d(dtype=float),z:wp.array2d(dtype=float),fog:wp.array2d(dtype=float),
               fan:wp.array2d(dtype=float),fine:wp.array2d(dtype=float),glint:wp.array2d(dtype=float),
               phase:wp.array2d(dtype=float),acc:wp.array3d(dtype=float)):
    y,x=wp.tid()
    if road[y,x]<2500. and road[y,x]<=z[y,x]+0.002:
        acc[y,x,2]+=0.125
    if road[y,x]>z[y,x]+0.002:
        acc[y,x,3]+=0.125
    acc[y,x,0]+=0.125*fog[y,x]
    acc[y,x,1]+=0.125*fan[y,x]
    acc[y,x,4]+=0.125*fine[y,x]
    acc[y,x,5]+=0.125*glint[y,x]
    acc[y,x,6]+=0.125*phase[y,x]

def sha(p):
    with p.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def read(p):return json.loads(p.read_text())
def main(in_memory=None):
    wp.init()
    dev=wp.get_device('cuda:0')
    assert dev.is_cuda and 'RTX PRO 6000' in dev.name
    wp.set_device(dev)
    wp.load_module(device=dev)
    start=time.time()
    job=Path(os.environ['BH_JOB']);jobs=job.parent
    opts=read(job/'options.json');frames=opts['frames']
    dest=job/'fields';dest.mkdir()
    scene=jobs/opts['scene']
    assert read(scene/'result.json')['ok']
    geometry=read(scene/'return/geometry.json')
    clock=np.load(scene/'clock.npy',allow_pickle=False)
    def upload(a,dtype):
        return wp.array(np.ascontiguousarray(a),dtype=dtype,device=dev)
    roadfile=np.load('setup/targets/road.npz',allow_pickle=False)
    ground=wp.Mesh(points=upload(roadfile['points'],wp.vec3),indices=upload(roadfile['indices'].ravel(),wp.int32))
    vehicles=[]
    for label in geometry['order']:
        with np.load(scene/(label+'.npz'),allow_pickle=False) as data:
            v=upload(data['vertices'],wp.vec3);idx=upload(data['ids'],wp.int32);f=upload(data['faces'],wp.int32)
            assert f.size==3*geometry['cars'][label]['triangles']
            vehicles.append((v,idx,f,wp.empty_like(v)))
    print('GEOMETRY',len(vehicles),sum(x[2].size//3 for x in vehicles),time.time()-start,flush=True)
    groups=[];checks={}
    revision=opts.get('roll','')
    sources=['bhvrollprimary'+revision,'bhvrolltraffic'+revision] if revision else ['nybhprimary01','nybhtraffic01']
    if in_memory is not None:
        groups,checks=in_memory
        assert len(groups)==len(checks)==2
        sources=[]
    for key in sources:
        src=jobs/key/'fx/droplets.npz'
        assert read(jobs/key/'result.json')['ok']
        proof=read(jobs/key/'return/provenance.json')
        target=Path('/tmp')/(job.name+key+'.npz')
        import shutil
        shutil.copyfile(src,target)
        checks[key]=sha(target)
        assert checks[key]==proof['raw_sha256']
        with np.load(target,allow_pickle=False) as data:
            active=data['ids'];vol=data['packet_l'];diam=data['diameter_m'];phase=data['emission_kind']
            assert np.all(diam>0)
            # Geometric-optics approximation: Q_ext=2, volume in litres.
            ext=(.003*vol/diam).astype('f4')
            imp=data['impact_age_s'];life=np.where(imp>0,imp,data['lifetime_s'])
            groups.append((data['offsets'],data['points'],data['velocities'],active,ext,phase,data['age'],life,vol,data['launch_position'],data['axis'],data['normal'],data['flow']))
        target.unlink()
        print('TRAJECTORIES',key,len(active),checks[key],time.time()-start,flush=True)
    shape=(1080,1920)
    ground_z,z,fog,fan=[wp.empty(shape,dtype=wp.float32,device=dev) for _ in range(4)]
    fine,glint,phase_field=[wp.empty(shape,dtype=wp.float32,device=dev) for _ in range(3)]
    acc=wp.empty((*shape,7),dtype=wp.float32,device=dev)
    aux=wp.empty((*shape,4),dtype=wp.float32,device=dev)
    photo=None;measure=[]
    for j,n in enumerate(frames):
        cut=0 if n<720 else (720 if n<960 else 960)
        base=cut+48*((n-cut)//48)
        if photo!=base:
            with np.load(scene/f'pose{base:04d}.npz',allow_pickle=False) as data:
                views=data['views'];mats=data['mats'];vis=data['vis'];anchor=data['anchor']
            photo=base
        local=n-base
        parcels=[];counts=[];litres=0.
        for offsets,points,velocity,indices,ext,phase,ages,life,vol,origin,axis,normals,flow in groups:
            s=slice(offsets[n],offsets[n+1]);ii=indices[s]
            params=np.column_stack((ext[ii],phase[ii],ages[s],life[ii])).astype('f4')
            delta=points[s]-origin[ii];normal=normals[ii];tangent=axis[ii];f=flow[ii]
            layer=np.column_stack(((delta*normal).sum(1),f[:,1]+(delta*np.cross(normal,tangent)).sum(1),f[:,0]*ages[s]-(delta*tangent).sum(1)-f[:,2]))
            parcels.append((upload(points[s],wp.vec3),upload(velocity[s],wp.vec3),upload(params,wp.vec4),upload(layer,wp.vec3)))
            counts.append(len(ii));litres+=float(vol[ii].sum(dtype=float))
        acc.zero_()
        aux.zero_()
        for m in range(8):
            k=8*local+m
            view=views[k];cam=upload(view,wp.vec3)
            mat=upload(mats[k],wp.mat44)
            wp.launch(pavement,shape,[ground.id,cam,ground_z])
            wp.copy(z,ground_z)
            # Conservative rejection outside all boundaries, never mesh LOD.
            delta=anchor[local]-view[0]
            depth=delta@view[3]
            xr=np.abs(delta@view[1]);yr=np.abs(delta@view[2])
            keep=vis[local]&(depth>-9)&(xr<9+(depth+9)*960/view[4,0])&(yr<9+(depth+9)*540/view[4,0])
            for which in np.flatnonzero(keep):
                verts,idx,face,xy=vehicles[which]
                wp.launch(project,verts.size,[verts,idx,mat,cam,xy])
                wp.launch(raster,face.size//3,[xy,face,z])
            fog.zero_();fan.zero_();fine.zero_();glint.zero_();phase_field.zero_()
            for p,v,a,layer in parcels:
                wp.launch(optical,(p.size,32),[p,v,a,float((clock[n,m]-n)/50.),cam,z,fog,fan,fine,glint,phase_field,layer,aux,int(bool(revision))])
            wp.launch(sum_sample,shape,[ground_z,z,fog,fan,fine,glint,phase_field,acc])
        array=acc.numpy()
        assert np.isfinite(array).all() and array.min()>=0 and array[:,:,2:4].max()<=1.
        p=dest/f'{n:06d}.npz'
        optical_data=array[:,:,[0,1,4,5,6]]
        if revision:
            moments=aux.numpy()
            assert np.isfinite(moments).all() and moments.min()>=0
            optical_data=np.concatenate((optical_data,moments),axis=2)
        from zipfile import ZipFile,ZIP_DEFLATED
        import io
        with ZipFile(p,'w',compression=ZIP_DEFLATED,compresslevel=1) as zf:
            for name,value in [('optical',optical_data.clip(0,64000).astype('f2')),('coverage',(array[:,:,2:4]*8).astype('u1'))]:
                buf=io.BytesIO();np.save(buf,value,allow_pickle=False);zf.writestr(name+'.npy',buf.getvalue())
        rec=dict(frame=n,active=counts,litres=litres,road_px=int((array[:,:,2]>.5).sum()),vehicle_px=int((array[:,:,3]>.5).sum()),
                 mist_peak=float(array[:,:,0].max()),fan_peak=float(array[:,:,1].max()),mist_px=int((array[:,:,0]>.025).sum()),sha256=sha(p))
        measure.append(rec)
        if revision:rec.update(jet_peak=float(moments[:,:,0].max()),streak_peak=float(moments[:,:,3].max()))
        if j==0:
            assert rec['mist_peak']>.01 and rec['road_px']>1000 and rec['vehicle_px']>10,rec
            print('FIRST UNIT PASS',dev.name,rec,flush=True)
            if in_memory is not None:print('KEEP verified field',n,flush=True)
        if j%8==0 or j==len(frames)-1:print('FIELD',n,counts,rec['vehicle_px'],rec['mist_px'],round(time.time()-start,1),flush=True)
        if (j+1)%40==0:print('KEEP through',n,flush=True)
    data=dict(source=checks,device=dev.name,warp=wp.__version__,samples=8,frames=measure,
        method='Optical cross section from parcel litres and diameter, 3D Gaussian line integral to wet USD vehicle and road depth. Linear sub-shutter extrapolation from 50 Hz samples of 240 Hz Warp exports. No new water or vehicle solve.')
    if revision:
        data.update(roll=revision,kernel_sha256=sha(Path(__file__)),method='Eight shutter samples on re-integrated 240 Hz launches. Volume moments include height, age and lateral position. A second, velocity-oriented kernel reconstructs fine spray, not additional water.')
    if in_memory is not None:
        data.update(solver='water_side.py',solver_sha256=sha(Path(__file__).with_name('water_side.py')),advection_sha256=sha(Path(__file__).with_name('sideflow.py')))
    (job/'return/optical.json').write_text(json.dumps(data,indent=2))
if __name__=='__main__':main()
