"""Analytic extinction to the first actual visible surface. No smoke sprites."""
import os,json
from pathlib import Path
import numpy as np
import warp as wp


@wp.kernel
def move(src:wp.array(dtype=wp.vec3), idx:wp.array(dtype=int), mats:wp.array(dtype=wp.mat44),
         world:wp.array(dtype=wp.vec3)):
    i=wp.tid()
    world[i]=wp.transform_point(mats[idx[i]],src[i])


@wp.kernel
def integrate(geo:wp.uint64, cam:wp.array(dtype=wp.vec3), puff:wp.array(dtype=wp.vec3),
              sigma:wp.array(dtype=float), opacity:wp.array(dtype=float), N:int, elapsed:float,
              dx:float,dy:float,weight:float,acc:wp.array2d(dtype=float)):
    y,x=wp.tid()
    o=cam[0]
    d=wp.normalize(cam[3]+cam[1]*(float(x)-959.5+dx)+cam[2]*(float(y)-539.5+dy))
    # Guard empty rays before touching the high-density vehicle BVH.
    midvec=puff[N//2]-o
    if wp.length(wp.cross(midvec,d))>22.0:return
    hit=wp.mesh_query_ray(geo,o,d,2000.0)
    end=float(2000.0)
    if hit.result:
        end=hit.t
    depth=float(0.)
    for i in range(N):
        v=puff[i]-o
        mid=wp.dot(v,d)
        s=sigma[i]
        lateral=wp.cross(v,d)
        r2=wp.dot(lateral,lateral)/(s*s)
        if r2<20.25 and mid-end<4.5*s:
            # Gaussian CDF at ray termination. A hit inside a puff integrates
            # the front part only, not the density hidden behind the hit.
            a=wp.min(4.,wp.abs((end-mid)/s)*0.70710678)
            b=1.+a*(0.278393+a*(0.230389+a*(0.000972+a*0.078108)))
            share=0.5/(b*b*b*b)
            if end>mid:share=1.-share
            # Smooth advected variation in world space, not image noise.
            w=o+d*mid-wp.vec3(0.32,0.2,0.5)*elapsed
            q=0.28*wp.sin(6.6*w[1]-4.1*w[2]+3.9*w[0])
            q+=0.19*wp.sin(13.5*w[0]+9.2*w[2]+5.7*w[1])
            q+=0.12*wp.sin(21.9*w[1]+26.4*w[2]+14.1*w[0])
            q+=0.08*wp.sin(40.2*w[0]-35.7*w[1]+32.*w[2])
            depth+=opacity[i]*wp.exp(-0.5*r2)*share*(1.+q)
    acc[y,x]+=depth*weight


def main():
    wp.init()
    gpu=wp.get_device('cuda:0')
    assert gpu.is_cuda and 'RTX PRO 6000' in gpu.name
    wp.set_device(gpu)
    job=Path(os.environ['BH_JOB'])
    folder=Path('/tmp/cloud')
    dest=job/'field'
    dest.mkdir()
    def upload(x,dtype):
        return wp.array(np.ascontiguousarray(x),dtype=dtype,device=gpu)
    def read(k,t):
        return upload(np.load(folder/(k+'.npy'),allow_pickle=False,mmap_mode='r'),t)
    src=read('vertices',wp.vec3)
    ids=read('ids',wp.int32)
    triangles=read('faces',wp.int32)
    world=wp.empty_like(src)
    with np.load(folder/'camera.npz',allow_pickle=False) as f:
        data={k:f[k] for k in f.files}
    ns=int(data['samples'])
    geo=None
    stats={}
    for j,n in enumerate(data['frames']):
        acc=wp.zeros((1080,1920),dtype=wp.float32,device=gpu)
        live=[]
        for sample in range(ns):
            k=j*ns+sample
            a=data['cloud'][k]
            particles=a[a[:,4]>0]
            count=len(particles)
            live.append(count)
            if not count:continue
            tr=upload(data['transforms'][k],wp.mat44)
            wp.launch(move,dim=len(src),inputs=[src,ids,tr,world],device=gpu)
            if geo is None:
                geo=wp.Mesh(points=world,indices=triangles)
            else:
                geo.refit()
            cam=upload(data['views'][k],wp.vec3)
            p=upload(particles[:,:3],wp.vec3)
            s=upload(particles[:,3],wp.float32)
            a=upload(particles[:,4],wp.float32)
            jitter=(sample+.5)/ns-.5
            wp.launch(integrate,dim=(1080,1920),inputs=[geo.id,cam,p,s,a,count,
                 float(data['tc'][k]-574.6)/50.,jitter,((sample*3+.5)%ns)/ns-.5,1./ns,acc],device=gpu)
        tau=acc.numpy()
        assert np.isfinite(tau).all() and tau.min()>=0
        if n<575: assert not tau.any()
        if n==590: assert tau.max()>.08
        stats[str(n)]={'samples':live,'peak':float(tau.max()),'above_01':int((tau>.01).sum())}
        np.savez_compressed(dest/f'{n:06}.npz',tau=tau)
        print('Integrated',int(n),stats[str(n)],flush=True)
    (job/'return'/'depth.json').write_text(json.dumps(stats,indent=2))


if __name__=='__main__':main()
