"""Camera-relative finite shutter integration of lit water. All units m, s.

The original parcels supply the motion and water budget. The independent
rain column is an authored weather model, not a new source of tyre water.
"""
import warp as wp

@wp.func
def pixel(q:wp.vec3,c:wp.array2d(dtype=wp.vec3),m:int):
    r=q-c[m,0]
    d=wp.dot(r,c[m,3])
    f=c[m,4][0]/wp.max(d,.01)
    return wp.vec3(959.5+f*wp.dot(r,c[m,1]),539.5+f*wp.dot(r,c[m,2]),d)

@wp.kernel
def shower(t:float,c:wp.array2d(dtype=wp.vec3),count:wp.array(dtype=int),
           pos:wp.array(dtype=wp.vec3),vel:wp.array(dtype=wp.vec3),
           props:wp.array(dtype=wp.vec4),seeds:wp.array(dtype=int)):
    # Stable world-space rain shafts. One seed per drop for the entire
    # shot, not independent samples at each frame or at each shutter.
    i=wp.tid()
    rng=wp.rand_init(180408,i)
    x=618.0+176.0*wp.randf(rng)
    y=-308.0+335.0*wp.randf(rng)
    z=36.0*wp.randf(rng)
    v=wp.randf(rng)
    diameter=.00062+.00264*v*v
    fall=wp.sqrt(9.81*diameter/.00045)
    wind=wp.vec3(1.13+.35*wp.sin(.062*y),-.88+.52*wp.sin(.072*x+.051*y),-fall)
    h=z+t*wind[2]
    h=h-36.0*wp.floor(h/36.0)-3.0
    p=wp.vec3(x+t*wind[0],y+t*wind[1],h)
    q=pixel(p,c,3)
    if q[2]<9.0 or q[2]>155.0 or q[0]<-116.0 or q[0]>2036.0 or q[1]<-80.0 or q[1]>1160.0:return
    j=wp.atomic_add(count,0,1)
    pos[j]=p
    vel[j]=wind
    props[j]=wp.vec4(diameter,1.0,2.0,1.0)
    seeds[j]=i+300000000

@wp.kernel
def power(pos:wp.array(dtype=wp.vec3),props:wp.array(dtype=wp.vec4),
          seeds:wp.array(dtype=int),c:wp.array2d(dtype=wp.vec3),
          lights:wp.array2d(dtype=float),num:int,kind:int,focus:float,
          weight:wp.array(dtype=float)):
    i=wp.tid()
    p=pos[i]
    q=pixel(p,c,3)
    if q[2]<2.0 or q[0]<-116.0 or q[0]>2036.0 or q[1]<-80.0 or q[1]>1160.0:return
    h=props[i]
    rng=wp.rand_init(270127,seeds[i])
    # A stable sample of the highlight distribution within a parcel.
    u=wp.randf(rng)
    u2=u*u
    u4=u2*u2
    u8=u4*u4
    mm=h[0]*1000.0
    glint=(.075+14.0*u8)*wp.clamp(.50*mm,.36,1.5)
    if kind==1:
        glint=(.032+6.8*u8*u2)*wp.clamp(2.5*mm,.03,1.12)
    if kind==2:
        glint=(.015+4.7*u4*u2)*wp.clamp(.52*mm,.2,1.6)
        glint*=wp.clamp((q[2]-9.0)*.12,0.,1.)*wp.clamp((focus+33.0-q[2])/26.0,0.,1.)
    if glint<.0002:return
    # Same positions, face normals, radiance, area and off-axis falloff as
    # the circuit fixtures. Single-scatter approximation, no shadow rays.
    outgoing=wp.normalize(c[3,0]-p)
    irradiance=float(0.0)
    for j in range(num):
        delta=p-wp.vec3(lights[j,0],lights[j,1],lights[j,2])
        inv=1.0/wp.sqrt(wp.max(.5,wp.dot(delta,delta)))
        ray=delta*inv
        cosine=wp.max(0.,wp.dot(ray,wp.vec3(lights[j,3],lights[j,4],lights[j,5])))
        cc=cosine*cosine
        cone=cc*cc
        beam=cosine*(.065+1.40*cone*cone)
        fwd=wp.max(0.,wp.dot(ray,outgoing))
        g=fwd*fwd
        phase=.67+3.4*g*g*g
        energy=.2126*lights[j,7]+.7152*lights[j,8]+.0722*lights[j,9]
        irradiance+=energy*lights[j,6]*inv*inv*beam*phase
    ppm=c[3,4][0]/q[2]
    # Bounded sub-pixel radiance. A packet is not one giant white drop.
    light=1.72*irradiance/(irradiance+2.4)
    size=wp.clamp(ppm*.014,.46,1.6)
    if kind==2:size=wp.clamp(ppm*.012,.45,1.32)
    weight[i]=glint*light*size*h[3]

@wp.kernel
def expose(pos:wp.array(dtype=wp.vec3),vel:wp.array(dtype=wp.vec3),
           props:wp.array(dtype=wp.vec4),weight:wp.array(dtype=float),seeds:wp.array(dtype=int),
           c:wp.array2d(dtype=wp.vec3),time:wp.array(dtype=float),
           z:wp.array2d(dtype=float),m:int,kind:int,focus:float,aperture:float,t:float,
           dst:wp.array3d(dtype=float),stats:wp.array(dtype=int)):
    i=wp.tid()
    w=weight[i]
    if w<.0001:return
    a=props[i]
    age=a[1]+time[m]
    if age<0.0 or age>a[2]:return
    q=pixel(pos[i]+vel[i]*time[m],c,m)
    if q[2]<=1.0 or q[0]<-24.0 or q[0]>1944.0 or q[1]<-24.0 or q[1]>1104.0:return
    # Project the complete shutter interval including camera rotation and
    # zoom. Sweep a continuous line within each of the eight time bins.
    k=wp.max(0,m-1)
    j=wp.min(7,m+1)
    p0=pixel(pos[i]+vel[i]*time[k],c,k)
    p1=pixel(pos[i]+vel[i]*time[j],c,j)
    delta=(p1-p0)/float(j-k)
    n=wp.clamp(int(wp.ceil(1.32*wp.sqrt(delta[0]*delta[0]+delta[1]*delta[1]))),1,48)
    f=c[m,4][0]
    magnify=f/q[2]
    coc=wp.min(3.4,aperture*f*wp.abs(1.0/q[2]-1.0/focus))
    radius=a[0]*magnify*.50
    sig2=.243+.24*coc*coc+.40*radius*radius
    rad=2.85*wp.sqrt(sig2)
    norm=w*.125/(6.2831853*sig2*float(n))
    if kind!=2:norm*=wp.clamp((a[2]-age)/.025,0.,1.)
    # A rotating facet is specular only briefly. Its lobe follows one
    # continuous phase clock, not the output frame number. The dim diffuse
    # component still traverses the entire 8 ms camera shutter.
    rng=wp.rand_init(104923,seeds[i])
    phase=6.2831853*wp.randf(rng)
    rate=(52.0+69.0*wp.randf(rng))/(.78+wp.min(.65,144.*a[0]))
    base=.052
    flash=1.36
    if kind==1:
        base=.042
        flash=1.70
    if kind==2:
        base=.030
        flash=.243
    seen=int(0)
    hidden=int(0)
    for s in range(n):
        b=(float(s)+.5)/float(n)-.5
        h=q+delta*b
        pulse=.5+.5*wp.cos(phase+6.2831853*rate*(t+time[m]+.001*b))
        pulse=pulse*pulse
        pulse=pulse*pulse
        pulse=pulse*pulse
        energy=norm*(base+flash*pulse)
        x0=wp.max(0,int(wp.ceil(h[0]-rad)))
        x1=wp.min(1919,int(wp.floor(h[0]+rad)))
        y0=wp.max(0,int(wp.ceil(h[1]-rad)))
        y1=wp.min(1079,int(wp.floor(h[1]+rad)))
        for y in range(y0,y1+1):
            for x in range(x0,x1+1):
                dx=float(x)-h[0]
                dy=float(y)-h[1]
                g=-.5*(dx*dx+dy*dy)/sig2
                if g>=-4.08:
                    if h[2]<=z[y,x]+.0002:
                        wp.atomic_add(dst,y,x,kind,energy*wp.exp(g))
                        seen=1
                    else:
                        hidden=1
    if seen==1:wp.atomic_add(stats,kind,1)
    if hidden==1:wp.atomic_add(stats,kind+3,1)
