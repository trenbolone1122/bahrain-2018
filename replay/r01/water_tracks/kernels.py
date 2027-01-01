"""Warp 1.19.0. Surface-fixed finite volumes, one solve per 120 Hz sweep.

Cell state is millimetres; area[m²] * thickness[mm] = volume[litres].
All reductions use 10 nL integers to avoid floating atomic-order drift.
"""
import warp as wp


@wp.kernel
def contact_rays(mesh: wp.uint64, hubs: wp.array(dtype=wp.vec3),
                 radii: wp.array(dtype=float), face: wp.array(dtype=int),
                 floor: wp.array(dtype=wp.vec3), normal: wp.array(dtype=wp.vec3),
                 clearance: wp.array(dtype=float)):
    i=wp.tid()
    p=hubs[i]
    up=wp.vec3(0.0,0.0,1.0)
    r=radii[i%56]
    origin=p+up*0.100
    hit=wp.mesh_query_ray(mesh,origin,-up,2.0)
    face[i]=-1
    floor[i]=p-up*r
    normal[i]=up
    clearance[i]=1.0
    if hit.result:
        n=hit.normal
        if n[2]<0.0:
            n=-n
        if n[2]>0.4:
            face[i]=hit.face
            floor[i]=origin-up*hit.t
            normal[i]=n
            clearance[i]=wp.dot(p-floor[i],n)-r


@wp.kernel
def footprint(tick:int, rows:int, cols:int,
              base:wp.array(dtype=float), chart:wp.array(dtype=wp.vec4),
              xy:wp.array(dtype=wp.vec2), direction:wp.array(dtype=wp.vec2),
              half_width:wp.array(dtype=float), source:wp.array(dtype=wp.vec4),
              start:wp.array(dtype=int), owner:wp.array(dtype=int),
              candidate:wp.array(dtype=int), local:wp.array(dtype=wp.vec4)):
    # A 2.8 × 1.2 m *search window*, not a fictitious wide brush. The
    # two wheel planes are actual successive steering/axle samples. Cropping
    # by both planes sweeps the full interval once, including on a bend.
    tid=wp.tid()
    w=tid//2688
    k=56*tick+w
    candidate[tid]=-1
    if source[k][0]<2.0:
        return
    di=(tid%2688)//48
    dj=tid%48
    i=start[2*k]+di
    j=start[2*k+1]+dj
    if i<0 or j<0 or i>=rows or j>=cols:
        return
    cell=i*cols+j
    if base[cell]<=0.002:
        return
    section=chart[i]
    d=(float(j)+0.5)*0.025-14.0
    x=wp.vec2(section[0]+d*section[2],section[1]+d*section[3])
    a=xy[k]
    b=xy[k+56]
    f0=direction[k]
    f1=direction[k+56]
    da=wp.dot(x-a,f0)
    db=wp.dot(x-b,f1)
    if da<0.0 or db>=0.0:
        return
    u=da/(da-db)
    f=wp.normalize(f0*(1.0-u)+f1*u)
    offset=wp.dot(x-(a*(1.0-u)+b*u),wp.vec2(-f[1],f[0]))
    hw=half_width[w]
    over=wp.abs(offset)-hw
    bank=0.078+0.040*source[k][1]
    if over>=bank:
        return
    # A single reservoir and a unique owner per physical cell and tick.
    # A tread beats a coincident ridge, then the wheel index resolves ties.
    code=tick*128+w+1
    if over<=0.0:
        code=code+64
    wp.atomic_max(owner,cell,code)
    candidate[tid]=cell
    local[tid]=wp.vec4(u,offset/hw,over/bank,float(code))


@wp.kernel
def squeeze(tick:int, base:wp.array(dtype=float), area:wp.array(dtype=float),
            source:wp.array(dtype=wp.vec4), owner:wp.array(dtype=int),
            candidate:wp.array(dtype=int), local:wp.array(dtype=wp.vec4),
            depth:wp.array(dtype=float), touched:wp.array(dtype=float),
            avail_q:wp.array(dtype=int), swept_q:wp.array(dtype=int),
            area_q:wp.array(dtype=int), weights_q:wp.array(dtype=int),
            scratch:wp.array(dtype=float)):
    tid=wp.tid()
    cell=candidate[tid]
    if cell<0:
        return
    brush=local[tid]
    if owner[cell]!=int(brush[3]):
        return
    k=56*tick+tid//2688
    params=source[k]
    q=area[cell]*100000000.0
    # Between impulses, exchange with surrounding unswept film using an
    # exact exponential step. High ridges spill faster than channels refill.
    time=(float(tick)+brush[0])/120.0
    h0=base[cell]
    excess=depth[cell]-h0
    tau=float(5.6)
    if excess>0.0:
        tau=1.15
    before=h0+excess*wp.exp(-wp.max(0.0,time-touched[cell])/tau)
    depth[cell]=before
    touched[cell]=time
    if brush[2]>0.0:
        # Outward water is finite. A skewed shoulder profile distributes a
        # fraction of displaced volume over receiving area on the two sides.
        z=brush[2]
        weight=(1.0-z)*(1.0-z)*(0.45+5.8*z)
        bias=float(1.0)
        if ((k%2)==0 and brush[1]>0.0) or ((k%2)==1 and brush[1]<0.0):
            bias=1.25
        scratch[tid]=weight*bias
        wp.atomic_add(weights_q,k,int(weight*bias*q+0.5))
        return
    # Eight-to-ten longitudinally stretched tread ribs. A shallow residue
    # remains locked between aggregate particles even under a second pass.
    d=wp.abs(brush[1])
    pressure=1.0-0.48*wp.clamp((d-0.70)/0.30,0.0,1.0)
    groove=0.95+0.05*wp.cos(brush[1]*27.0+0.4*wp.sin(0.003*float(cell)))
    remove=wp.max(0.0,before-0.14*h0)*params[2]*pressure*groove
    depth[cell]=before-remove
    scratch[tid]=0.0
    wp.atomic_add(avail_q,k,int(q*before+0.5))
    wp.atomic_add(swept_q,k,int(q*remove+0.5))
    wp.atomic_add(area_q,k,int(q+0.5))


@wp.kernel
def deposit(tick:int, cols:int, capacity:int, base:wp.array(dtype=float),
            area:wp.array(dtype=float), source:wp.array(dtype=wp.vec4),
            owner:wp.array(dtype=int), candidate:wp.array(dtype=int),
            local:wp.array(dtype=wp.vec4), scratch:wp.array(dtype=float),
            swept_q:wp.array(dtype=int), weights_q:wp.array(dtype=int),
            depth:wp.array(dtype=float), ridge_q:wp.array(dtype=int),
            count:wp.array(dtype=int), history:wp.array(dtype=wp.vec4)):
    tid=wp.tid()
    cell=candidate[tid]
    if cell<0:
        return
    brush=local[tid]
    if owner[cell]!=int(brush[3]):
        return
    k=56*tick+tid//2688
    if brush[2]>0.0:
        if weights_q[k]<=0 or swept_q[k]<=0:
            return
        lift=scratch[tid]*(float(swept_q[k])/float(weights_q[k]))*source[k][3]
        depth[cell]=depth[cell]+lift
        wp.atomic_add(ridge_q,k,int(lift*area[cell]*100000000.0+0.5))
    # Persist optical history at a single central quadrature sample per
    # 25 cm longitudinal element. Across the tread keep all 25 mm cells.
    # No future information can affect a cell's current value.
    i=cell//cols
    if i%5==2:
        slot=wp.atomic_add(count,0,1)
        if slot<capacity:
            ident=(i//5)*cols+cell%cols
            history[slot]=wp.vec4(float(ident),float(tick)+brush[0],base[cell],depth[cell])
