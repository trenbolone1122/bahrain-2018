"""Lagrangian water parcels in an analytic wheel/vehicle air wake, metres and seconds.

All CUDA geometry and velocities are world-space. The local basis is the
contact tangent plane at birth, not an animated car frame or camera transform.
Only wind and launch coefficients are authored. Flux comes from displacement.
"""

import warp as wp


@wp.func
def air_flow(age: float, lag: float, y: float, z: float,
             flow: wp.vec4, eddy: wp.vec4):
    # lag = distance aft of the *emitting wheel*. Front-wheel spray reaches
    # the diffuser plume only after it has travelled a wheelbase rearwards.
    speed = flow[0]
    aft = lag-flow[2]
    distance = wp.max(0.0, aft)
    rear = wp.clamp(0.5 + aft*0.38, 0.0, 1.0)
    power = wp.clamp((speed-12.0)/60.0, 0.0, 1.0)
    decay = wp.exp(-0.024*wp.max(lag, 0.0) - 0.40*age)
    # Counter-rotating trailing vortices. The inboard flow rises, turns
    # outwards at the top and mixes back into the outer tyre jets.
    half = 0.93 + 0.028*distance
    radius = 0.64 + 0.028*distance
    dz = z-(0.54 + 0.049*distance)
    a = y-half
    b = y+half
    va = radius / (radius*radius + dz*dz + a*a)
    vb = radius / (radius*radius + dz*dz + b*b)
    roll_y = dz*(va-vb)
    roll_z = b*vb-a*va
    # Lift is suppressed beyond the shear layer, and during braking. Keep
    # a smooth core, not two isolated strings following the tyres.
    core = 1.0/(1.0 + 0.42*y*y + 0.055*z*z)
    jet = rear*(0.60 + 0.40*power)*(1.0 - 0.42*eddy[3])
    # Convected low-frequency wake shedding plus persistent within-packet
    # eddies. Phases are immutable functions of birth time and emission ID.
    cycle = flow[3] + 0.30*lag
    sway = wp.sin(cycle) + 0.48*wp.sin(1.71*cycle + y)
    puff = wp.cos(0.78*cycle + 0.9*y)
    curl = wp.sin(eddy[2] + 6.8*age)
    mix_y = (0.041*eddy[0] + 0.016*sway + 0.018*curl)
    mix_z = (0.036*eddy[1] + 0.017*puff + 0.012*curl)
    shear = (0.070 + 0.050*power)*jet
    axial = (0.115 + jet*(0.12 + 0.13*core) + 0.028*puff)
    lateral = shear*roll_y + mix_y - 0.021*core*y*jet
    # Above the braking-approach speeds the wake opens out laterally rather
    # than continuing to grow vertically in proportion to the road speed.
    wash = 1.0 - 0.205*wp.clamp((speed-51.0)/31.0, 0.0, 1.0)
    upward = (0.021 + jet*(0.051+0.069*core) + shear*roll_z)*wash + mix_z
    return wp.vec3(axial, lateral, upward) * (speed*decay)


@wp.kernel
def eject(mesh: wp.uint64, wheels: int, seed: int, time: wp.array(dtype=float),
          hub_pos: wp.array(dtype=wp.vec3), hub_vel: wp.array(dtype=wp.vec3),
          forward: wp.array(dtype=wp.vec3), state: wp.array(dtype=wp.vec4),
          tyre: wp.array(dtype=wp.vec4), source: wp.array(dtype=int),
          patch: wp.array(dtype=wp.vec4), event: wp.array(dtype=int),
          position: wp.array(dtype=wp.vec3), velocity: wp.array(dtype=wp.vec3),
          props: wp.array(dtype=wp.vec4), tangent: wp.array(dtype=wp.vec3),
          normal: wp.array(dtype=wp.vec3), flow: wp.array(dtype=wp.vec4),
          eddy: wp.array(dtype=wp.vec4)):
    i = wp.tid()
    k = source[i]
    end = k + wheels
    w = k % wheels
    tick = k // wheels
    p = patch[i]
    u = p[0]
    d = tyre[w]  # tread, loaded radius, half track, distance to rear axle
    if state[k][0] < 0.5 or state[end][0] < 0.5:
        event[i] = -1
        return
    if p[3] <= 0.0:
        event[i] = -2
        return
    hub = hub_pos[k]*(1.0-u) + hub_pos[end]*u
    car = hub_vel[k]*(1.0-u) + hub_vel[end]*u
    f = forward[k]*(1.0-u) + forward[end]*u
    s = state[k]*(1.0-u) + state[end]*u
    origin = wp.vec3(p[1], p[2], hub[2])
    down = wp.vec3(0.0, 0.0, -1.0)
    hit = wp.mesh_query_ray(mesh, origin, down, 1.3)
    if not hit.result:
        event[i] = -3
        return
    n = hit.normal
    if n[2] < 0.0:
        n = -n
    contact = origin + down*hit.t
    if n[2] < 0.40 or wp.abs(wp.dot(hub-contact, n)-d[1]) > 0.036:
        event[i] = -4
        return
    t = wp.normalize(f - n*wp.dot(n, f))
    left = wp.cross(n, t)
    speed = wp.dot(car, t)
    if speed < 2.0:
        event[i] = -5
        return
    side = 1.0 - 2.0*float(w % 2)
    rear = float((w % 4) // 2)
    depth = wp.clamp(p[3]/0.64, 0.0, 1.5)
    load = wp.clamp(s[1]/(d[0]*7700.0), 0.10, 2.7)
    pressure = wp.sqrt(load)
    roll = wp.clamp(s[2]/speed, 0.25, 1.4)
    brake = wp.clamp(s[3], 0.0, 1.0)
    # Width, speed and pressure already determine the displaced litres.
    # They also change atomisation and trajectory, *not* a second flux gate.
    power = wp.clamp((speed-12.0)/60.0, 0.0, 1.0)
    breakup = wp.clamp(0.38 + 0.24*power + 0.105*rear + 0.058*(pressure-1.0)
                       + 0.035*depth - 0.10*brake, 0.28, 0.82)
    birth = time[tick] + (time[tick+1]-time[tick])*u
    rng = wp.rand_init(seed, i)
    r0 = wp.randf(rng)
    r1 = wp.randf(rng)
    r2 = wp.randf(rng)
    r3 = wp.randf(rng)
    r4 = wp.randf(rng)
    r5 = wp.randf(rng)
    # Pressure-driven, low fans on both edges of each contact patch.
    kind = int(0)
    diameter = 0.00085 + 0.00185*r0
    life = 0.21 + 0.14*r1 + 0.07*power
    back = 0.42 + 0.42*r2
    spread = -0.050 + 0.218*r3
    rise = 0.66 + speed*(0.018 + 0.056*r4)
    if wp.randf(rng) < breakup:
        kind = 1
        diameter = 0.00016 + 0.00034*r0
        life = 0.36 + 0.165*r1 + 0.115*power
        back = 0.61 + 0.36*r2
        # An inward branch feeds the rear low-pressure zone. An outward
        # branch clears the tyres. Both are then deflected by the vortices.
        spread = -0.132 + 0.326*r3
        rise = (1.10 + speed*(0.070 + 0.125*r4 + 0.028*rear)) * (
            1.0 - 0.08*wp.clamp((speed-51.0)/31.0, 0.0, 1.0))
    lateral = side*spread*speed*(0.68 + 0.27*pressure + 0.28*depth)
    vertical = rise*(0.60 + 0.24*pressure + 0.23*depth)*(0.72 + 0.28*roll)
    kick = speed*back*(0.83 + 0.17*roll)
    # Side slip at the hub survives in world space; keep rear yaw on turns.
    v = car - t*kick + left*lateral + n*vertical
    position[i] = contact + n*0.004
    velocity[i] = v
    props[i] = wp.vec4(birth, life, diameter, p[3])
    tangent[i] = t
    normal[i] = n
    phase = 10.7*birth + 2.721*float(w // 4)
    cross_track = side*d[2] + wp.dot(contact-hub, left)
    flow[i] = wp.vec4(speed, cross_track, d[3], phase)
    eddy[i] = wp.vec4(2.0*r5-1.0, 2.0*wp.randf(rng)-1.0, 6.2831853*wp.randf(rng), brake)
    event[i] = kind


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
