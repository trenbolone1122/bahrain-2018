"""Warp 1.19 kernels. Each thread owns a probe or a whole droplet trajectory.

Mesh API: https://nvidia.github.io/warp/v1.19/language_reference/_generated/warp.mesh_query_ray.html
"""

import warp as wp

from smoke import step_velocity


@wp.kernel
def probe_road(mesh: wp.uint64, centre: wp.array(dtype=wp.vec3),
               radius: wp.array(dtype=float), face: wp.array(dtype=int),
               point: wp.array(dtype=wp.vec3), normal: wp.array(dtype=wp.vec3),
               clearance: wp.array(dtype=float)):
    i = wp.tid()
    c = centre[i]
    up = wp.vec3(0.0, 0.0, 1.0)
    origin = c + up*0.1
    hit = wp.mesh_query_ray(mesh, origin, -up, 2.0)
    face[i] = -1
    if hit.result:
        n = hit.normal
        if n[2] < 0.0:
            n = -n
        if n[2] > 0.4:
            p = origin - up*hit.t
            face[i] = hit.face
            normal[i] = n
            point[i] = p
            clearance[i] = wp.dot(c - p, n) - radius[i]


@wp.kernel
def emit(mesh: wp.uint64, wheel_count: int, slots: int, seed: int, parcels_per_litre: float,
         time: wp.array(dtype=float), centre: wp.array(dtype=wp.vec3),
         velocity: wp.array(dtype=wp.vec3), forward: wp.array(dtype=wp.vec3),
         loaded: wp.array(dtype=int), width: wp.array(dtype=float), radius: wp.array(dtype=float),
         patch: wp.array(dtype=wp.vec4), event: wp.array(dtype=int),
         position_out: wp.array(dtype=wp.vec3), velocity_out: wp.array(dtype=wp.vec3),
         props_out: wp.array(dtype=wp.vec4)):
    # One candidate per time stratum across one tyre's footprint.
    i = wp.tid()
    k = i // slots
    tick = k // wheel_count
    w = k % wheel_count
    end = k + wheel_count
    s = patch[i]  # substep fraction, exact mask X, exact mask Y, depth in mm
    if loaded[k] == 0 or loaded[end] == 0:
        event[i] = -1
        return
    if s[3] <= 0.0:
        event[i] = -2
        return
    u = s[0]
    hub = centre[k] * (1.0-u) + centre[end] * u
    car = velocity[k] * (1.0-u) + velocity[end] * u
    f = forward[k] * (1.0-u) + forward[end] * u
    origin = wp.vec3(s[1], s[2], hub[2])
    down = wp.vec3(0.0, 0.0, -1.0)
    ray = wp.mesh_query_ray(mesh, origin, down, 1.3)
    if not ray.result:
        event[i] = -3
        return
    n = ray.normal
    if n[2] < 0.0:
        n = -n
    patch_position = origin + down * ray.t
    # Load is necessary but not sufficient. Reject detached or buried contacts,
    # including at a kerb whose top changes height between the hub samples.
    if n[2] <= 0.4 or wp.abs(wp.dot(hub - patch_position, n) - radius[w]) > 0.036:
        event[i] = -4
        return
    tangent = wp.normalize(f - n * wp.dot(n, f))
    left = wp.cross(n, tangent)
    speed = wp.dot(car, tangent)
    if speed < 2.0:
        event[i] = -5
        return
    dt = time[tick+1] - time[tick]
    # width[m] * speed[m/s] * depth[mm] is numerically litres per second.
    expected = parcels_per_litre * width[w] * speed * s[3] * dt / float(slots)
    rng = wp.rand_init(seed, i)
    if wp.randf(rng) >= wp.min(1.0, expected):
        event[i] = -6
        return
    splash = wp.clamp((s[3] - 0.40) / 0.65, 0.0, 1.0)
    side = 1.0 - 2.0 * float(w % 2)
    outwards = side * (0.074 * wp.randf(rng) - 0.014)
    r0 = wp.randf(rng)
    r1 = wp.randf(rng)
    r2 = wp.randf(rng)
    r3 = wp.randf(rng)
    kind = int(0)
    # Coarse ejected sheets: low, compact and directed away from the car.
    diameter = 0.00115 + 0.00185*r0
    lifetime = 0.28 + 0.16*r1
    back = 0.57 + 0.39*r2
    rise = 1.05 + speed*(0.014 + 0.045*r3)
    if wp.randf(rng) < 0.46:
        # Finer droplets lose their forward velocity quickly and disperse.
        kind = 1
        diameter = 0.00022 + 0.00033*r0
        lifetime = 0.39 + 0.20*r1
        back = 0.76 + 0.22*r2
        rise = 2.1 + speed*(0.075 + 0.105*r3)
        outwards = outwards * 1.45
    lateral = outwards*speed*(1.0 + 0.40*splash)
    # Include the full hub velocity before applying the relative ejection.
    v0 = car - tangent*(back*speed) + left*lateral + n*(rise*(1.0 + 0.30*splash))
    position_out[i] = patch_position + n*0.004
    velocity_out[i] = v0
    props_out[i] = wp.vec4(time[tick] + u*dt, lifetime, diameter, s[3])
    event[i] = kind


@wp.kernel
def fly(mesh: wp.uint64, dt: float, steps: int, stride: int,
        frame_time: wp.array(dtype=float), first: wp.array(dtype=int),
        origin: wp.array(dtype=wp.vec3), launch: wp.array(dtype=wp.vec3),
        props: wp.array(dtype=wp.vec4), n_samples: wp.array(dtype=int),
        impact_age: wp.array(dtype=float), points: wp.array(dtype=wp.vec3),
        velocities: wp.array(dtype=wp.vec3)):
    # A trajectory is integrated exactly once. The camera merely samples it;
    # cuts or a skipped clock interval do not perturb the integration step.
    i = wp.tid()
    x = origin[i]
    v = launch[i]
    p = props[i]
    count = int(0)
    for step in range(steps):
        age = float(step) * dt
        if age >= p[1]:
            break
        h = wp.min(dt, p[1] - age)
        v1 = step_velocity(v, p[2], h)
        displacement = v1 * h
        length = wp.max(wp.length(displacement), 1.0e-10)
        # Swept segment instead of a z=0 floor: catches the climb and kerbs.
        ray = wp.mesh_query_ray(mesh, x, displacement / length, length)
        limit = float(1.0)
        if ray.result:
            limit = wp.clamp(ray.t / length, 0.0, 1.0)
            impact_age[i] = age + h*limit
        # Strata are strictly shorter than a camera interval. The extra
        # sentinel timestamp makes the first lookup after the last frame safe.
        sample = frame_time[first[i] + count]
        if sample <= p[0] + age + h*limit and count < stride:
            a = wp.clamp((sample - p[0] - age) / h, 0.0, 1.0)
            out = i*stride + count
            points[out] = x + a*displacement
            velocities[out] = v + a*(v1-v)
            count = count + 1
        if ray.result:
            break
        x = x + displacement
        v = v1
    n_samples[i] = count
