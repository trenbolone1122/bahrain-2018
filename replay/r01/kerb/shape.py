"""Static, road-fixed Turn 1 shoulder study. Metres, +d to driver's left.

Local restriction of apex/bh_track.h to the T1-T2 test corridor. No camera,
frame number, object transform, race cache or image enters the deformation.
The source control rows are from bh::detail::ctrl, U0=-644, STEP=4.
"""
import numpy as np


def require(value, why):
    if not value:
        raise ValueError(why)


CENTRE = np.array([
    (717.112, -24.063, 5.19), (714.826, -27.349, 4.92),  # s=740,744
    (712.346, -30.489, 4.73), (709.759, -33.540, 4.61),
    (707.123, -36.549, 4.58), (704.472, -39.544, 4.63),
    (701.823, -42.541, 4.75), (699.179, -45.543, 4.91),
    (696.539, -48.548, 5.10), (693.897, -51.551, 5.30),
    (691.250, -54.550, 5.51), (688.595, -57.542, 5.70),
    (685.938, -60.532, 5.86), (683.294, -63.534, 5.96),
    (680.691, -66.571, 6.01), (678.169, -69.676, 6.03),
    (675.786, -72.891, 6.04), (673.621, -76.258, 6.08),
    (671.772, -79.811, 6.14), (670.348, -83.558, 6.18),
    (669.450, -87.466, 6.21), (669.118, -91.462, 6.24),
    (669.312, -95.465, 6.29), (669.931, -99.421, 6.38),  # s=828,832
], np.float32)
EAST = np.array([[640, 2.59, .008], [680, 2.89, .0055], [706, 3., 0.]])
HILL = np.array([[12, 0., 0.], [31, -.40, -.033], [51, -1.08, -.028],
                 [74, -1.42, 0.], [135, -.45, .0323]])


def unit(v):
    return v / np.linalg.norm(v, axis=-1, keepdims=True)


def height(table, t):
    i = np.searchsorted(table[:, 0], t, side="right").clip(1, len(table)-1)
    x, a, k = table[i-1].T
    y, b, m = table[i].T
    h = y-x
    u = np.clip((t-x)/h, 0., 1.)
    v = 1.-u
    return (a*v*v*(1+2*u)+b*u*u*(3-2*u)+h*u*v*(k*v-m*u),
            6*u*v*(b-a)/h+k*v*(1-3*u)+m*u*(3*u-2))


def ground(xy):
    """bh::detail::slope for x >= 640 m and -135 <= y <= -12 m only."""
    x, y = np.asarray(xy, float).T
    require(np.all((x >= 640) & (y >= -135) & (y <= -12)), "Outside local ground")
    e, ex = height(EAST, x)
    h, hy = height(HILL, -y)
    u = np.clip((-y-12)/60., 0., 1.)
    b, by = u*u*(3-2*u), -u*(1-u)*.1
    return e + (3.-e)*b + h, np.stack((ex*(1-b), (3.-e)*by-hy), axis=1)


def road(station):
    """Return centre XY, left XY and road half-width (outer white), 744:824 m."""
    u = (np.atleast_1d(station)-740.)/4.
    i = np.floor(u).astype(int)
    require(np.all((i >= 1) & (i <= len(CENTRE)-3)), "Outside local spline")
    t, a = u-i, 1.-(u-i)
    b = np.stack((a**3, 3*t**3-6*t*t+4, -3*t**3+3*t*t+3*t+1, t**3), 1)/6.
    d = np.stack((-a*a, 3*t*t-4*t, -3*t*t+2*t+1, t*t), 1)/2.
    c = CENTRE[i[:, None]+np.arange(-1, 3)]
    p = np.einsum("ik,ikj->ij", b, c)
    x, y = unit(np.einsum("ik,ikj->ij", d, c[:, :, :2])).T
    _, slope = ground(p[:, :2])
    nx, ny, nz = unit(np.c_[-slope, np.ones(len(x))]).T
    fx, fy, fz = unit(np.c_[x, y, -ny*y/nz]).T
    left = np.stack((ny*fz-nz*fy, nz*fx-nx*fz), axis=1)
    return p[:, :2], left, p[:, 2]


def outside(s, delta=0., lift=.003):
    p, v, wl = road(s)
    xy = p + v*(wl+delta)[:, None]
    return np.c_[xy, ground(xy)[0]+lift]


def cross(a, b):
    return a[:, 0]*b[:, 1]-a[:, 1]*b[:, 0]


def station(xy):
    """Invert world XY on the local cross-sections, not a view-plane ray."""
    xy = np.asarray(xy, float)
    s = np.clip(780.-.63*(xy[:, 0]-695.)-.78*(xy[:, 1]+58.), 746., 822.)
    for _ in range(5):
        p, v, _ = road(s)
        q, w, _ = road(s+.01)
        residual = cross(xy-p, v)
        jac = (cross(xy-q, w)-residual)*100
        s = np.clip(s-residual/np.minimum(-.1, jac), 746., 822.)
    p, v, wl = road(s)
    d = ((xy-p)*v).sum(axis=1)/(v*v).sum(axis=1)-wl
    return s, d, v


# Cubic B-spline of horizontal widening. The two ends are joined with
# zero offset, zero slope and zero second derivative, not a paint cutoff.
START, STOP, STEP = 764.5, 812.5, 2.
KNOTS = np.arange(START+2*STEP, STOP-STEP, STEP)
WIDTHS = np.array([
    .035, .090, .170, .266, .360, .447, .512, .582, .648, .710, .765,
    .812, .855, .892, .919, .917, .862, .750, .580, .360, .118,
])
LIP, MAT_START, MAT_STOP, MAT_END = 753.5, 756.5, 805., 807.
# Actual s values of the nine cells of the 3 m white block, measured from
# bh::surface. Its width rises by a ninth of (1.45 - .57) per cell.
TRANSITION = np.array([801.00531, 801.36571, 801.72726, 802.09011, 802.45396,
                       802.81893, 803.18530, 803.55320, 803.92217, 804.29212])
RELIEF = np.array([.004, .012, .034, .050, .046, -.030])
SECTION = np.array([0., .10, .55, .92, 1., 1.])


def basis(s):
    u = (np.atleast_1d(s)[:, None]-KNOTS)/STEP
    a = np.abs(u)
    return np.where(a < 1., 4.-6*a*a+3*a**3, np.maximum(2-a, 0.)**3)/6.


def width(s):
    return basis(s) @ WIDTHS


def rise(s, a, b):
    u = np.clip((s-a)/(b-a), 0., 1.)
    return u*u*(3-2*u)


def old_block(s):
    return np.interp(s, TRANSITION, np.linspace(.57, 1.45, 10))


def block(s):
    """570 mm exit block opens to 1.17 m and blends into the stock 1.45 m."""
    return .57 + .60*rise(s, LIP, 766.5) + .28*rise(s, 791., TRANSITION[-1])


def old_mat(s):
    # From surface()'s wide(), local branch only. The T1 underlay is over.
    a = 2.25+1.9*rise(s, 790., 806.)
    m = 3.2*(1.-rise(s, 752., 774.))
    return .5*(a+m+np.sqrt((a-m)**2+.16*np.clip(m, 0., 1.)))


def mat(s):
    # A second turf polygon in bh_track.cpp:GREEN reaches the painted
    # runoff before the s823 belt. Return to the native boundary first.
    target = 3.03+1.51*rise(s, 763., 795.)
    native = old_mat(s)
    return native+(target-native)*rise(s, MAT_START, 764.5)*(1.-rise(s, 796., MAT_STOP))


def offset(s, d, kind):
    """Additional distance along the road cross-section, d from outer white."""
    w = width(s)
    if kind == "edge":
        return w
    if kind == "mat":
        # Inner row stays under the raised block. The outer row follows its
        # own survey; the intermediate columns interpolate between the two.
        old = old_mat(s)
        f = (d-.45)/(old-.45)
        return w*(1.-f)*(1.-rise(s, 802., MAT_END)) + (mat(s)-old)*f
    require(kind == "block", "Unexpected strip")
    # Through s764.5 leave the first 313.5 mm (three inner vertices)
    # stationary, not just the nominal white. Then carry the entire section.
    a = rise(s, START, 778.)
    return w + (block(s)/old_block(s)-1.) * (
        a*d + (1.-a)*np.maximum(d-.3135, 0.)/.45)


def warp(points, normals, s, d, left, kind):
    """Transport true relief. Apply the inverse transpose to block normals."""
    p = np.asarray(points, float)
    xy = p[:, :2]
    relocated = (xy+left*offset(s, d, kind)[:, None]).astype(np.float32)
    z0, g0 = ground(xy)
    z1, g1 = ground(relocated)
    shifted = np.c_[relocated, z1+(p[:, 2]-z0)].astype(np.float32)
    if kind != "block":
        return shifted, unit(np.c_[-g1, np.ones(len(s))]).astype(np.float32)
    # F(s,d) = centre(s) + left(s) * (wl(s) + d). Differentiate both
    # parametrisations; n' dot F'_i == n dot F_i in local height coordinates.
    def tangent(t):
        q, v, wl = road(t)
        base = q+v*(wl+d)[:, None]
        return base, base+v*offset(t, d, kind)[:, None]
    a, b = tangent(s+.005)
    c, e = tangent(s-.005)
    old = (a-c)*100.
    new = (b-e)*100.
    slope = (offset(s, d+.0005, kind)-offset(s, d-.0005, kind))*1000.
    side = left*(1.+slope)[:, None]
    determinant = cross(new, side)
    require(np.min(determinant) > .55, "Folded kerb")
    nz = normals[:, 2:]
    flat = normals[:, :2]+nz*g0
    u = (old*flat).sum(1)
    v = (left*flat).sum(1)
    dual = np.stack((u*side[:, 1]-v*new[:, 1], v*new[:, 0]-u*side[:, 0]), 1)
    n = unit(np.c_[dual/determinant[:, None]-nz*g1, nz])
    return shifted, n.astype(np.float32)
