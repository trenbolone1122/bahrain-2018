"""Unshifted road profile on the T3-T4 climb. All units are metres.

Local restriction of apex/bh_track.h::detail::ctrl and HILL. The location,
grade and +d (driver's left) convention are those of the original geometry.
This is bundled here because the standard replay worker has no apex headers.
"""
import numpy as np


CTRL = np.asarray([
    (696.824, -257.697, 6.45, 6.49), (696.223, -261.652, 6.46, 6.51),  # 996
    (695.622, -265.606, 6.47, 6.52), (695.019, -269.561, 6.49, 6.54),  # 1004
    (694.417, -273.515, 6.50, 6.55), (693.815, -277.470, 6.52, 6.56),  # 1012
    (693.214, -281.424, 6.54, 6.57), (692.614, -285.379, 6.55, 6.59),  # 1020
    (692.015, -289.334, 6.57, 6.60), (691.416, -293.289, 6.58, 6.61),  # 1028
    (690.819, -297.244, 6.60, 6.62), (690.222, -301.199, 6.62, 6.63),  # 1036
    (689.625, -305.154, 6.63, 6.64), (689.029, -309.110, 6.65, 6.66),  # 1044
    (688.434, -313.065, 6.67, 6.67), (687.838, -317.021, 6.68, 6.68),  # 1052
    (687.244, -320.976, 6.70, 6.69), (686.649, -324.932, 6.72, 6.70),  # 1060
    (686.055, -328.887, 6.73, 6.71), (685.461, -332.843, 6.75, 6.73),  # 1068
    (684.867, -336.799, 6.76, 6.74), (684.273, -340.754, 6.78, 6.75),  # 1076
    (683.679, -344.710, 6.80, 6.76), (683.085, -348.665, 6.81, 6.77),  # 1084
    (682.491, -352.621, 6.83, 6.78), (681.896, -356.577, 6.85, 6.80),  # 1092
    (681.302, -360.532, 6.86, 6.81), (680.708, -364.488, 6.88, 6.82),  # 1100
    (680.114, -368.444, 6.90, 6.83), (679.519, -372.399, 6.91, 6.84),  # 1108
    (678.925, -376.355, 6.93, 6.86), (678.330, -380.310, 6.94, 6.87),  # 1116
    (677.736, -384.266, 6.96, 6.88), (677.141, -388.221, 6.98, 6.89),  # 1124
    (676.546, -392.177, 6.99, 6.90), (675.952, -396.133, 7.01, 6.92),  # 1132
    (675.357, -400.088, 7.03, 6.93), (674.762, -404.044, 7.04, 6.94),  # 1140
    (674.167, -407.999, 7.06, 6.95), (673.572, -411.955, 7.07, 6.96),  # 1148
    (672.977, -415.910, 7.09, 6.97), (672.382, -419.866, 7.11, 6.99),  # 1156
    (671.787, -423.821, 7.12, 7.00), (671.192, -427.777, 7.14, 7.01),  # 1164
    (670.597, -431.732, 7.16, 7.02), (670.002, -435.687, 7.17, 7.03),  # 1172
    (669.406, -439.643, 7.19, 7.05), (668.811, -443.598, 7.20, 7.06),  # 1180
    (668.216, -447.554, 7.22, 7.07), (667.620, -451.509, 7.24, 7.08),  # 1188
    (667.025, -455.465, 7.25, 7.09), (666.429, -459.420, 7.27, 7.11),  # 1196
    (665.834, -463.376, 7.28, 7.12), (665.238, -467.331, 7.30, 7.13),  # 1204
    (664.643, -471.286, 7.32, 7.14), (664.047, -475.242, 7.33, 7.15),  # 1212
    (663.452, -479.197, 7.35, 7.17), (662.856, -483.153, 7.37, 7.18),  # 1220
    (662.261, -487.108, 7.38, 7.19), (661.665, -491.064, 7.40, 7.20),  # 1228
    (661.069, -495.019, 7.41, 7.21), (660.474, -498.974, 7.43, 7.22),  # 1236
    (659.878, -502.930, 7.45, 7.24), (659.282, -506.885, 7.46, 7.25),  # 1244
    (658.687, -510.840, 7.48, 7.26), (658.091, -514.796, 7.50, 7.27),  # 1252
    (657.495, -518.751, 7.51, 7.28), (656.900, -522.707, 7.53, 7.30),  # 1260
    (656.304, -526.662, 7.54, 7.31), (655.708, -530.617, 7.56, 7.32),  # 1268
    (655.112, -534.573, 7.58, 7.33), (654.517, -538.528, 7.59, 7.34),  # 1276
    (653.921, -542.484, 7.61, 7.36), (653.325, -546.439, 7.63, 7.37),  # 1284
    (652.730, -550.394, 7.64, 7.38), (652.134, -554.350, 7.66, 7.39),  # 1292
    (651.538, -558.305, 7.67, 7.40), (650.943, -562.261, 7.69, 7.41),  # 1300
    (650.347, -566.216, 7.71, 7.43), (649.751, -570.171, 7.72, 7.44),  # 1308
    (649.156, -574.127, 7.74, 7.45), (648.560, -578.082, 7.76, 7.46),  # 1316
    (647.964, -582.038, 7.77, 7.47), (647.369, -585.993, 7.79, 7.49),  # 1324
    (646.773, -589.948, 7.80, 7.50), (646.178, -593.904, 7.82, 7.51),  # 1332
    (645.582, -597.859, 7.84, 7.52), (644.987, -601.815, 7.85, 7.53),  # 1340
    (644.391, -605.770, 7.87, 7.55), (643.796, -609.726, 7.89, 7.56),  # 1348
    (643.201, -613.681, 7.90, 7.57), (642.605, -617.637, 7.92, 7.58),  # 1356
    (642.010, -621.592, 7.93, 7.59), (641.415, -625.547, 7.95, 7.60),  # 1364
    (640.820, -629.503, 7.97, 7.62), (640.224, -633.458, 7.98, 7.63),  # 1372
], dtype=np.float32).astype(float)
HILL = np.array([(135, -.45, .0323), (298, 4.815, .0323), (322, 5.43, .0193),
                 (590, 10.602, .0193), (700, 12.60, .0190)])


def ground(xy):
    """Height and dZ/d(-Y) on the portion with the full hill contribution."""
    x, q = xy[..., 0], -xy[..., 1]
    if x.min() < 620 or q.min() < HILL[0, 0] or q.max() > HILL[-1, 0]:
        raise ValueError("Off the climb")
    i = np.searchsorted(HILL[:, 0], q, side="left").clip(1, len(HILL)-1)
    a, z0, k0 = np.moveaxis(HILL[i-1], -1, 0)
    b, z1, k1 = np.moveaxis(HILL[i], -1, 0)
    h = b-a
    u = (q-a)/h
    v = 1-u
    z = z0*v*v*(1+2*u) + z1*u*u*(3-2*u) + h*u*v*(k0*v-k1*u)
    k = 6*u*v*(z1-z0)/h + k0*v*(1-3*u) + k1*u*(3*u-2)
    return z + 3., k


def road(s):
    """Cubic B-spline; return centre XY, unit left axis XY, and the half widths."""
    q = (np.asarray(s, dtype=float)-996)/4.
    i = np.floor(q).astype(int)
    if i.min() < 1 or i.max() > len(CTRL)-3:
        raise ValueError("Missing climb control points")
    t = q-i
    a = 1.-t
    b = np.stack((a**3, 3*t**3-6*t*t+4, -3*t**3+3*t*t+3*t+1, t**3), -1)/6
    d = np.stack((-a*a, 3*t*t-4*t, -3*t*t+2*t+1, t*t), -1)/2
    points = CTRL[i[..., None]+np.arange(-1, 3)]
    c = (b[..., None]*points).sum(-2)
    xy = c[..., :2]
    slope = ground(xy)[1]
    df = (d[..., None]*points[..., :2]).sum(-2)
    dx, dy = np.moveaxis(df/np.linalg.norm(df, axis=-1, keepdims=True), -1, 0)
    # left = cross(normal, tangent), not the perpendicular of the flat spline.
    up = 1./np.sqrt(1.+slope*slope)
    forward = 1./np.sqrt(1.+(dy*slope)**2)
    left = np.stack((-dy*forward/up, dx*forward*up), -1)
    return xy, left, c[..., 2], c[..., 3]


def smooth(t):
    v = np.clip(t, 0., 1.)
    return v*v*(3.-2.*v)


def stripe(s, side):
    """Inner and outer offsets, measured outwards from the old outer edge."""
    # The original bh_surface.cpp edge widths are .13 at +d and .22 at -d.
    ramp = smooth((s-1010.)/25.) * smooth((1360.-s)/24.)
    old = .13 if side == 1 else .22
    width = old + ((.24 if side == 1 else .22)-old)*ramp
    # Broad, smooth offsets measured along the climb. Do not fit the local
    # inter-frame jitter or expand the pigment to the edges of lens blur.
    if side == 1:
        shift = .126 - .036*smooth((s-1050.)/63.) + .053*smooth((s-1140.)/108.)
    else:
        shift = .126 + .034*smooth((s-1080.)/62.)
    centre = -.5*old + shift*ramp
    return centre - .5*width, centre + .5*width


def lattice(x, y):
    """bh_track.cpp::noise, centred about 0 and with the same uint32 hash."""
    def corner(i, j):
        a = i.astype(np.uint32)*np.uint32(374761393) + j.astype(np.uint32)*np.uint32(668265263)
        a = (a ^ (a >> np.uint32(13)))*np.uint32(1274126177)
        return ((a ^ (a >> np.uint32(16))) & np.uint32(0xffffff)).astype(float)*(2./16777216.)-1.
    i, j = np.floor(x), np.floor(y)
    u, v = smooth(x-i), smooth(y-j)
    return (((1.-u)*corner(i, j) + u*corner(i+1, j))*(1.-v)
            + ((1.-u)*corner(i, j+1) + u*corner(i+1, j+1))*v)


def g(x, radius):
    return np.exp(-.5*(x/radius)**2)


def crossings(s, d, wear=0.):
    # Broad shadow-like bands, distinct from the two longitudinal sealants.
    # Their actual origin is not established. Represent the observed low
    # contrast as diffuse variation, not a physical step, light or hard seam.
    t = s + 1.85*d
    offset = 3.*smooth((d-5.)/4.)
    if wear:
        # Additional curvature at the +d shoulder. Apply this same station
        # map to the three pigments, including the strip of white in between.
        offset += wear*(4.*smooth((d-5.8)/2.1)-offset)
    return g(t-1111.5-offset, 1.08+.86*wear), g(t-1124.5, 1.26+.79*wear)


def broad(s, d):
    # Graded bands across the adjoining shoulder deposits and the binder.
    # Width and the relative falloff vary across the full road, so these
    # are neither constant-width bars nor a repeating raised road joint.
    near = s+1.35*d
    middle = 1218. + 9.*smooth((d+5.)/7.)
    return (g(s-1184.+1.51*d, 4.7), g(near-middle, 6.8),
            g(near-1272., 7.6)*smooth((d+1.)/6.))


def asphalt(s, d, wl, wr, wear=0.):
    """Source three-paver lay, rubber groove, day joints and individual scuffs.

    Returns a ratio to bh::ASPHALT_TINT; it selects unmodified source
    material bindings with their own albedo, normal, dry binder and wet film.
    """
    # Original roadTone components (metres); reinstate contrast on the long
    # paver bands, not by adding pixel noise to the original 8 m stone tile.
    tone = (1. + .072*lattice(s/8+40, d/1.9+7) + .052*lattice(s/4+90, d/1.25+31)
            + .036*lattice(s/1.7+60, d/.75+13) + .040*lattice(s/55+9, d/1.4+3))
    lateral = (d+wr)/(wl+wr)*3.
    tone += np.where(lateral < 1, -.018, np.where(lateral < 2, .026, -.023))
    tone += .062*lattice(s/65+39, d/.39+16) + .044*lattice(s/27+61, d/.19+85)
    if wear:
        # Weathered patches in metres, not additional high-frequency grain.
        patch = .077*lattice(s/10.+83., d/.76+31.) + .056*lattice(s/3.6, d/2.1+37.)
        tone += wear*patch
    # bh_surface.cpp::rubber: the S5 line and 1.60 m wheel spacing, including
    # the weak polished centre between the two narrower tyre grooves.
    line = 2. + 2.25*smooth((s-1010)/90.) + 1.75*smooth((s-1100)/350.)
    e = d-line
    wob = .06*lattice(s/31., np.zeros_like(d))
    groove = .30+.17*wear
    rubber = (.52*g(e, 1.55+.28*wear) + .40*(g(e-.8-wob,groove) + g(e+.8-wob,groove)))
    rubber *= (.19+.06*wear + .054*lattice(s/46+5, d/.16) + .036*lattice(s/9+6, d/.55))
    if wear:
        rubber += wear*(.16*g(s-1091., 17.)*g(d-5., 1.64) +
                        .07*g(s-1212., 84.)*smooth((d-2.2)/4.1))
    tone *= 1.-rubber*smooth((np.minimum(wl-d, wr+d)-.24)/.35)
    # Long transverse shifts of colour where adjacent loads meet. The two
    # core crossing marks are narrower than the diffuse surrounding band.
    first, second = crossings(s, d, wear)
    tone *= 1. - (.235+.19*wear-(.16+.124*wear)*smooth((d+5.)/10.))*first - (.275+.173*wear)*second
    base = 1. - .092*g(s-1184+1.55*d, 4.2) - .11*g(s-1234+1.65*d, 5.)
    if wear:
        a, b, c = broad(s, d)
        right = smooth((d+2.)/8.)
        base += wear*(1. - (.083+.076*right)*a - (.167+.185*right)*b - .204*c - base)
    tone *= base
    tone *= 1. - .072*g(s-1152+.62*d,3.) + .051*g(s-1211+1.15*d,6.)
    # Distinct pairs of worn lines and dark patches, soft-edged and fixed to
    # road station. Widths vary over the deposit instead of straight dashes.
    for a, b, length, radius, strength, drift in (
        (1073., -5.10, 1.3, .10, .50, .016), (1072., -3.80, 1.5, .11, .46, -.02),
        (1092., -1.40, 1.4, .10, .47, .01), (1143., .08, 1.5, .084, .58, .0),
        (1140., 1.53, 1.45, .077, .50, .0), (1155., .05, 21., .125, .11, -.004),
        (1153., 1.58, 22., .11, .12, -.003), (1215., -2.72, 32., .13, .09, .005),
        (1216., -1.16, 32., .14, .11, .005), (1246., 4.7, 29., .17, .11, -.012)):
        tone *= 1. - (1.+.23*wear)*strength*g(s-a, length*(1.+.37*wear))*g(
            d-b-(s-a)*drift, radius*(1.+.39*wear))
    return np.clip(tone, .34, 1.15)


def sand(s, d, offset, wear=0.):
    """Light mineral grain on the two runoffs, grading and shallow tyre ruts."""
    tone = (1. + .069*lattice(s/10., d/3.5) + .035*lattice(s/4., d/1.2)
            + .024*lattice(s/22., d/.75))
    first, second = crossings(s, d, wear)
    if wear:
        # The darker -d shoulder and swept heaps extend well outside the
        # racing lane. Grading is correlated over several metres at a time.
        tone += wear*(.10*lattice(s/9., d/1.8+12.) + .065*lattice(s/3.1, d/.95+38.)
                      + .04*lattice(s/24.+50., d/.6+69.) - .145*smooth((-d-6.)/1.8))
        tone *= 1.-wear*(.11*g(s-1089., 18.) + .09*g(offset-.36, .19) +
                        .053*g(offset-1.74, .28)*g(s-1190., 58.))
    tone *= 1. - (.59+.137*wear+.115*lattice(s/2, d/.8))*first - (.225+.135*wear)*second
    base = 1. - .14*g(s-1184+1.55*d, 4.7) - .18*g(s-1234+1.65*d, 4.4)
    if wear:
        a, b, c = broad(s, d)
        base += wear*(1. - .232*a - .37*b - .228*c - base)
    tone *= base
    r = offset - (.56+.025*(s-1045.) + .00034*(s-1045.)**2)
    tone *= 1. - (1.+.51*wear)*(.13*g(r,.095+.046*wear)+.11*g(r-1.65,.12+.052*wear))*g(s-1080.,26.)
    return np.clip(tone, .28, 1.12)


def worn_edge(s, side, wear):
    """Edge drift and shallow loss, tapered to zero at both physical ends."""
    inner, outer = stripe(s, side)
    phase = np.full_like(s, 55.+side)
    fade = wear*smooth((s-1010.)/25.)*smooth((1360.-s)/24.)
    shift = .007*lattice(s/1.6, phase)+.003*lattice(s/4.7, phase+5.)
    a = .005*lattice(s/.79, phase+17.)
    b = .006*lattice(s/.92, phase+31.)
    return inner+fade*(shift+a), outer+fade*(shift+b)


def pigment(s, d, edge, wear):
    """Paint fraction. edge is one on each eroded lip, zero in the core."""
    first, second = crossings(s, d, wear)
    a, b, c = broad(s, d)
    deposits = .408*first + .326*second + .145*a + .235*b + .133*c
    cuts = smooth((lattice(s/2.4, d/.23+14.)-.24)/.50)
    lip = .106+.078*lattice(s/1.05, d/.13+18.) + .143*cuts
    loss = .059*cuts + edge*lip
    return np.clip(1.-wear*(deposits+loss), .34, 1.)
