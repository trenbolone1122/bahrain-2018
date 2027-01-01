"""One water field for the Sakhir material and Warp's contact-patch emitters.

All XY values are metres in the unshifted bh_track.h frame. Depth is an
authored, stationary wet-replay condition in mm, not a rain or grip forecast.
No scene, cache, USD or image library is needed to query the function.
"""
from pathlib import Path
import struct
import zlib

import numpy as np


# Isotropic horizontal texels; the depth atlas is ancillary, not geometry.
BOUNDS = (-448.0, -352.0, 832.0, 32.0)  # west, south, east, north
RESOLUTION = (8192, 2458)

# Approximate traffic-polished groove from bh_surface.cpp::racingLine and
# bh_track.h::road. The approach is parameterised on the diagonal x-y through
# the apex, then on -y to avoid an overhang on the Turn 2 exit.
_IN = np.array([
    (-480, -41), (-400, -8), (-328, 4.9), (-153, 4.1), (80, 2.9),
    (300, 2.9), (500, 4.1), (599, 6.0), (664, 5.95), (682, 5.25),
    (700, 4.55), (704, 3.18), (708, .55), (711, -3.0), (713.7, -7.6),
    (715.0, -11.0), (715.8, -15.2), (715.9, -19.0), (715.1, -23.0),
])
_OUT = np.array([
    (715.0, -11.0), (715.8, -15.2), (715.9, -19.0), (715.1, -23.0),
    (713.2, -28.4), (710.6, -33.1), (705.4, -39.5), (698.5, -47.0),
    (686.5, -59.5), (679.9, -70.7), (675.6, -80.3), (673.6, -90.5),
    (674.1, -104), (681.7, -133), (691.6, -165), (697.5, -195),
    (700, -230), (698.5, -266), (690, -320), (685, -355),
])


def _curve(along, across):
    return along, across, 1 / np.sqrt(1 + np.gradient(across, along) ** 2)


_APPROACH = _curve(_IN[:, 0] - _IN[:, 1], _IN[:, 0] + _IN[:, 1])
_EXIT = _curve(-_OUT[:, 1], _OUT[:, 0])

# Centre, half lengths, local slope and excess film in mm. These authored
# hollows follow the level grid, the edges of the climb and the low ground
# at the foot of Turn 2. They are not measurements from the dry footage.
_HOLLOWS = (
    (-224, -1.50, 7.0, .93, -.02, .54),
    (-136,  3.10, 4.0, .76,  .02, .66),
    ( -43, -2.30, 6.5, .68,  .04, .76),
    (  64,  5.25, 8.5, .97, -.06, .59),
    ( 203, -1.85, 6.8, .96, -.04, .71),
    ( 298,  2.30, 7.9, 1.3,  .01, .80),
    ( 315, -2.80, 5.5, .79, -.06, .65),
    ( 474, -6.45, 4.4, .73, -.06, .49),
    ( 538, -6.0,  7.6, .98, -.04, .67),
    ( 615,  6.15, 5.3, .83, -.03, .48),
    ( 652, -3.55, 5.1, .90,  .04, .49),
    ( 701, -3.45, 3.3, .94, -.23, .38),
    ( 719, -17.0, 1.2, 3.1,  .05, .56),
    ( 682, -69.5, 4.1, 1.3, 1.15, .82),
    ( 679, -74.3, 2.9, 1.4, 1.25, .64),
    ( 671, -83.5, 1.5, 2.5,  .34, .73),
)


def _smooth(t):
    t = np.clip(t, 0, 1)
    return t * t * (3 - 2 * t)


def _offset(s, d, curve):
    u, c, gain = curve
    return (d - np.interp(s, u, c)) * np.interp(s, u, gain)


def depth_mm(x, y):
    """Return mm of available water at broadcastable scalar or array XY."""
    x, y = np.broadcast_arrays(np.asarray(x, np.float32), np.asarray(y, np.float32))
    # Low-amplitude directional aggregate, long paver marks and smaller ripples.
    sin = np.sin
    ripple = sin(.18*x + 2.7*y) + .40*sin(1.13*x - 4.2*y)
    film = (.338 + .037*sin(.033*x + .49*y + .62*sin(.16*y))
            + .034*sin(.102*x - 1.08*y) + .024*ripple
            + .018*sin(1.16*x + .67*y + .82*ripple))
    # Two partially drained wheel grooves, NOT the four cars' simulated paths.
    f = _smooth((-y - 13.5) / 4.8)
    d = (1 - f) * _offset(x-y, x+y, _APPROACH) / np.sqrt(2.)
    d += f * _offset(-y, x, _EXIT)
    d += .046*sin(.148*x - .093*y) + .021*sin(.43*x + .21*y)
    drained = np.exp(-.5 * ((np.abs(d) - .81) / .263) ** 2)
    # Slightly warped pool rims keep the reflected banks from forming ellipses.
    pools = np.zeros_like(x)
    if x.size:
        xmin, xmax, ymin, ymax = x.min(), x.max(), y.min(), y.max()
        for a, b, w, h, slope, amount in _HOLLOWS:
            reach = 6 * (h + w*abs(slope)) + .13
            if xmax < a-6*w or xmin > a+6*w or ymax < b-reach or ymin > b+reach:
                continue
            dx = x - a
            dy = y - b - slope*dx + .09*ripple
            radius = (dx/w) ** 2 + (dy/h) ** 2
            pools += np.where(radius < 36, amount * np.exp(-.60 * radius * (1 + .095*ripple)), 0.)
    wet = (film + pools) * (1 - .675 * drained)
    # The enclosed pit garages, never the racing lane, are completely dry.
    shelter = (_smooth((x-22) / 3) * _smooth((365-x) / 3)
               * _smooth((-y-23) / 2) * _smooth((y+44) / 2))
    result = np.asarray(np.clip(wet * (1 - shelter), 0., 1.25), dtype=np.float32)
    return float(result) if result.ndim == 0 else result


def wet_uv(xy):
    """USD st1 coordinates. Source images put the north edge in row zero."""
    x0, y0, x1, y1 = BOUNDS
    return np.asarray((xy - (x0, y0)) / (x1-x0, y1-y0), dtype=np.float32)


def controls(depth):
    """RGB = substrate roughness, coat weight, film roughness, all linear."""
    d = np.asarray(depth)
    coat = .94 * (1 - np.exp(-7.5*d))
    base_r = .112 + .179*np.exp(-2.75*d) + .54*np.exp(-12*d)
    film_r = .041 + .197*np.exp(-3.17*d) + .165*np.exp(-16*d)
    return np.stack((base_r, coat, film_r), axis=-1)


def png(path, pixels):
    """Write top-to-bottom RGB8 or grayscale16 scanlines; NumPy + stdlib."""
    height, width = pixels.shape[:2]
    grey = pixels.ndim == 2
    if not ((grey and pixels.dtype == '>u2') or
            (not grey and pixels.shape[2] == 3 and pixels.dtype == np.uint8)):
        raise TypeError("PNG needs big-endian uint16 grey or uint8 RGB")
    path = Path(path)
    with path.open("wb") as out:
        def chunk(tag, data):
            out.write(struct.pack(">I", len(data)))
            out.write(tag)
            out.write(data)
            out.write(struct.pack(">I", zlib.crc32(data, zlib.crc32(tag))))
        out.write(b"\x89PNG\r\n\x1a\n")
        chunk(b"IHDR", struct.pack(">2I5B", width, height, 16 if grey else 8,
                                  0 if grey else 2, 0, 0, 0))
        codec = zlib.compressobj(4)
        for row in pixels:
            data = codec.compress(b"\0" + row.tobytes())
            if data:
                chunk(b"IDAT", data)
        chunk(b"IDAT", codec.flush())
        chunk(b"IEND", b"")


def bake(folder, resolution=RESOLUTION):
    """Serialize the depth atlas (micrometres) and the related linear data map."""
    folder = Path(folder)
    folder.mkdir(exist_ok=True, parents=True)
    w, h = resolution
    x0, y0, x1, y1 = BOUNDS
    x = x0 + (np.arange(w, dtype=np.float32) + .5) * ((x1-x0)/w)
    y = y1 - (np.arange(h, dtype=np.float32) + .5) * ((y1-y0)/h)
    depth = np.empty((h, w), dtype=">u2")
    control = np.empty((h, w, 3), dtype=np.uint8)
    for start in range(0, h, 32):
        rows = slice(start, start + 32)
        z = depth_mm(x[None, :], y[rows, None])
        depth[rows] = np.rint(1000*z)
        control[rows] = np.rint(255 * controls(z))
    png(folder / "Sakhir_depth_um.png", depth)
    png(folder / "Sakhir_film.png", control)
    return {"bounds_xy_m": list(BOUNDS), "resolution": [w, h],
            "mask_format": "uint16 micrometres", "film_rgb": [
                "roughness", "clearcoat", "clearcoatRoughness"],
            "min_mm": int(depth.min()) / 1000, "max_mm": int(depth.max()) / 1000}
