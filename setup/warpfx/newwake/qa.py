"""Fast offline contract tests. Not a CUDA result or an image comparison."""

from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import hashlib
import json

import numpy as np
from pxr import Usd, UsdGeom

from author import Slots, WakeMesh, Veil, Response, author, base, load, verify
from solve import (HERE, ORDER, SEED, distribute, frame_clock, load_cache, pack, patches,
                   wheel_state)


def flux():
    d = load_cache(HERE.parents[1]/"physx/demo.npz", True)
    # Deliberately dry start and heterogeneous depths on either side.
    wet = np.full((len(d["time"])-1, 1, 4), .025)
    wet[:15] = 0.
    wet[:, 0, 1] *= .40
    ledger = dict(airborne_l=wet, depth_mm=.5*(wet > 0.))
    mask = lambda x, y: .55+.025*np.sin(x-2*y)
    a = patches(d, ledger, 35000, SEED, mask)
    b = patches(d, ledger, 35000, SEED, mask)
    assert all(np.array_equal(x, y) for x, y in zip(a, b))
    source, patch = a
    assert source.min() == 60 and patch[:, 0].min() >= 0. and patch[:, 0].max() <= 1.
    packet, result = distribute(ledger, source, patch[:, 3])
    assert result["missed_intervals"] == 0 and result["max_abs_error_l"] < 1.e-8
    assert np.allclose(np.bincount(source, packet).reshape(wet.shape), wet, atol=1.e-8)
    drop = source != 200
    _, failed = distribute(ledger, source[drop], patch[drop, 3])
    assert failed["missed_intervals"] == 1
    _, tyre = wheel_state(d)
    assert np.allclose(tyre[0, :, 3], [3.725, 3.725, 0., 0.], atol=.001)
    return result


def fixture(traffic):
    t = np.arange(2719)/120.-4.
    frame, sec = frame_clock(HERE.parents[1]/"targets/cameras.csv", t, False)
    cars = np.array(ORDER[4:] if traffic else ORDER[:4])
    d = dict(time=t, car=cars, wheel=np.array(["FL", "FR", "RL", "RR"]),
             width=np.ones((len(cars), 4)))
    # Each kind alternates slots every few frames, forcing distant-ID reuse.
    # Reserve the real cut and its distinct simulation times.
    first = np.repeat(np.arange(0, 1094, 8, dtype=np.int32), 2)
    n = len(first)
    count = np.minimum(8, 1094-first)
    launch = np.tile(np.array([30., 5., 8.], np.float32), (n, 1))
    x0 = np.zeros((n, 3), np.float32)
    x0[:, 0] = np.where((first//16)%2, 713., -222.)
    x0[:, 1] = -9.0
    x0[:, 2] = 3.
    kind = (np.arange(n)%2).astype(np.uint8)
    props = np.column_stack((sec[first]-t[0]-.005, np.full(n, .55),
                             np.where(kind, .00033, .0018), np.full(n, .30))).astype(np.float32)
    flow = np.tile(np.array([88., .77, 0., .5], np.float32), (n, 1))
    normal = np.tile(np.array([0., 0., 1.], np.float32), (n, 1))
    axis = np.tile(np.array([1., 0., 0.], np.float32), (n, 1))
    age = sec[np.minimum(1093, first[:, None]+np.arange(8))]-t[0]-props[:, :1]
    p = x0[:, None, :]+age[:, :, None]*launch[:, None, :]
    v = np.broadcast_to(launch[:, None, :], p.shape)
    return pack(d, frame, sec, np.arange(n), kind, np.full(n, .0004, np.float32),
                [x0, launch, props, axis, normal, flow, np.zeros_like(flow)],
                [first, count, np.zeros(n, np.float32), p, v])


def trial(traffic, veil=None):
    data = fixture(traffic)
    with TemporaryDirectory(dir=HERE) as tmp:
        work = Path(tmp)
        file = work/"spray.usdc"
        np.savez(work/"droplets.npz", **data)
        cache = load(work/"droplets.npz", traffic, veil)
        for kind in (0, 1):
            layout = Slots(cache, kind)
            assert layout.capacity == 2
            assert np.all(layout.assignment[cache["emission_kind"] == kind] >= 0)
        opts = SimpleNamespace(out=file, traffic=traffic, filaments=3, grains=5, max_gb=.002,
                               veil=veil)
        author(cache, opts)
        report = json.loads(file.with_suffix(".film.json").read_text())
        assert verify(file, report, traffic) == report["readback_triangles_area_m2"]
        stage = Usd.Stage.Open(str(file))
        hashes = {}
        for name in ("Fan", "Mist"):
            pts = UsdGeom.Mesh.Get(stage, base(traffic)+"/"+name).GetPointsAttr()
            digest = hashlib.sha256()
            for tc in pts.GetTimeSamples():
                digest.update(np.asarray(pts.Get(tc)).tobytes())
            hashes[name] = digest.hexdigest()
            for tc in (15.5, 305.499999, 305.5, 636.25, 1032.5):
                tri = np.asarray(pts.Get(tc)).reshape(-1, 3, 3)
                assert np.max(np.ptp(tri, axis=1)) < .039
        assert report["time_samples"] == 1096 and report["texture"] is None
        assert report["root"] == base(traffic)
        if veil is not None:
            assert report["grain_opacity"] == veil.opacity
            assert report["veil_mist_response"]["all"]["sampled_packets"] == 1094
        else:
            assert "veil" not in report and report["grain_opacity"] == .94
        print("CLOCK PASS", report["root"], report["bytes"], "bytes", hashes)
        return report, hashes


def density():
    # Identical source water in two quadratures: change both the number of
    # packets per litre and the number of physical render facets per packet.
    # Compare the actual stored world-space triangles, not nominal dimensions.
    for mist in (False, True):
        areas = []
        for n, copies in ((1550, 6 if mist else 4), (900, 4 if mist else 3)):
            rng = np.random.default_rng(511)
            r = lambda *s: rng.random(s, dtype=np.float32)
            tile = lambda x: np.tile(np.array(x, dtype=np.float32), (n, 1))
            diameter = (.00016+.00034*r(n)) if mist else (.00085+.00185*r(n))
            c = dict(ids=np.arange(n), axis=tile([1, 0, 0]), normal=tile([0, 0, 1]),
                     points=tile([667, 5, 1])+r(n, 3), age=.17*r(n)+.06,
                     velocities=tile([18, .4, 4]), launch_velocity=tile([31, 4, 7]),
                     diameter_m=diameter, duration=np.full(n, .55, np.float32),
                     rand=r(n, 4), packet_l=np.full(n, .279/n, np.float32))
            mock = SimpleNamespace(mist=mist, copies=copies, vertices=copies*3,
                                   desired=0., bounded=0., live_l=0., vertices_max=0., response=None)
            tri = WakeMesh.shape(mock, c, slice(None)).reshape(-1, 3, 3)
            a, b = tri[:, 1]-tri[:, 0], tri[:, 2]-tri[:, 0]
            area = .5*np.sum(np.linalg.norm(np.cross(a, b), axis=1), dtype=float)
            edge = max(float(np.max(np.linalg.norm(x, axis=1))) for x in (a, b, b-a))
            assert edge < (.031 if mist else .039)
            assert abs(area/mock.bounded-1.) < .002 and abs(mock.live_l-.279) < 1.e-6
            areas.append(float(area/mock.live_l))
        assert abs(areas[0]/areas[1]-1.) < .02
        print("QUADRATURE PASS", "Mist" if mist else "Fan", areas, "m2/L")


def veil_test():
    v = Veil()
    speed = np.array([91., 91., 91., 91., 22., 55.], np.float32)
    depth = np.array([.05, .7, .7, .7, .7, .7], np.float32)
    h = np.array([.2, .2, 2., .2, 2., 2.], np.float32)
    aft = np.array([2., 2., 2., 24., 24., 2.], np.float32)
    ratio = v.factor(speed, depth, h, aft)
    assert np.allclose(ratio[:5], [.84, 1., .33, .33, 1.]) and .33 < ratio[5] < 1.
    n = len(h)
    tile = lambda x: np.tile(np.array(x, dtype=np.float32), (n, 1))
    age = np.full(n, .29, np.float32)
    start = tile([714., -18., 6.])
    flow = tile([0., -.78, 3.725, 1.])
    flow[:, 0] = speed
    c = dict(ids=np.arange(n), axis=tile([0, -1, 0]), normal=tile([0, 0, 1]),
             points=start+np.column_stack((np.zeros_like(h), aft+flow[:, 2]-speed*age, h)),
             age=age, velocities=tile([1., -25., 1.]), launch_velocity=tile([4., -31., 7.]),
             diameter_m=np.full(n, .00031, np.float32), duration=np.full(n, .55, np.float32),
             rand=np.random.default_rng(39).random((n, 4), dtype=np.float32),
             packet_l=np.full(n, .0003, np.float32), flow=flow, depth_mm=depth,
             launch_position=start)
    for a in c.values():
        a.setflags(write=False)
    def calc(response):
        m = SimpleNamespace(mist=True, copies=3, vertices=9, response=response, live_l=0.,
                            desired=0., bounded=0., vertices_max=0.)
        tri = WakeMesh.shape(m, c, slice(None)).reshape(n, 3, 3, 3)
        a, b = tri[:, :, 1]-tri[:, :, 0], tri[:, :, 2]-tri[:, :, 0]
        return tri.mean(axis=2, dtype=float), np.linalg.norm(np.cross(a, b), axis=2).sum(axis=1)
    before, area = calc(None)
    response = Response(v)
    after, reduced = calc(response)
    assert np.max(np.abs(before-after)) < .00008
    assert np.max(np.abs(reduced/area-ratio)) < .004
    print("LOCAL VEIL PASS", response.report())
    for traffic in (False, True):
        original, a = trial(traffic)
        changed, b = trial(traffic, v)
        assert a["Fan"] == b["Fan"] and a["Mist"] != b["Mist"]
        for key in ("frames", "time_samples", "physical_samples", "original_physical_emissions",
                    "airborne_l", "order", "root", "cut_guards", "Fan"):
            assert original[key] == changed[key]


if __name__ == "__main__":
    print("FLUX PASS", flux())
    density()
    veil_test()
