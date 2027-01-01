"""Small CPU-side regression checks for cache interpretation and USD export.

The flat-road oracle here is not Warp and cannot certify GPU execution.
Use smoke.py and spray.py --device cuda:0 for that evidence.
"""

import argparse
from pathlib import Path

import numpy as np
from pxr import Usd

from contact import assess, frame_clock, load_cache, probe_centres
from mesh import BASE, NAMES, as_layer, verify
from smoke import reference
from spray import patch_samples, water_function


def contacts(d):
    c, r = probe_centres(d)
    flat = c.copy()
    flat[..., 2] = 0
    n = np.zeros_like(c)
    n[..., 2] = 1
    gap = c[..., 2] - r
    face = np.zeros_like(gap, dtype=np.int32)

    def run():
        return assess(d, np.array([0], np.uint8), face, flat, n, gap)[0]

    base = run()
    assert base["status"] == "PASS", base
    # Deliberately plant errors, including one on the last cache sample and
    # one on an unloaded wheel that must not generate a floating flag.
    gap[1:22, 0, 0] = .05
    gap[-22:, 0, 1] = -.05
    face[1:22, 0, 2] = -1
    gap[1:22, 0, 3] = .05
    d["loaded"][1:22, 0, 3] = False
    d["wheel_speed"][240:265, 0, 0] *= .5
    failures = run()["persistent"]
    assert {(item["wheel"], item["error"]) for item in failures} == {
        ("44/FL", "floating_m"), ("44/FR", "penetration_m"),
        ("44/RL", "missed_road"), ("44/FL", "slip_fraction")}
    print("Flat oracle PASS:", base["ray_count"], "rays; seeded failures correctly localized")


def inputs(d, args):
    noise = np.random.Generator(np.random.PCG64(20180408)).random((1024, 4), dtype=np.float32)
    p, v, hits = reference(noise)
    assert np.count_nonzero(hits) == 375 and np.all(p[:, 2] >= 0) and np.all(v[hits > 0] == 0)
    a = patch_samples(d, 3, 20180408, None)
    b = patch_samples(d, 3, 20180408, None)
    assert np.array_equal(a, b) and np.any(a[:, 3] > 0) and np.any(a[:, 3] == 0)
    assert np.all(np.diff(a[:, 0].reshape(-1, 3), axis=1) > 0)
    assert np.all(patch_samples(d, 2, 20180408, lambda x, y: 0.)[:, 3] == 0)
    if args.water.is_file():
        water = water_function(args.water)
        assert water(351., -27.) == 0
        assert 0 < water(120., 2.09) < water(120., 2.91) < water(-224., -1.50)
    if args.cameras.is_file():
        f, t = frame_clock(args.cameras, np.array([-4., 18.65]), False)
        assert np.array_equal(f, np.arange(1094))
        assert np.allclose(t[[0, 305, 306, -1]], [-3.35, 2.75, 2.88, 18.62])
    print("Inputs PASS: repeatability, substep emission, dry gate and clock")


def topology():
    # Test only: a large position jump at a cut, two fully empty frames, then
    # slot reuse by different physical IDs. Neither transition may draw a line.
    data = dict(frame=np.arange(304, 311), fps=50,
                t=np.array([2.73, 2.75, 2.88, 2.90, 2.92, 2.94, 2.96]),
                ids=np.array([8,10,8,10,8,10,9,11,9,11]), kind=np.tile([0,1], 5),
                widths=np.full(10, .04, np.float32), offsets=np.array([0,2,4,6,6,6,8,10]),
                velocities=np.tile(np.array([1.,0.,0.], np.float32), (10,1)),
                points=np.array([[x,5.,.2] for x in [1.,1.,2.,2.,50.,50.,80.,80.,81.,81.]],
                                np.float32))
    for use_points in (False, True):
        s = Usd.Stage.CreateInMemory()
        options = argparse.Namespace(scale=1., fraction=1., stretch=.0013,
                                     fan_opacity=.68, mist_opacity=.105, points=use_points)
        info = as_layer(s, data, options)
        verify(s, info)
        assert info["cut_guard_after_frames"] == [305]
        for label in NAMES:
            attr = s.GetPrimAtPath(BASE+"/"+label).GetAttribute("points")
            assert abs(np.mean(np.asarray(attr.Get(305.2))[:, 0]) - 2.004) < 1.e-4
            assert abs(np.mean(np.asarray(attr.Get(305.8))[:, 0]) - 49.996) < 1.e-4
            if not use_points:
                p = np.asarray(attr.Get(307.5))
                assert p.shape == (6, 3) and np.max(np.abs(p - p[0])) == 0
    print("USD PASS: Mesh, Points, material bindings, cut isolation and recycled slots")


def inspect_demo(layer, d):
    s = Usd.Stage.Open(str(layer))
    assert s and s.GetTimeCodesPerSecond() == 50
    for frame in (100, 120):
        tick = np.argmin(abs(d["time"]-frame/50))
        hub = d["wheel_pos"][tick, 0].copy()
        hub[:, 2] -= d["radius"][0]
        live = []
        for name in NAMES:
            vertices = s.GetPrimAtPath(BASE+"/"+name).GetAttribute("points").Get(float(frame))
            v = np.asarray(vertices).reshape(-1, 6, 3)
            active = np.linalg.norm(v[:, 0] - v[:, 1], axis=1) > 1.e-6
            assert active.any()
            live.append(v[active].mean(axis=1))
        p = np.concatenate(live, axis=0)
        dist = np.linalg.norm(p[None, :, :] - hub[:, None, :], axis=2).min(axis=1)
        assert dist.max() < .6 and p[:, 2].min() > -.001
        print("Demo frame", frame, "fan/mist", [len(a) for a in live],
              "nearest spray m", dist.round(3).tolist())


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--demo", type=Path, default=Path("setup/physx/demo.npz"))
    ap.add_argument("--layer", type=Path, help="optional actual demo spray.usdc to reopen")
    ap.add_argument("--cameras", type=Path, default=Path("setup/targets/cameras.csv"))
    ap.add_argument("--water", type=Path, default=Path("replay/r01/track/water.py"))
    args = ap.parse_args()
    cache = load_cache(args.demo, True)
    inputs(cache, args)
    topology()
    if args.layer:
        inspect_demo(args.layer, cache)
    contacts(cache)
