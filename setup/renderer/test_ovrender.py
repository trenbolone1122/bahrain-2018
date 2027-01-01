"""CPU contract tests only. No renderer is initialized or simulated as passing."""
from __future__ import annotations

import contextlib
import io
from pathlib import Path
from types import SimpleNamespace
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np
from PIL import Image

if __package__:
    from . import ovrender as r
else:
    import ovrender as r


HERE = Path(__file__).resolve().parent


def scratch():
    return TemporaryDirectory(dir=HERE)


class Timing(unittest.TestCase):
    def test_ranges(self):
        self.assertEqual(r.frame_list("0,50,60:66:2"), [0, 50, 60, 62, 64])
        for invalid in ("2:2", "2:4,3", "-1", "1:3:0"):
            with self.assertRaises(ValueError):
                r.frame_list(invalid)

    def test_never_use_race_seconds_as_usd_time(self):
        timeline = HERE.parent / "targets" / "cameras.csv"
        if not timeline.exists():
            self.skipTest("Export setup/targets/cameras.csv to verify the race timeline")
        shots = r.sampling_plan("0:1094", 50, 3, timeline=timeline)
        self.assertEqual([f for f, _, cut, _ in shots if cut], [0, 306, 492, 720, 960])
        np.testing.assert_allclose(shots[0][-1], [-0.003, 0, 0.003], atol=1e-10)
        for index, _, _, samples in shots:
            self.assertAlmostEqual(float(np.mean(samples)) * 50, index)
            self.assertLess((index - 0.5) / 50, samples[0])
            self.assertLess(samples[-1], (index + 0.5) / 50)
        self.assertAlmostEqual(shots[306][-1][1], 6.12)
        self.assertAlmostEqual(shots[-1][-1][1], 21.86)

    def test_skips_rewind_and_zero_shutter(self):
        plan = r.sampling_plan("20,21,1,2,9", 50, 5, shutter=0.0)
        self.assertEqual([v[2] for v in plan], [True, False, True, False, True])
        self.assertTrue(all(len(v[-1]) == 1 for v in plan))
        for t in (-0.001, 0.0201, float("nan")):
            with self.assertRaises(ValueError):
                r.sampling_plan("0", 50, 3, shutter=t)


class Pixels(unittest.TestCase):
    def test_copy_before_unmap(self):
        class Mapping(np.ndarray):
            def unmap(self):
                self.fill(-1)

        src = np.full((3, 4, 4), 2.5, np.float16).view(Mapping)
        frame = SimpleNamespace(render_vars={
            r.PRODUCT + "/HdrColor": SimpleNamespace(map=lambda device: src)})
        copy = r.map_array(SimpleNamespace(Device=SimpleNamespace(CPU=0)), frame, "HdrColor")
        self.assertTrue((src == -1).all())
        self.assertTrue((copy == 2.5).all())

    def test_linear_average_before_display(self):
        calls = []

        def sample(t, cut):
            calls.append((t, cut))
            return np.full((2, 3, 3), t, np.float32), {"render_s": 0.0}

        linear, stats = r.render_linear(SimpleNamespace(sample=sample), [0, 2], cut=True)
        self.assertEqual(calls, [(0, True), (2, False)])
        self.assertEqual(len(stats), 2)
        self.assertEqual(linear.dtype, np.float32)
        self.assertTrue((linear == 1).all())
        self.assertGreater(int(r.display(linear, 0).min()), 200)

    def test_ordered_sink_and_png(self):
        class SyntheticSwatches:
            medium = None

            def __init__(self, *args):
                pass

            def sample(self, t, cut):
                return np.full((12, 24, 3), t, np.float32), {"render_s": 0.0}

        seen = []
        with scratch() as directory, patch.object(r, "PathTracer", SyntheticSwatches):
            out = Path(directory)
            opts = SimpleNamespace(fps=50.0, frames=[0, 12, 25], subframes=1,
                                   timeline=None, shutter=0, format="raw", ev=0,
                                   out=out, quality=95, overwrite=False, camera=r.CAMERA, spp=1)
            log = r.Journal(out / "test.jsonl")
            with contextlib.redirect_stdout(io.StringIO()):
                summary = r.render(opts, log, sink=lambda k, pixels: seen.append((k, pixels)))
                opts.format = "png"
                r.render(opts, log)
                with self.assertRaises(FileExistsError):
                    r.render(opts, log)
            self.assertEqual(summary["frames"], 3)
            self.assertEqual([i for i, _ in seen], opts.frames)
            for i, pixels in seen:
                self.assertEqual(pixels.dtype, np.uint8)
                self.assertEqual(len(memoryview(pixels).cast("B")), 12 * 24 * 3)
                with Image.open(out / f"{i:06d}.png") as im:
                    np.testing.assert_array_equal(pixels, np.asarray(im))
                reference = r.display(np.full_like(pixels, i / 50, dtype=np.float32), 0)
                self.assertLessEqual(int(np.abs(pixels.astype(int) - reference).max()), 1)


class Interchange(unittest.TestCase):
    def test_parse_smoke_with_external_openusd(self):
        try:
            from pxr import Sdf, Usd
        except ImportError:
            self.skipTest("Optional: use separate usd-core authoring environment")
        with scratch() as directory:
            path = r.probe_scene(Path(directory))
            layer = Sdf.Layer.CreateAnonymous("test.usda")
            layer.ImportFromString(r.product_layer(path.resolve(), r.CAMERA, 640, 360, 50, 8, 4))
            stage = Usd.Stage.Open(layer)
            self.assertEqual(stage.GetTimeCodesPerSecond(), 50)
            product = stage.GetPrimAtPath(r.PRODUCT)
            self.assertEqual(product.GetRelationship("camera").GetTargets(), [Sdf.Path(r.CAMERA)])
            self.assertEqual(product.GetAttribute("omni:rtx:rendermode").Get(), "PathTracing")
            self.assertEqual(product.GetAttribute("omni:rtx:pt:samplesPerPixel").Get(), 8)
            xform = stage.GetPrimAtPath("/World/Cart").GetAttribute("xformOp:translate")
            np.testing.assert_allclose([xform.Get(t)[0] for t in (0, 12.5, 25)], [-1.42, 0, 1.42])
            texture = stage.GetPrimAtPath("/World/Enamel/Image").GetAttribute("inputs:file").Get()
            self.assertTrue(Path(texture.resolvedPath).is_file())


if __name__ == "__main__":
    unittest.main(verbosity=2)
