"""Synthetic film-export regression test. No Warp import, rendering or hardware inference."""

from io import BytesIO
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image
from pxr import Sdf, Usd, UsdGeom, UsdShade

from film import BASE, NAMES, export, load, mist_kernel, parser, verify


def check_grains(file, report, frames):
    """Reopen the closed layer, including the explicit wet-scene reference."""
    verify(file, report)
    if report["mode"] != "grain" or report["texture"] is not None:
        raise ValueError("Expected the texture-free variant")
    wet = Usd.Stage.CreateInMemory()
    wet.SetTimeCodesPerSecond(report["fps"])
    UsdGeom.Xform.Define(wet, "/World")
    prim = UsdGeom.Xform.Define(wet, BASE).GetPrim()
    if not prim.GetReferences().AddReference(str(file.resolve()), Sdf.Path(BASE)):
        raise ValueError("Unable to add explicit spray reference")
    if wet.GetCompositionErrors() or wet.GetPrimAtPath(BASE+"/Looks/Mist/Coverage"):
        raise ValueError("Unresolved reference or unexpected coverage texture")
    expected = sorted(list(range(report["frame_start"], report["frame_end"]+1))
                      + report["cut_guards"])
    result = {}
    for name, alpha, limit in (("Fan", .62, .039), ("Mist", report["grain_opacity"], .031)):
        mesh = UsdGeom.Mesh.Get(wet, BASE+"/"+name)
        mat, _ = UsdShade.MaterialBindingAPI(mesh.GetPrim()).ComputeBoundMaterial()
        shader = mat.ComputeSurfaceSource()[0]
        opacity = shader.GetInput("opacity").Get()
        if (shader.GetIdAttr().Get() != "UsdPreviewSurface" or abs(opacity-alpha) > 1.e-6
                or not mesh.GetDoubleSidedAttr().Get()):
            raise ValueError("Unexpected material for "+name)
        attr = mesh.GetPointsAttr()
        if attr.GetTimeSamples() != expected:
            raise ValueError("Changed frame clock for "+name)
        indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get())
        if not np.array_equal(indices, np.arange(report[name]["vertices"], dtype=np.int32)):
            raise ValueError("Unexpected connectivity for "+name)
        stats = result[name] = dict(opacity=round(opacity, 6), active_triangles={}, max_edge_m=0.)
        for tc in [*frames, *report["cut_guards"]]:
            p = np.asarray(attr.Get(tc)).reshape(-1, 3, 3)
            a, b = p[:, 1]-p[:, 0], p[:, 2]-p[:, 0]
            worst = max(float(np.max(np.linalg.norm(e, axis=1))) for e in (a, b, b-a))
            count = int(np.count_nonzero(np.linalg.norm(np.cross(a, b), axis=1)))
            if (not np.isfinite(p).all() or p.size != 3*len(indices)
                    or not count or worst > limit):
                raise ValueError(f"Invalid {name} geometry at {tc}: {count} faces, {worst} m")
            stats["active_triangles"][str(tc)] = count
            stats["max_edge_m"] = max(worst, stats["max_edge_m"])
    return result


def fixture():
    # Each kind has a trajectory spanning a cut and then two empty frames,
    # allowing its slot to be reused by a different, far-away physical ID.
    blob = BytesIO()
    np.savez(blob, frame=np.arange(304, 311), fps=50,
             t=np.array([2.73, 2.75, 2.88, 2.90, 2.92, 2.94, 2.96]),
             ids=np.array([8,10,8,10,8,10,9,11,9,11]), kind=np.tile([0,1], 5),
             offsets=np.array([0,2,4,6,6,6,8,10]),
             velocities=np.tile(np.array([1.,0.,0.], np.float32), (10,1)),
             points=np.array([[x,5.,.2] for x in [1.,1.,2.,2.,50.,50.,80.,80.,81.,81.]],
                             np.float32),
             emission_ids=np.array([8,9,10,11]),
             diameter_m=np.array([.003,.0012,.00032,.00052], np.float32),
             launch_velocity=np.tile(np.array([5.,2.,1.], np.float32), (4, 1)),
             age=np.repeat(np.array([.015,.035,.165,.010,.030], np.float32),2),
             lifetime_s=np.array([.34,.31,.46,.48], np.float32),
             impact_age_s=np.array([.25,.27,0.,0.], np.float32))
    blob.seek(0)
    return load(blob)


def trial(folder, grain):
    opt = parser().parse_args(["fixture.npz", "--out", str(folder/"spray.usdc")]
                              + (["--grain", "--grains", "4", "--filaments", "2",
                                  "--mist-scale", "1", "--fan-scale", "1",
                                  "--grain-opacity", ".70"] if grain else []))
    c = fixture()
    report = export(c, opt)
    assert report["cut_guards"] == [305.499999, 305.5]
    assert report["Fan"]["max_glint_width_m"] <= .006751
    assert (folder/"spray.film.json").exists() and not (folder/"spray.json").exists()
    if grain:
        assert not (folder/"spray.mist.png").exists()
        stats = check_grains(opt.out, report, [304, 305, 306, 309, 310])
        for name, copies in (("Fan", 2), ("Mist", 4)):
            assert set(stats[name]["active_triangles"].values()) == {copies}
    # Match the explicit reference at the wet root, not a nested Spray/Spray.
    wet = Usd.Stage.CreateInMemory()
    wet.SetTimeCodesPerSecond(50)
    UsdGeom.Xform.Define(wet, "/World")
    spray = UsdGeom.Xform.Define(wet, BASE).GetPrim()
    assert spray.GetReferences().AddReference(str(opt.out.resolve()), Sdf.Path(BASE))
    for name in NAMES:
        mesh = UsdGeom.Mesh.Get(wet, BASE+"/"+name)
        assert mesh and report[name]["fixed_slots"] == 1
        attr = mesh.GetPointsAttr()
        for time, expect in ((305.2, 2.004), (305.8, 49.996)):
            pts = np.asarray(attr.Get(time))
            assert abs(pts[:,0].mean()-expect) < .08
            assert np.ptp(pts[:,0]) < 1.5
        # No residual area when the two trajectories share a collapsed slot.
        assert np.ptp(np.asarray(attr.Get(307.5)), axis=0).max() == 0.
        m, _ = UsdShade.MaterialBindingAPI(mesh.GetPrim()).ComputeBoundMaterial()
        shader = m.ComputeSurfaceSource()[0]
        opacity = shader.GetInput("opacity")
        if name == "Mist" and not grain:
            assert opacity.GetConnectedSource()[1] == "r"
            texture = UsdShade.Shader.Get(wet, BASE+"/Looks/Mist/Coverage")
            file = texture.GetInput("file").Get()
            assert file.path == "./spray.mist.png" and file.resolvedPath
            with Image.open(file.resolvedPath) as img:
                pixels = np.asarray(img)
            assert np.array_equal(pixels, mist_kernel(opt.mist_peak))
            assert pixels.max() == 14 and not pixels[0].any() and pixels[128,128,0] > 0
        else:
            assert 0 < opacity.Get() < 1


if __name__ == "__main__":
    with TemporaryDirectory(dir=Path(__file__).parent) as work:
        for grain in (False, True):
            trial(Path(work)/("grain" if grain else "soft"), grain)
    print("FILM PASS: soft and texture-free modes, relative reference, sizing, two-sided cut and reuse.")
