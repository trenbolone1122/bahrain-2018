"""Film-only OVRTX representation of a Warp particles cache. Use --grain.

All positions come from the original cache. Real-world, non-billboard meshes
receive scene lighting and are occluded in 3D. There is no screen overlay.
The large emissive diagnostic parcels in mesh.py are deliberately unchanged.
The earlier soft variant is retained for reproducibility only. In OVRTX its
overlapping transmissive rectangles can go black instead of alpha blending.
"""

import argparse
import json
from pathlib import Path

import numpy as np
from PIL import Image
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt

from mesh import BASE, NAMES, Topology, as_vecs, unit

T = Sdf.ValueTypeNames
UP = np.array([0., 0., 1.], np.float32)
UV = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], np.float32)


def mist_kernel(peak, size=256):
    """Linear optical coverage, zero around the perimeter. Not a colour image."""
    s = ((np.arange(size, dtype=np.float32)+.5) * (2./size) - 1.)
    x, y = np.meshgrid(s, s)
    r2 = x*x + y*y
    filaments = (.76 + .12*np.sin(13.*y + np.sin(x*6.) + .4*np.sin(y*5.))
                 + .08*np.sin(27.*y - 5.*x) + .04*np.sin(49.*y + 17.*x))
    field = np.maximum(0., 1.-r2)**2 * np.exp(-1.45*r2) * filaments
    opacity = np.rint(255. * peak * field / field.max()).astype(np.uint8)
    # Identical raw RGB channels, no alpha premultiplication or gamma curve.
    return np.repeat(opacity[..., None], 3, axis=-1)


def shading(stage, label, path, grain, grain_opacity):
    mist = label == "Mist"
    soft = mist and not grain
    mat = UsdShade.Material.Define(stage, BASE+"/Looks/"+label)
    shader = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild("Surface"))
    shader.CreateIdAttr("UsdPreviewSurface")
    # Zero self-illumination. Do not give a scattering kernel a glass IOR:
    # there is no physical planar interface to bend rays at its boundary.
    rgb = (.53,.60,.68) if mist else (.40,.50,.60)
    if grain:
        # Air between tiny facets provides most of the transparency. Keep
        # a useful diffuse component, never an absorbing wall of glass.
        rgb = (.80,.85,.91) if mist else (.59,.67,.76)
    shader.CreateInput("diffuseColor", T.Color3f).Set(Gf.Vec3f(*rgb))
    rough = .64 if mist and grain else (.90 if mist else .34)
    shader.CreateInput("roughness", T.Float).Set(rough)
    shader.CreateInput("metallic", T.Float).Set(0.)
    shader.CreateInput("ior", T.Float).Set(1.0 if mist else 1.333)
    shader.CreateInput("opacityThreshold", T.Float).Set(0.)
    opacity = shader.CreateInput("opacity", T.Float)
    if soft:
        reader = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild("UV"))
        reader.CreateIdAttr("UsdPrimvarReader_float2")
        reader.CreateInput("varname", T.String).Set("st")
        tex = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild("Coverage"))
        tex.CreateIdAttr("UsdUVTexture")
        tex.CreateInput("file", T.Asset).Set(Sdf.AssetPath("./" + path.name))
        tex.CreateInput("sourceColorSpace", T.Token).Set("raw")
        tex.CreateInput("wrapS", T.Token).Set("clamp")
        tex.CreateInput("wrapT", T.Token).Set("clamp")
        tex.CreateInput("fallback", T.Float4).Set(Gf.Vec4f(0., 0., 0., 0.))
        tex.CreateInput("st", T.Float2).ConnectToSource(reader.CreateOutput("result", T.Float2))
        opacity.ConnectToSource(tex.CreateOutput("r", T.Float))
    else:
        opacity.Set(grain_opacity if mist else .62)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


def flecks(x, v, launch, rand, diameter, age, life, scale, copies):
    """Disjoint, world-space samples of fine spray. No UVs, cards or texture.

    Dimensions are *optical* glint sizes, not the hydrodynamic diameters.
    Bound the whole triangle, not just its width. The central glint is fixed
    to the integrated centre of mass, other samples spread as the packet ages.
    """
    size = np.clip((diameter - .00022)/.00033, 0., 1.)
    u = np.sqrt(np.clip(age / np.maximum(life, .001), 0., 1.))
    ramp = np.minimum(1., .33+age/.034) * np.sqrt(np.clip((life-age)/.083, 0., 1.))
    # <= 12 mm wide and <= 30 mm long even with a boosted density setting.
    width = np.minimum(.012, scale*(.006 + .005*np.sqrt(size))) * ramp
    length = np.minimum(.030, scale*(.018 + .012*rand[:, 3])) * ramp
    radius = (.011 + .120*u)*ramp
    axis = unit(v + .18*launch)
    horizontal = unit(np.cross(UP, axis))
    vertical = np.cross(axis, horizontal)
    drift = unit(launch*np.array([1.,1.,0.], np.float32))
    side = np.cross(UP, drift)
    verts = np.empty((len(x), copies*3, 3), np.float32)
    for j in range(copies):
        # Golden-angle quadrature in a local flight frame. All angles depend
        # on the immutable emission ID and copy, never on frame or camera.
        phi = 6.2831853*(rand[:, 0]+j*.618034)
        c, s = np.cos(phi)[:, None], np.sin(phi)[:, None]
        slant = 1.15*np.sin(6.2831853*(rand[:, 1]+j*.414214))
        short = c*horizontal + s*vertical
        long = (np.cos(slant)[:, None]*axis
                + np.sin(slant)[:, None]*(s*horizontal - c*vertical))
        theta = 6.2831853*(rand[:, 2]+j*.754878)
        lift = .40*np.sin(theta+phi)*np.minimum(1., age/.060)
        offset = (np.cos(theta)[:, None]*side + np.sin(theta)[:, None]*drift
                  + lift[:, None]*UP)
        center = x + offset*(radius*np.sqrt(j/copies))[:, None]
        short *= (.5*width*(.89+.11*np.cos(theta)))[:, None]
        long *= (length*(.94+.06*np.sin(phi)))[:, None]
        verts[:, j*3] = center - (2./3.)*long
        verts[:, j*3+1] = center + (1./3.)*long - short
        verts[:, j*3+2] = center + (1./3.)*long + short
    return verts, float(width.max(initial=0))


class FilmMesh:
    def __init__(self, stage, cache, frame_index, kind, opt, kernel_file):
        self.layout = Topology(cache, frame_index, kind, 1.)
        self.mist = kind == 1
        self.grain = opt.grain
        self.soft = self.mist and not opt.grain
        self.copies = 1 if self.soft else (opt.grains if self.mist else opt.filaments)
        self.vertices = 4 if self.soft else self.copies * 3
        self.scale = opt.mist_scale if self.mist else opt.fan_scale
        label = NAMES[kind]
        obj = UsdGeom.Mesh.Define(stage, BASE+"/"+label)
        n = self.layout.capacity
        counts = np.full(n * self.copies, 4 if self.soft else 3, dtype=np.int32)
        obj.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(counts))
        obj.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.arange(n*self.vertices, dtype=np.int32)))
        obj.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        obj.CreateDoubleSidedAttr(True)
        if self.soft:
            # Randomize the orientation per slot, not per frame. Smooth
            # opacity falloff, rather than the mesh perimeter, defines a puff.
            coords = np.tile(UV[None], (n, 1, 1))
            coords[1::2, :, 1] = 1. - coords[1::2, :, 1]
            coords[2::4, :, 0] = 1. - coords[2::4, :, 0]
            uv = UsdGeom.PrimvarsAPI(obj).CreatePrimvar("st", T.TexCoord2fArray, UsdGeom.Tokens.vertex)
            uv.Set(Vt.Vec2fArray.FromNumpy(coords.reshape(-1, 2)))
        mat = shading(stage, label, kernel_file, opt.grain, opt.grain_opacity)
        UsdShade.MaterialBindingAPI.Apply(obj.GetPrim()).Bind(mat)
        self.points = obj.GetPointsAttr()
        self.extent = obj.GetExtentAttr()
        self.vertices_max = 0.
        self.longest_edge = 0.
        self.max_area = 0.

    def shape(self, cache, row):
        """Dimension flicker-free packets from the true size, age and motion."""
        src = cache["record"][row]
        rand = cache["rand"][src]
        v = cache["velocities"][row]
        launch = cache["launch_velocity"][src]
        x = cache["points"][row]
        age = cache["age"][row]
        life = cache["duration"][src]
        if self.mist and self.grain:
            verts, w = flecks(x, v, launch, rand, cache["diameter_m"][src], age, life,
                              self.scale, self.copies)
            self.vertices_max = max(self.vertices_max, w)
            return verts
        u = np.clip(age / np.maximum(life, .001), 0., 1.)
        flow = unit(launch * np.array([1.,1.,0.], np.float32))
        side = np.cross(UP, flow)
        if self.soft:
            # A smooth world-space density footprint for a fine-droplet
            # packet. Tilt also about the flight axis so a head-on or overhead
            # view never makes every packet vanish. No camera input is used.
            turn = 2.85*(rand[:, 1] - .5)
            bank = 1.95*(rand[:, 2] - .5)
            a = np.cos(turn)[:, None]*flow + np.sin(turn)[:, None]*side
            b = np.cos(bank)[:, None]*UP + np.sin(bank)[:, None]*np.cross(UP, a)
            fade = np.sqrt(np.clip((life-age) / .14, 0., 1.))
            ramp = np.minimum(1., .26 + age/.044)
            width = self.scale*fade*ramp*(.73 + .54*rand[:, 0])
            a *= (width*(.115 + .47*np.sqrt(u)))[:, None]
            b *= (width*(.042 + .165*np.sqrt(u)))[:, None]
            return x[:, None] + np.stack((-a-b, a-b, a+b, -a+b), axis=1)

        # Resolved glints are small tapered triangles, not luminous solids.
        # Each parent remains a single integrated trajectory. Its microfacets
        # sample the local footprint; they are not extra simulated particles.
        direction = unit(v + .16*launch)
        lateral = unit(np.cross(UP, direction))
        vertical = np.cross(direction, lateral)
        speed = np.linalg.norm(v, axis=-1)
        ramp = np.minimum(1., .22 + age/.014)*np.sqrt(np.clip((life-age)/.035, 0., 1.))
        base = cache["diameter_m"][src]*(1.65 + .60*rand[:, 3])
        dispersion = .006 + .046*np.sqrt(u)
        base *= self.scale*ramp
        if self.grain:
            base = np.minimum(base, .008)
        self.vertices_max = max(self.vertices_max, float(base.max(initial=0)))
        verts = np.empty((len(row), self.vertices, 3), np.float32)
        for j in range(self.copies):
            # Fixed low-discrepancy directions persist across the whole life.
            phase = 6.2831853*(rand[:, 0] + j*.618034)
            cos, sin = np.cos(phase)[:, None], np.sin(phase)[:, None]
            disp = (dispersion*np.sqrt(j/self.copies))[:, None]
            center = x + disp*(cos*side + sin*flow)
            w = .5*base[:, None]*(1. - .48*j/self.copies)
            short = w*(cos*lateral + sin*vertical)
            length = (base*(1.6 + 1.75*rand[:, 1]) + np.minimum(speed*.00125, .040)*ramp)
            if self.grain:
                length = np.minimum(length, .038)
            long = direction*(length*(1. - .42*j/self.copies))[:, None]
            verts[:, 3*j] = center - long*.66
            verts[:, 3*j+1] = center + long*.34 - short
            verts[:, 3*j+2] = center + long*.34 + short
        return verts

    def write(self, cache, i, extra):
        a = self.layout
        sl = a.span(i)
        row = a.rows[sl]
        points = cache["points"]
        out = np.empty((a.capacity, self.vertices, 3), np.float32)
        out[:] = points[row[0]] if len(row) else 0.
        # Preserve two zero-area samples between every pair of recycled IDs.
        for j, bound in ((i-1, a.death), (i+1, a.birth)):
            if 0 <= j < len(a.offsets)-1:
                other = a.span(j)
                relevant = bound[other]
                out[a.slots[other][relevant]] = points[a.rows[other][relevant], None, :]
        active = self.shape(cache, row)
        if self.grain:
            # Recheck endpoints in world-space float32 after all transforms.
            # Every intermediate edge is a convex interpolation of endpoints.
            tri = active.reshape(-1,3,3)
            a1 = tri[:,1]-tri[:,0]
            b1 = tri[:,2]-tri[:,0]
            worst = max(float(np.max(np.sum(e*e, axis=1), initial=0.))
                        for e in (a1, b1, b1-a1))
            self.longest_edge = max(self.longest_edge, float(np.sqrt(worst)))
            if self.longest_edge > (.031 if self.mist else .039):
                raise RuntimeError("Oversized grain triangle")
            area = .5*np.linalg.norm(np.cross(a1, b1), axis=1)
            self.max_area = max(self.max_area, float(np.sum(area, dtype=float)))
        out[a.slots[sl]] = active
        frame = float(cache["frame"][i])
        for tc in sorted([frame, *extra]):
            coords = out
            if tc != frame:
                coords = out.copy()
                dt = (tc-frame) / float(cache["fps"])
                coords[a.slots[sl]] += cache["velocities"][row, None, :] * dt
            p = coords.reshape(-1, 3)
            if not np.isfinite(p).all():
                raise RuntimeError(f"Non-finite spray vertices at {tc}")
            self.points.Set(as_vecs(p), tc)
            self.extent.Set(as_vecs([p.min(axis=0), p.max(axis=0)]), tc)


def load(path):
    keys = ("frame fps t offsets points velocities ids kind age emission_ids launch_velocity "
            "diameter_m lifetime_s impact_age_s").split()
    with np.load(path, allow_pickle=False) as npz:
        c = {key: npz[key] for key in keys}
    ids = c["emission_ids"]
    if not np.all(np.diff(ids)>0):
        raise ValueError("Expected strictly increasing physical emission IDs")
    record = np.searchsorted(ids, c["ids"]).astype(np.int32)
    if record.max(initial=-1) >= len(ids) or not np.array_equal(ids[record], c["ids"]):
        raise ValueError("Unmatched trajectories")
    c["record"] = record
    c["duration"] = np.where(c["impact_age_s"] > 0, c["impact_age_s"], c["lifetime_s"])
    c["rand"] = np.random.Generator(np.random.PCG64(20180408)).random((len(ids), 4), dtype=np.float32)
    return c


def export(cache, opt):
    dest = opt.out
    if opt.grain and (dest.exists() or dest.with_suffix(".film.json").exists()):
        raise FileExistsError("Write the grain variant to a new output layer")
    dest.parent.mkdir(parents=True, exist_ok=True)
    kernel_path = dest.with_name(dest.stem + ".mist.png")
    if not opt.grain:
        coverage = mist_kernel(opt.mist_peak)
        if not (0 < coverage.max() < 255 and coverage[[0, -1]].max() == 0
                and coverage[:, [0, -1]].max() == 0):
            raise ValueError("Mist footprint edge is not transparent")
        Image.fromarray(coverage).save(kernel_path)
    frame = cache["frame"]
    fps = float(cache["fps"])
    fi = np.repeat(np.arange(len(frame), dtype=np.int32), np.diff(cache["offsets"]))
    if len(fi) != len(cache["points"]):
        raise ValueError("Inconsistent particle table")
    guards = {}
    for j in np.flatnonzero(np.diff(cache["t"]) > 1.5/fps):
        guards.setdefault(j, []).append(float(frame[j])+.499999)
        guards.setdefault(j+1, []).append(float(frame[j+1])-.5)
    stage = Usd.Stage.CreateNew(str(dest))
    stage.SetFramesPerSecond(fps)
    stage.SetTimeCodesPerSecond(fps)
    stage.SetStartTimeCode(float(frame[0]))
    stage.SetEndTimeCode(float(frame[-1]))
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    root = UsdGeom.Xform.Define(stage, BASE).GetPrim()
    root.SetCustomDataByKey("effect", "wet only: Warp trajectories; non-emissive spray scattering")
    UsdGeom.Scope.Define(stage, BASE+"/Looks")
    count = len(frame)+sum(map(len, guards.values()))
    report = dict(mode="grain" if opt.grain else "soft", layer=dest.name,
                  texture=None if opt.grain else kernel_path.name,
                  mist_peak=None if opt.grain else float(coverage.max())/255.,
                  grain_opacity=opt.grain_opacity if opt.grain else None,
                  mist_scale=opt.mist_scale, fan_scale=opt.fan_scale,
                  fps=fps, frames=len(frame), time_samples=count,
                  frame_start=int(frame[0]), frame_end=int(frame[-1]),
                  cut_guards=[tc for times in guards.values() for tc in times],
                  original_physical_emissions=len(cache["emission_ids"]),
                  physical_samples=len(fi), emission_lighting=False)
    for kind, name in enumerate(NAMES):
        group = FilmMesh(stage, cache, fi, kind, opt, kernel_path)
        for i in range(len(frame)):
            group.write(cache, i, guards.get(i, []))
        a = group.layout
        report[name] = dict(sampled_trajectories=a.kept, fixed_slots=a.capacity,
                            max_active=int(np.max(np.diff(a.offsets))),
                            faces_per_packet=group.copies, vertices=a.capacity*group.vertices,
                            max_glint_width_m=group.vertices_max if not group.soft else None)
        if opt.grain:
            report[name].update(max_edge_m=group.longest_edge,
                                max_total_triangle_area_m2=group.max_area)
        del group
    stage.GetRootLayer().Save()
    del root, stage
    verify(dest, report)
    report.update(status="PASS", reopened=True, bytes=dest.stat().st_size)
    # A layer named spray.usdc normally shares a directory with spray.json,
    # the immutable record of the CUDA solve. Never overwrite that evidence.
    dest.with_suffix(".film.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2), flush=True)
    return report


def verify(file, report):
    stage = Usd.Stage.Open(str(file))
    if (not stage or UsdGeom.GetStageMetersPerUnit(stage) != 1.
            or UsdGeom.GetStageUpAxis(stage) != "Z" or stage.GetTimeCodesPerSecond() != report["fps"]):
        raise ValueError("Invalid reopened layer")
    for name in NAMES:
        obj = UsdGeom.Mesh.Get(stage, BASE+"/"+name)
        material, _ = UsdShade.MaterialBindingAPI(obj.GetPrim()).ComputeBoundMaterial()
        shader = material.ComputeSurfaceSource()[0]
        if not shader or shader.GetInput("emissiveColor"):
            raise ValueError("Missing shader or unexpected self-illumination")
        if report["mode"] == "grain":
            opacity = shader.GetInput("opacity")
            if (not opacity or opacity.HasConnectedSource() or not 0 < opacity.Get() < 1
                    or UsdGeom.PrimvarsAPI(obj).GetPrimvar("st")
                    or np.any(np.asarray(obj.GetFaceVertexCountsAttr().Get()) != 3)):
                raise ValueError("Grain pass must have scalar translucency, no UVs and only triangles")
        positions = obj.GetPointsAttr()
        if positions.GetNumTimeSamples() != report["time_samples"]:
            raise ValueError("Lost motion data")
        for tc in (stage.GetStartTimeCode(), stage.GetEndTimeCode(), *report["cut_guards"]):
            p = np.asarray(positions.Get(tc))
            if len(p) != report[name]["vertices"] or not np.isfinite(p).all():
                raise ValueError("Invalid dynamic mesh")
        if name == "Mist" and report["mode"] == "soft":
            texture = UsdShade.Shader.Get(stage, BASE+"/Looks/Mist/Coverage")
            resolved = texture.GetInput("file").Get()
            if (not resolved.resolvedPath or not resolved.path.startswith("./")
                    or not shader.GetInput("opacity").HasConnectedSource()
                    or len(UsdGeom.PrimvarsAPI(obj).GetPrimvar("st").Get()) != report[name]["vertices"]):
                raise ValueError("Unresolved mist mask, shader or UVs")


def parser():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("cache", type=Path, help="droplets.npz from spray.py")
    ap.add_argument("--out", required=True, type=Path, help="NEW production layer, e.g. wet_spray.usdc")
    ap.add_argument("--mist-peak", type=float, default=.055, help="peak optical coverage of each puff")
    ap.add_argument("--mist-scale", type=float, default=.8)
    ap.add_argument("--fan-scale", type=float, default=1.)
    ap.add_argument("--filaments", type=int, default=3, help="tiny glints per coarse trajectory")
    ap.add_argument("--grain", action="store_true", help="texture-free mist microfacets instead of soft puffs")
    ap.add_argument("--grains", type=int, default=4, help="independent facets per mist trajectory")
    ap.add_argument("--grain-opacity", type=float, default=.70, help="scalar fine-facet opacity")
    return ap


if __name__ == "__main__":
    ap = parser()
    args = ap.parse_args()
    if (not 0 < args.fan_scale <= 5 or not 0 < args.mist_scale <= 5
            or not .01 <= args.mist_peak <= .45 or not 1 <= args.filaments <= 16
            or not 1 <= args.grains <= 32 or not 0 < args.grain_opacity < 1
            or args.out.suffix.lower() not in (".usd", ".usdc")):
        ap.error("Invalid film options")
    export(load(args.cache), args)
