"""Author a bounded, non-emissive 3D water spray from the CUDA cache.

The physical ID occupies stable slots until retirement. Air between small
unconnected triangles, not a pile of partly transparent cards, gives the
mist its opacity. Keep the two groups on distinct absolute prim paths.
"""

import argparse
from dataclasses import asdict, dataclass
import json
from pathlib import Path
import sys

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from film import FilmMesh, NAMES, unit
from solve import MARKS, ORDER, require, save_json

GUARDS = [305.499999, 305.5]
MATERIAL = {"Fan": ((.68, .76, .83), .56, 1.22, .88),
            "Mist": ((.80, .85, .91), .74, 1., .94)}
# Authored total geometric area (m² per litre) for a broadside, full-size
# packet at reference diameter. This is not a measured extinction coefficient.
TARGET = {"Fan": 1.32, "Mist": 2.35}


@dataclass(frozen=True)
class Veil:
    """Optional response of unresolved mist; these are not transport parameters."""
    upper: float = .33
    depth: float = .16
    height: float = 1.45
    aft: float = 19.
    opacity: float = .62
    rgb: tuple = (.52, .57, .62)

    def __post_init__(self):
        require(.05 <= self.upper <= 1.-self.depth and 0. <= self.depth <= .5,
                "Veil upper area must not exceed the thinnest launch area")
        require(.50 <= self.height <= 6. and 5. <= self.aft <= 60.,
                "Veil height and aft transitions are in metres")
        require(.1 <= self.opacity <= 1. and len(self.rgb) == 3
                and all(0. <= x <= 1. for x in self.rgb), "Invalid veil material")

    def factor(self, speed, depth, height, aft):
        def smooth(a, b, x):
            f = np.clip((x-a)/(b-a), 0., 1.)
            return f*f*(3.-2.*f)

        # Litres already include depth. A bounded optical correction separates
        # the dense, wet patch jets from the finer spray off a cleared groove.
        # The deep end never adds water or enlarges an existing facet.
        jet = 1.-self.depth*(1.-smooth(.08, .52, depth))
        core = (1.-smooth(.35, self.height, height))*(1.-smooth(4., self.aft, aft))
        dilution = smooth(34., 78., speed)*(1.-core)
        return jet + dilution*(self.upper-jet)


class Response:
    """Accumulate geometric area ratios only; not a claim about rendered pixels."""
    def __init__(self, veil):
        self.veil = veil
        self.total = {}

    def attenuate(self, c, i, x, age, area):
        origin = c["launch_position"][i]
        flow = c["flow"][i]
        speed = flow[:, 0]
        delta = x-origin
        height = np.sum(delta*c["normal"][i], axis=1)
        aft = speed*age-np.sum(delta*c["axis"][i], axis=1)-flow[:, 2]
        ratio = self.veil.factor(speed, c["depth_mm"][i], height, aft)
        require(np.isfinite(ratio).all() and np.all((ratio > 0.) & (ratio <= 1.)),
                "Invalid mist attenuation")
        reduced = ratio*area
        for region, mask in (
                ("all", slice(None)), ("near", (height < .35) & (aft < 4.)),
                ("floor", height < .80), ("slow", speed <= 34.),
                ("fast_upper", (speed >= 78.) & (height >= self.veil.height)),
                ("fast_tail", (speed >= 78.) & (aft >= self.veil.aft))):
            before, after = area[mask], reduced[mask]
            agg = self.total.setdefault(region, [0, 0., 0.])
            agg[0] += len(before)
            agg[1] += float(np.sum(before, dtype=float))
            agg[2] += float(np.sum(after, dtype=float))
        return ratio

    def report(self):
        scale = self.veil.opacity/MATERIAL["Mist"][-1]
        return {region: dict(sampled_packets=n, area_fraction=b/a,
                             opacity_area_fraction=scale*b/a)
                for region, (n, a, b) in self.total.items() if a > 0.}


def optics(name, veil):
    color, rough, ior, alpha = MATERIAL[name]
    if name == "Mist" and veil is not None:
        color, alpha = veil.rgb, veil.opacity
    return color, rough, ior, alpha


def base(traffic):
    return "/World/TrafficSpray" if traffic else "/World/Spray"


def load(file, traffic, veil=None):
    keys = ("frame t fps offsets ids kind age velocities points emission_ids emission_kind "
            "first count diameter_m lifetime_s impact_age_s packet_l launch_velocity axis "
            "normal car").split()
    if veil is not None:
        keys += ["launch_position", "flow", "depth_mm"]
    with np.load(file, allow_pickle=False) as data:
        c = {k: data[k] for k in keys}
    require(c["car"].astype(int).tolist() == (ORDER[4:] if traffic else ORDER[:4]),
            "Wrong car group")
    require(c["fps"] == 50 and np.array_equal(c["frame"], np.arange(1094))
            and np.flatnonzero(np.diff(c["t"]) > .03).tolist() == [305],
            "Expected the exact 1094-frame picture clock")
    n = len(c["emission_ids"])
    if veil is not None:
        for key, shape in (("launch_position", (n, 3)), ("flow", (n, 4)),
                           ("depth_mm", (n,))):
            require(c[key].shape == shape and np.isfinite(c[key]).all(),
                    "Veil needs original CUDA "+key)
        require(np.min(c["depth_mm"]) > 0. and np.min(c["flow"][:, 0]) > 0.,
                "Dry or stationary emission in wet cache")
    require(np.array_equal(c["emission_ids"], np.arange(n))
            and c["ids"].min() >= 0 and c["ids"].max() < n
            and c["count"].sum() == len(c["ids"]) == c["offsets"][-1]
            and np.all(c["first"]+c["count"] <= 1094), "Invalid dense-ID table")
    c["duration"] = np.where(c["impact_age_s"] > 0., c["impact_age_s"], c["lifetime_s"])
    rng = np.random.Generator(np.random.PCG64(20180408+(7937 if traffic else 0)))
    c["rand"] = rng.random((n, 4), dtype=np.float32)
    return c


class Slots:
    """Colour live intervals by ID, with a collapsed key on each side.

    O(number of samples) and no sort on the large per-sample table. Only
    emission starts and ends are sorted. The same slot can be reassigned
    no earlier than three picture frames after its last nonzero sample.
    """
    def __init__(self, c, kind):
        n = len(c["frame"])
        first, count = c["first"], c["count"]
        use = np.flatnonzero((c["emission_kind"] == kind) & (count > 0))
        self.kept = len(use)
        require(self.kept > 0, "Empty spray population")
        birth = first[use]
        release = birth+count[use]+2
        born = np.r_[0, np.cumsum(np.bincount(birth, minlength=n))]
        free = np.r_[0, np.cumsum(np.bincount(release, minlength=n))]
        self.capacity = int(np.max(born[1:] - free[1:n+1]))
        new = use[np.argsort(birth, kind="stable")]
        old = use[np.argsort(release, kind="stable")]
        stack = np.arange(self.capacity, dtype=np.int32)
        top = len(stack)
        slot = np.full(len(first), -1, np.int32)
        for i in range(n):
            out = old[free[i]:free[i+1]]
            added = new[born[i]:born[i+1]]
            stack[top:top+len(out)] = slot[out]
            top += len(out)
            require(top >= len(added), "Interval colour overflow")
            slot[added] = stack[top-len(added):top]
            top -= len(added)
        self.assignment = slot

    def populate(self, c, kind):
        rows = np.flatnonzero(c["kind"] == kind).astype(np.int32)
        self.rows = rows
        self.offsets = np.searchsorted(rows, c["offsets"])
        idx = c["ids"][rows]
        self.slots = self.assignment[idx]
        require(self.slots.min() >= 0, "Cross-population cache mismatch")
        self.assignment = None
        frame = np.repeat(np.arange(len(c["frame"]), dtype=np.int32), np.diff(self.offsets))
        self.birth = frame == c["first"][idx]
        self.death = frame == c["first"][idx]+c["count"][idx]-1
        require(self.birth.sum() == self.death.sum() == self.kept, "Dropped trajectory endpoint")

    def span(self, i):
        return slice(self.offsets[i], self.offsets[i+1])


def choose_copies(layouts, filaments, grains, max_gb):
    # 3 XYZ vertices per triangle x 4-byte components x 1096 time samples.
    # Leave room for the index buffer, face counts and crate metadata.
    limit = int(max_gb*1.e9 / (36*1096*1.012))
    options = []
    for fan in range(1, filaments+1):
        for mist in range(1, grains+1):
            total = layouts[0].capacity*fan + layouts[1].capacity*mist
            if total <= limit:
                score = .36*np.log(fan) + .64*np.log(mist)
                options.append((score, fan, mist))
    require(bool(options), "USDC budget too small for a single glint per packet")
    return max(options)[1:]


def surface(stage, root, name, veil=None):
    color, rough, ior, alpha = optics(name, veil)
    mat = UsdShade.Material.Define(stage, root+"/Looks/"+name)
    shader = UsdShade.Shader.Define(stage, mat.GetPath().AppendChild("Surface"))
    shader.CreateIdAttr("UsdPreviewSurface")
    T = Sdf.ValueTypeNames
    shader.CreateInput("diffuseColor", T.Color3f).Set(Gf.Vec3f(*color))
    for prop, value in (("roughness", rough), ("ior", ior), ("metallic", 0.),
                        ("opacity", alpha), ("opacityThreshold", 0.)):
        shader.CreateInput(prop, T.Float).Set(value)
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    return mat


class WakeMesh(FilmMesh):
    """Reuse the proven collapsed-slot and two-sided cut writer, not its art."""
    def __init__(self, stage, root, name, layout, copies, veil=None):
        self.layout = layout
        self.mist = name == "Mist"
        self.response = Response(veil) if self.mist and veil is not None else None
        self.grain = True
        self.soft = False
        self.copies = copies
        self.vertices = 3*copies
        faces = layout.capacity*copies
        obj = UsdGeom.Mesh.Define(stage, root+"/"+name)
        obj.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(faces, 3, np.int32)))
        obj.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.arange(3*faces, dtype=np.int32)))
        obj.CreateDoubleSidedAttr(True)
        obj.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        UsdShade.MaterialBindingAPI.Apply(obj.GetPrim()).Bind(surface(stage, root, name, veil))
        self.points = obj.GetPointsAttr()
        self.extent = obj.GetExtentAttr()
        self.vertices_max = self.longest_edge = self.max_area = 0.
        self.desired = self.bounded = self.live_l = 0.

    def shape(self, c, row):
        i = c["ids"][row]
        x = c["points"][row]
        v = c["velocities"][row]
        age = c["age"][row]
        life = c["duration"][i]
        rand = c["rand"][i]
        mist = self.mist
        # For a fixed droplet diameter, area scales linearly with volume.
        # So a larger field packet with fewer facets retains the same total
        # broadside area per litre. Compress the inverse-diameter variation
        # of geometric scattering to keep the extreme fines from dominating.
        ref = .00033 if mist else .00175
        volume = c["packet_l"][i]
        area = volume*TARGET["Mist" if mist else "Fan"]*(ref/c["diameter_m"][i])**.36
        # Solve width * length / 2 = area / copies. Saturate only at the
        # absolute small-glint size limit, never by inflating isolated drops.
        wlim, llim = (.016, .029) if mist else (.013, .037)
        area2 = np.minimum(wlim*llim, (2./self.copies)*area)
        aspect = (2.00+.88*rand[:, 3]) if mist else (2.94+1.25*rand[:, 3])
        length = np.clip(np.sqrt(area2*aspect), area2/wlim, llim)
        width = area2/np.maximum(length, 1.e-12)
        fade = np.sqrt(np.clip((life-age)/(.105 if mist else .055), 0., 1.))
        ramp = np.minimum(1., .54+age/(.030 if mist else .016))*fade
        width *= ramp
        length *= ramp
        if self.response is not None:
            # Apply the transfer AFTER size limits. The original centre,
            # dispersion, orientation, velocity, age and fade are unchanged.
            factor = self.response.attenuate(c, i, x, age, .5*self.copies*width*length)
            scale = np.sqrt(factor)
            width *= scale
            length *= scale
            area *= factor
        self.live_l += float(np.sum(volume, dtype=float))
        self.desired += float(np.sum(area*ramp*ramp, dtype=float))
        self.bounded += .5*self.copies*float(np.sum(width*length, dtype=float))
        self.vertices_max = max(self.vertices_max, float(width.max(initial=0.)))
        # The first facet remains centred on the integrated mass. Other
        # world-space facets follow the same wake and fan apart with age.
        radius = (.009 + (.19 if mist else .079)*np.sqrt(np.clip(age/life, 0., 1.)))*ramp
        forward = c["axis"][i]
        up = c["normal"][i]
        side = np.cross(up, forward)
        drift = unit(v + .13*c["launch_velocity"][i])
        lateral = unit(np.cross(up, drift))
        lift = np.cross(drift, lateral)
        vertices = np.empty((len(i), self.vertices, 3), np.float32)
        for j in range(self.copies):
            angle = 6.2831853*(rand[:, 0]+.618034*j)
            a = np.cos(angle)[:, None]
            b = np.sin(angle)[:, None]
            tilt = (1.32 if mist else .60)*np.sin(6.2831853*(rand[:, 1]+.414214*j))
            tip = (np.cos(tilt)[:, None]*drift
                   + np.sin(tilt)[:, None]*(b*lateral-a*lift))
            cross = a*lateral+b*lift
            phase = 6.2831853*(rand[:, 2]+.754878*j)
            height = (.47 if mist else .23)*np.sin(phase+angle)*np.minimum(1., age/.065)
            center = x + (radius*np.sqrt(j/self.copies))[:, None]*(
                np.cos(phase)[:, None]*side + np.sin(phase)[:, None]*forward
                + height[:, None]*up)
            long = tip*length[:, None]
            short = cross*(.5*width)[:, None]
            vertices[:, 3*j] = center - (2./3.)*long
            vertices[:, 3*j+1] = center + (1./3.)*long - short
            vertices[:, 3*j+2] = center + (1./3.)*long + short
        return vertices


def verify(file, report, traffic):
    root = base(traffic)
    veil = Veil(**report["veil"]) if "veil" in report else None
    expected = sorted(list(range(1094))+GUARDS)
    stage = Usd.Stage.Open(str(file))
    require(stage and not stage.GetCompositionErrors() and stage.GetStartTimeCode() == 0
            and stage.GetEndTimeCode() == 1093 and stage.GetTimeCodesPerSecond() == 50
            and stage.GetFramesPerSecond() == 50 and UsdGeom.GetStageMetersPerUnit(stage) == 1.
            and UsdGeom.GetStageUpAxis(stage) == "Z", "Clock, units or stage error")
    require(not stage.GetPrimAtPath(base(not traffic)) and report["root"] == root
            and report["mode"] == "grain" and report["texture"] is None
            and not report["emission_lighting"], "Spray root conflict or unexpected texture")
    wet = Usd.Stage.CreateInMemory()
    wet.SetTimeCodesPerSecond(50.)
    UsdGeom.Xform.Define(wet, "/World")
    anchor = UsdGeom.Xform.Define(wet, root).GetPrim()
    require(anchor.GetReferences().AddReference(str(file.resolve()), Sdf.Path(root))
            and not wet.GetCompositionErrors(), "Failed explicit wet reference")
    stats = {}
    for name, bound in (("Fan", .039), ("Mist", .031)):
        mesh = UsdGeom.Mesh.Get(wet, root+"/"+name)
        attr = mesh.GetPointsAttr()
        material = UsdShade.MaterialBindingAPI(mesh.GetPrim()).ComputeBoundMaterial()[0]
        shader = material.ComputeSurfaceSource()[0]
        opacity = shader.GetInput("opacity")
        color, rough, ior, alpha = optics(name, veil)
        require(shader.GetIdAttr().Get() == "UsdPreviewSurface"
                and not opacity.HasConnectedSource()
                and abs(opacity.Get()-alpha) < 1.e-6
                and abs(report["grain_opacity" if name == "Mist" else "fan_opacity"]-alpha) < 1.e-6
                and np.allclose(shader.GetInput("diffuseColor").Get(), color, rtol=0., atol=1.e-6)
                and abs(shader.GetInput("roughness").Get()-rough) < 1.e-6
                and abs(shader.GetInput("ior").Get()-ior) < 1.e-6
                and shader.GetInput("opacityThreshold").Get() == 0.
                and not shader.GetInput("emissiveColor")
                and not UsdGeom.PrimvarsAPI(mesh).GetPrimvar("st")
                and mesh.GetDoubleSidedAttr().Get(), name+" material mismatch")
        require(attr.GetTimeSamples() == expected
                and np.all(np.asarray(mesh.GetFaceVertexCountsAttr().Get()) == 3)
                and np.array_equal(np.asarray(mesh.GetFaceVertexIndicesAttr().Get()),
                                   np.arange(report[name]["vertices"], dtype=np.int32)),
                name+" topology/clock mismatch")
        frames = stats[name] = {}
        for tc in MARKS+GUARDS:
            p = np.asarray(attr.Get(tc)).reshape(-1, 3, 3)
            a, b = p[:, 1]-p[:, 0], p[:, 2]-p[:, 0]
            worst = max(float(np.max(np.sum(e*e, axis=1))) for e in (a,b,b-a))
            surface_area = .5*np.linalg.norm(np.cross(a,b), axis=1)
            live = int(np.count_nonzero(surface_area))
            require(p.size == report[name]["vertices"]*3 and np.isfinite(p).all()
                    and worst <= bound*bound and live > 0, f"{name} invalid at {tc}")
            frames[str(tc)] = [live, round(float(np.sum(surface_area, dtype=float)), 5)]
    return stats


def author(c, opts):
    file = opts.out
    veil = getattr(opts, "veil", None)
    sidecar = file.with_suffix(".film.json")
    require(file.suffix == ".usdc" and not file.exists() and not sidecar.exists(),
            "Author to a new .usdc layer")
    file.parent.mkdir(parents=True, exist_ok=True)
    root = base(opts.traffic)
    layouts = [Slots(c, kind) for kind in range(2)]
    copies = choose_copies(layouts, opts.filaments, opts.grains, opts.max_gb)
    stage = Usd.Stage.CreateNew(str(file))
    stage.SetFramesPerSecond(50.)
    stage.SetTimeCodesPerSecond(50.)
    stage.SetStartTimeCode(0.)
    stage.SetEndTimeCode(1093.)
    UsdGeom.SetStageMetersPerUnit(stage, 1.)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    UsdGeom.Xform.Define(stage, root).GetPrim().SetCustomDataByKey(
        "effect", "wet only: CUDA Lagrangian wake, volume weighted, no self-emission")
    UsdGeom.Scope.Define(stage, root+"/Looks")
    report = dict(mode="grain", root=root, layer=file.name, texture=None, emission_lighting=False,
                  grain_opacity=optics("Mist", veil)[-1], fan_opacity=MATERIAL["Fan"][-1],
                  frames=1094, frame_start=0, frame_end=1093, time_samples=1096, fps=50,
                  cut_guards=GUARDS, physical_samples=len(c["ids"]), traffic=opts.traffic,
                  original_physical_emissions=len(c["emission_ids"]), order=c["car"].tolist(),
                  airborne_l=float(np.sum(c["packet_l"], dtype=float)))
    if veil is not None:
        report["veil"] = asdict(veil)
    guards = {305: [GUARDS[0]], 306: [GUARDS[1]]}
    for kind, name in enumerate(NAMES):
        layout = layouts[kind]
        layout.populate(c, kind)
        mesh = WakeMesh(stage, root, name, layout, copies[kind], veil)
        for i in range(len(c["frame"])):
            mesh.write(c, i, guards.get(i, []))
            if i % 220 == 0:
                print("USDC", name, i, "slots", layout.capacity, "glints", copies[kind], flush=True)
        report[name] = dict(sampled_trajectories=layout.kept, fixed_slots=layout.capacity,
                            max_active=int(np.diff(layout.offsets).max()),
                            vertices=layout.capacity*mesh.vertices, faces_per_packet=mesh.copies,
                            max_edge_m=mesh.longest_edge, max_glint_width_m=mesh.vertices_max,
                            reference_area_m2_per_l=TARGET[name],
                            bounded_broadside_m2_per_live_l=mesh.bounded/mesh.live_l,
                            area_retained_fraction=mesh.bounded/mesh.desired,
                            max_total_triangle_area_m2=mesh.max_area)
        if mesh.response is not None:
            response = mesh.response.report()
            require(response["all"]["sampled_packets"] == len(layout.rows),
                    "Veil omitted a sampled trajectory")
            report["veil_mist_response"] = response
            print("VEIL", response, flush=True)
        layouts[kind] = None
        del mesh, layout
    stage.GetRootLayer().Save()
    del stage
    require(file.stat().st_size <= opts.max_gb*1.e9, "USDC exceeds byte limit")
    records = verify(file, report, opts.traffic)
    report.update(status="PASS", bytes=file.stat().st_size, reopened=True,
                  readback_triangles_area_m2=records)
    save_json(sidecar, report)
    print("VERIFIED", file, report["bytes"], report["Fan"], report["Mist"], flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("path", type=Path, help="droplets.npz, or spray.usdc for --verify-only")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--traffic", action="store_true")
    ap.add_argument("--grains", default=6, type=int)
    ap.add_argument("--filaments", default=4, type=int)
    ap.add_argument("--max-gb", type=float, default=17.5, help="Decimal GB limit for closed USDC")
    ap.add_argument("--veil", action="store_true", help="Opt in to local mist coverage transfer")
    ap.add_argument("--veil-upper", type=float, help="Retained fast upper/tail broadside area (.33)")
    ap.add_argument("--veil-depth", type=float, help="Maximum thin-groove reduction (.16)")
    ap.add_argument("--veil-height", type=float, help="Crown attenuation reaches full strength in m (1.45)")
    ap.add_argument("--veil-aft", type=float, help="Full tail attenuation aft of rear axle in m (19)")
    ap.add_argument("--veil-opacity", type=float, help="Mist Preview Surface scalar opacity (.62)")
    ap.add_argument("--veil-rgb", nargs=3, type=float, help="Linear Mist diffuse RGB (.52 .57 .62)")
    ap.add_argument("--verify-only", action="store_true")
    opts = ap.parse_args()
    tuning = {k[5:]: v for k, v in vars(opts).items() if k.startswith("veil_") and v is not None}
    require(not tuning or (opts.veil and not opts.verify_only),
            "Specify veil controls only when authoring with --veil")
    if opts.verify_only:
        report = json.loads(opts.path.with_suffix(".film.json").read_text())
        require(not opts.veil or "veil" in report, "Layer lacks requested veil treatment")
        readback = verify(opts.path, report, opts.traffic)
        require(report["status"] == "PASS" and report["reopened"]
                and opts.path.stat().st_size == report["bytes"]
                and readback == report["readback_triangles_area_m2"],
                "Volume copy differs from verified local layer")
        print("VERIFIED", report["root"], report["bytes"], "bytes", flush=True)
        return
    require(opts.out and 1 <= opts.grains <= 12 and 1 <= opts.filaments <= 8
            and 0.001 <= opts.max_gb <= 20., "Invalid authoring limits")
    opts.veil = Veil(**tuning) if opts.veil else None
    author(load(opts.path, opts.traffic, opts.veil), opts)


if __name__ == "__main__":
    main()
