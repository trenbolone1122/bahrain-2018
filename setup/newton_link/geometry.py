"""Pure-NumPy suspension geometry, manifest loading, and quaternion/frame math.

Coordinate convention (matching `cars/manifest.json` and PhysX cache NPZ):
- Units: SI meters, radians, seconds.
- Axes: right-handed Z-up, car-local +X forward, +Y left, +Z up.
- Car asset origin: ground plane below rear axle midpoint at nominal ride height.
- Quaternions: `xyzw` scalar-last unit quaternions.
- Compression: delta hub Z from nominal loaded static ride height (+Z jounce).
- Wheel steer: rotation about +Z (+rad = left turn CCW from above).
"""

from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path
from typing import Any

import numpy as np

CORNERS: tuple[str, str, str, str] = ("FL", "FR", "RL", "RR")
LINKS_PER_CORNER: int = 6
DEFAULT_ROCKER_ARM_M: float = 0.075

# Exact W09 #44 nominal geometry matching `cars/manifest.json` and `apex/wheels.cpp`
# (rear-axle ground origin, WB = 3.725 m, loaded hub Z = 0.327410 F / 0.326835 R).
_DEFAULT_FRONT_LEFT_HUB = (3.725, 0.814, 0.327410)
_DEFAULT_REAR_LEFT_HUB = (0.000, 0.772, 0.326835)

_DEFAULT_FRONT_LEFT_LINKS: tuple[dict[str, Any], ...] = (
    {
        "name": "UpperForward",
        "path": "Corners/FL/Links/UpperForward",
        "in_m": [3.895, 0.078, 0.490],
        "out_m": [3.710, 0.5905, 0.507410],
        "inboard_joint": "fixed_ball",
    },
    {
        "name": "UpperAft",
        "path": "Corners/FL/Links/UpperAft",
        "in_m": [3.305, 0.168, 0.512],
        "out_m": [3.710, 0.5905, 0.507410],
        "inboard_joint": "fixed_ball",
    },
    {
        "name": "LowerForward",
        "path": "Corners/FL/Links/LowerForward",
        "in_m": [3.893, 0.062, 0.386],
        "out_m": [3.735, 0.6300, 0.207410],
        "inboard_joint": "fixed_ball",
    },
    {
        "name": "LowerAft",
        "path": "Corners/FL/Links/LowerAft",
        "in_m": [3.275, 0.150, 0.376],
        "out_m": [3.735, 0.6300, 0.207410],
        "inboard_joint": "fixed_ball",
    },
    {
        "name": "Pushrod",
        "path": "Corners/FL/Links/Pushrod",
        "in_m": [3.665, 0.090, 0.540],
        "out_m": [3.721, 0.6105, 0.228410],
        "inboard_joint": "rocker",
    },
    {
        "name": "TrackRod",
        "path": "Corners/FL/Links/TrackRod",
        "in_m": [3.975, 0.066, 0.420],
        "out_m": [3.841, 0.6085, 0.216410],
        "inboard_joint": "rack",
    },
)

_DEFAULT_REAR_LEFT_LINKS: tuple[dict[str, Any], ...] = (
    {
        "name": "UpperForward",
        "path": "Corners/RL/Links/UpperForward",
        "in_m": [0.475, 0.140, 0.420],
        "out_m": [-0.012, 0.5478, 0.483835],
        "inboard_joint": "fixed_ball",
    },
    {
        "name": "UpperAft",
        "path": "Corners/RL/Links/UpperAft",
        "in_m": [-0.075, 0.090, 0.460],
        "out_m": [-0.012, 0.5478, 0.483835],
        "inboard_joint": "fixed_ball",
    },
    {
        "name": "LowerForward",
        "path": "Corners/RL/Links/LowerForward",
        "in_m": [0.575, 0.130, 0.214],
        "out_m": [0.005, 0.5938, 0.204835],
        "inboard_joint": "fixed_ball",
    },
    {
        "name": "LowerAft",
        "path": "Corners/RL/Links/LowerAft",
        "in_m": [0.005, 0.070, 0.226],
        "out_m": [0.005, 0.5938, 0.204835],
        "inboard_joint": "fixed_ball",
    },
    {
        "name": "Pullrod",
        "path": "Corners/RL/Links/Pullrod",
        "in_m": [0.345, 0.130, 0.170],
        "out_m": [0.025, 0.5418, 0.453835],
        "inboard_joint": "rocker",
    },
    {
        "name": "ToeLink",
        "path": "Corners/RL/Links/ToeLink",
        "in_m": [-0.155, 0.070, 0.300],
        "out_m": [-0.120, 0.5888, 0.291835],
        "inboard_joint": "fixed_ball",
    },
)


@dataclass(frozen=True)
class LinkGeometry:
    """Nominal fixed-length linkage member in car-local asset frame."""

    name: str
    path: str
    in_m: np.ndarray  # (3,) float64
    out_m: np.ndarray  # (3,) float64
    length_m: float
    inboard_joint: str  # "fixed_ball" | "rocker" | "rack"


@dataclass(frozen=True)
class CornerGeometry:
    """Complete nominal suspension geometry for one corner (`FL`, `FR`, `RL`, `RR`)."""

    corner: str
    steered: bool
    hub_m: np.ndarray  # (3,) nominal loaded wheel center / upright origin
    links: tuple[LinkGeometry, ...]  # 6 links in manifest order
    upper_pivot_m: np.ndarray  # (3,) midpoint of upper wishbone inboard pickups
    upper_axis: np.ndarray  # (3,) unit hinge axis (in_fwd -> in_aft normalized: fwd - aft)
    upper_out_m: np.ndarray  # (3,) upper outboard ball joint
    lower_pivot_m: np.ndarray  # (3,) midpoint of lower wishbone inboard pickups
    lower_axis: np.ndarray  # (3,) unit hinge axis (fwd - aft)
    lower_out_m: np.ndarray  # (3,) lower outboard ball joint
    rocker_pivot_m: np.ndarray  # (3,) chassis bellcrank revolute pivot
    rocker_axis: np.ndarray  # (3,) unit bellcrank hinge axis (+X)
    rocker_arm_m: float
    steering_axis_unit: np.ndarray  # (3,) kingpin unit vector (lower_out -> upper_out)
    rack_axis: np.ndarray  # (3,) steering rack slide axis (+Y)
    nominal_dz_dq_lower: float  # linearized d(hub_z)/d(q_lower) [m/rad]
    nominal_dsteer_drack: float  # linearized d(steer)/d(q_rack) [rad/m] (0 if unsteered)

    @property
    def nominal_lengths(self) -> np.ndarray:
        return np.array([lk.length_m for lk in self.links], dtype=np.float64)

    @property
    def link_names(self) -> tuple[str, ...]:
        return tuple(lk.name for lk in self.links)


@dataclass(frozen=True)
class CarGeometry:
    """Suspension geometry for all four corners of one car asset."""

    asset_id: str
    car_number: int
    wheelbase_m: float
    body_offset_m: np.ndarray
    corners: dict[str, CornerGeometry]
    compression_limits_m: tuple[float, float] = (-0.045, 0.045)
    front_steer_limits_rad: tuple[float, float] = (-0.42, 0.42)


def normalize(vec: np.ndarray) -> np.ndarray:
    v = np.asarray(vec, dtype=np.float64)
    n = float(np.linalg.norm(v))
    if n < 1.0e-12:
        raise ValueError(f"Cannot normalize near-zero vector: {v}")
    return v / n


def derive_rocker_pivot(
    in_rod_m: np.ndarray,
    out_rod_m: np.ndarray,
    arm_m: float = DEFAULT_ROCKER_ARM_M,
) -> tuple[np.ndarray, np.ndarray]:
    """Derive a non-singular inboard bellcrank/rocker pivot and axis (+X).

    The rocker arm is placed perpendicular to the pushrod/pullrod projection in
    the car Y-Z plane and directed inboard toward the chassis centerline (`y -> 0`)
    so the bellcrank sits strictly inside the monocoque/gearbox envelope and
    operates near exact tangency (maximum mechanical advantage) at nominal ride.
    Mirroring Y between left and right corners yields exact Y-mirror symmetry.
    """
    p_in = np.asarray(in_rod_m, dtype=np.float64)
    p_out = np.asarray(out_rod_m, dtype=np.float64)
    rod_vec = p_out - p_in
    yz_norm = float(np.hypot(rod_vec[1], rod_vec[2]))
    if yz_norm < 1.0e-9:
        raise ValueError(f"Pushrod/pullrod has degenerate Y-Z projection: {rod_vec}")
    uy = rod_vec[1] / yz_norm
    uz = rod_vec[2] / yz_norm

    # Two unit vectors in Y-Z perpendicular to (0, uy, uz):
    cand_a = np.array([0.0, -uz, uy], dtype=np.float64)
    cand_b = np.array([0.0, uz, -uy], dtype=np.float64)

    # Pick the candidate pointing strictly inboard toward Y = 0.
    side_sign = 1.0 if p_in[1] >= 0.0 else -1.0
    if cand_a[1] * side_sign < 0.0:
        arm_dir = cand_a
    elif cand_b[1] * side_sign < 0.0:
        arm_dir = cand_b
    else:
        # Rod is purely vertical in Y-Z; point inboard along -side_sign * Y.
        arm_dir = np.array([0.0, -side_sign, 0.0], dtype=np.float64)

    # Clamp arm length if needed so pivot does not cross centerline into opposite side.
    # For W09 front pushrod (y=0.090) and rear pullrod (y=0.130), arm_m=0.075 keeps |y| >= 0.03 m.
    pivot = p_in + arm_m * arm_dir
    axis = np.array([1.0, 0.0, 0.0], dtype=np.float64)
    return pivot, axis


def _build_corner_geometry(
    corner: str,
    hub_m: np.ndarray,
    steered: bool,
    raw_links: list[dict[str, Any]] | tuple[dict[str, Any], ...],
    rocker_arm_m: float = DEFAULT_ROCKER_ARM_M,
) -> CornerGeometry:
    if len(raw_links) != LINKS_PER_CORNER:
        raise ValueError(f"Corner {corner} must have exactly {LINKS_PER_CORNER} links, got {len(raw_links)}")

    links: list[LinkGeometry] = []
    for item in raw_links:
        p_in = np.asarray(item["in_m"], dtype=np.float64)
        p_out = np.asarray(item["out_m"], dtype=np.float64)
        computed_len = float(np.linalg.norm(p_out - p_in))
        manifest_len = float(item["length_m"]) if "length_m" in item else computed_len
        if abs(computed_len - manifest_len) > 1.0e-5:
            raise ValueError(
                f"Corner {corner} link {item['name']} length mismatch: "
                f"||out-in||={computed_len:.8f} vs manifest={manifest_len:.8f}"
            )
        inboard_joint = str(item.get("inboard_joint", "fixed_ball"))
        links.append(
            LinkGeometry(
                name=str(item["name"]),
                path=str(item.get("path", f"Corners/{corner}/Links/{item['name']}")),
                in_m=p_in,
                out_m=p_out,
                length_m=computed_len,
                inboard_joint=inboard_joint,
            )
        )

    upper_fwd, upper_aft, lower_fwd, lower_aft, rod, tie = links

    if not np.allclose(upper_fwd.out_m, upper_aft.out_m, atol=1.0e-7):
        raise ValueError(f"Corner {corner} upper wishbone outboard points do not coincide")
    if not np.allclose(lower_fwd.out_m, lower_aft.out_m, atol=1.0e-7):
        raise ValueError(f"Corner {corner} lower wishbone outboard points do not coincide")

    upper_pivot = 0.5 * (upper_fwd.in_m + upper_aft.in_m)
    upper_axis = normalize(upper_fwd.in_m - upper_aft.in_m)
    upper_out = upper_fwd.out_m.copy()

    lower_pivot = 0.5 * (lower_fwd.in_m + lower_aft.in_m)
    lower_axis = normalize(lower_fwd.in_m - lower_aft.in_m)
    lower_out = lower_fwd.out_m.copy()

    rocker_pivot, rocker_axis = derive_rocker_pivot(rod.in_m, rod.out_m, arm_m=rocker_arm_m)
    steering_axis_unit = normalize(upper_out - lower_out)
    rack_axis = np.array([0.0, 1.0, 0.0], dtype=np.float64)

    # Linearized sensitivity of lower outboard Z to lower wishbone angle about lower_axis:
    v_lower = np.cross(lower_axis, lower_out - lower_pivot)
    nominal_dz_dq_lower = float(v_lower[2])

    # Linearized sensitivity of upright steer angle (+Z) to rack Y displacement (+Y):
    if steered or tie.inboard_joint == "rack":
        u_tie = normalize(tie.out_m - tie.in_m)
        d_out_dsteer = np.cross(steering_axis_unit, tie.out_m - lower_out)
        denom = float(np.dot(u_tie, d_out_dsteer))
        if abs(denom) < 1.0e-9:
            raise ValueError(f"Corner {corner} track rod is singular with respect to kingpin axis")
        nominal_dsteer_drack = float(u_tie[1] / denom)
    else:
        nominal_dsteer_drack = 0.0

    return CornerGeometry(
        corner=corner,
        steered=bool(steered or tie.inboard_joint == "rack"),
        hub_m=np.asarray(hub_m, dtype=np.float64),
        links=tuple(links),
        upper_pivot_m=upper_pivot,
        upper_axis=upper_axis,
        upper_out_m=upper_out,
        lower_pivot_m=lower_pivot,
        lower_axis=lower_axis,
        lower_out_m=lower_out,
        rocker_pivot_m=rocker_pivot,
        rocker_axis=rocker_axis,
        rocker_arm_m=float(rocker_arm_m),
        steering_axis_unit=steering_axis_unit,
        rack_axis=rack_axis,
        nominal_dz_dq_lower=nominal_dz_dq_lower,
        nominal_dsteer_drack=nominal_dsteer_drack,
    )


def _mirror_links_right(left_links: tuple[dict[str, Any], ...], corner: str) -> list[dict[str, Any]]:
    mirrored: list[dict[str, Any]] = []
    for item in left_links:
        p_in = [item["in_m"][0], -item["in_m"][1], item["in_m"][2]]
        p_out = [item["out_m"][0], -item["out_m"][1], item["out_m"][2]]
        mirrored.append(
            {
                "name": item["name"],
                "path": f"Corners/{corner}/Links/{item['name']}",
                "in_m": p_in,
                "out_m": p_out,
                "inboard_joint": item["inboard_joint"],
            }
        )
    return mirrored


def default_w09_geometry(
    asset_id: str = "W09_44",
    car_number: int = 44,
    rocker_arm_m: float = DEFAULT_ROCKER_ARM_M,
) -> CarGeometry:
    """Return exact W09 #44 nominal suspension geometry without reading disk."""
    fl_hub = np.array(_DEFAULT_FRONT_LEFT_HUB, dtype=np.float64)
    fr_hub = np.array([fl_hub[0], -fl_hub[1], fl_hub[2]], dtype=np.float64)
    rl_hub = np.array(_DEFAULT_REAR_LEFT_HUB, dtype=np.float64)
    rr_hub = np.array([rl_hub[0], -rl_hub[1], rl_hub[2]], dtype=np.float64)

    corners = {
        "FL": _build_corner_geometry("FL", fl_hub, True, _DEFAULT_FRONT_LEFT_LINKS, rocker_arm_m),
        "FR": _build_corner_geometry("FR", fr_hub, True, _mirror_links_right(_DEFAULT_FRONT_LEFT_LINKS, "FR"), rocker_arm_m),
        "RL": _build_corner_geometry("RL", rl_hub, False, _DEFAULT_REAR_LEFT_LINKS, rocker_arm_m),
        "RR": _build_corner_geometry("RR", rr_hub, False, _mirror_links_right(_DEFAULT_REAR_LEFT_LINKS, "RR"), rocker_arm_m),
    }
    return CarGeometry(
        asset_id=asset_id,
        car_number=int(car_number),
        wheelbase_m=3.725,
        body_offset_m=np.array([1.70, 0.0, 0.290], dtype=np.float64),
        corners=corners,
    )


def load_manifest_geometries(
    manifest_path: str | Path,
    rocker_arm_m: float = DEFAULT_ROCKER_ARM_M,
) -> dict[str, CarGeometry]:
    """Load all car geometries keyed by asset_id from `cars/manifest.json`."""
    path = Path(manifest_path)
    raw = json.loads(path.read_text(encoding="utf-8"))
    result: dict[str, CarGeometry] = {}
    for asset_id, entry in raw.items():
        if not isinstance(entry, dict) or "wheels" not in entry:
            continue
        wheels = entry["wheels"]
        corners: dict[str, CornerGeometry] = {}
        for corner in CORNERS:
            w = wheels[corner]
            corners[corner] = _build_corner_geometry(
                corner=corner,
                hub_m=np.asarray(w["center_m"], dtype=np.float64),
                steered=bool(w.get("steered", corner in ("FL", "FR"))),
                raw_links=w["links"],
                rocker_arm_m=rocker_arm_m,
            )
        limits = entry.get("limits", {})
        comp_lim = tuple(float(v) for v in limits.get("compression_m", (-0.045, 0.045)))
        steer_lim = tuple(float(v) for v in limits.get("front_steer_rad", (-0.42, 0.42)))
        result[asset_id] = CarGeometry(
            asset_id=asset_id,
            car_number=int(entry["number"]),
            wheelbase_m=float(entry.get("wheelbase_m", 3.725)),
            body_offset_m=np.asarray(entry.get("body_offset_m", [1.70, 0.0, 0.290]), dtype=np.float64),
            corners=corners,
            compression_limits_m=(comp_lim[0], comp_lim[1]),
            front_steer_limits_rad=(steer_lim[0], steer_lim[1]),
        )
    return result


def load_car_geometry(
    car_id_or_number: str | int,
    manifest_path: str | Path | None = None,
    rocker_arm_m: float = DEFAULT_ROCKER_ARM_M,
) -> CarGeometry:
    """Resolve a car geometry by asset_id (e.g. 'W09_44') or race number (e.g. 44)."""
    if manifest_path is not None and Path(manifest_path).is_file():
        geoms = load_manifest_geometries(manifest_path, rocker_arm_m=rocker_arm_m)
        if isinstance(car_id_or_number, str) and car_id_or_number in geoms:
            return geoms[car_id_or_number]
        try:
            target_num = int(car_id_or_number)
        except (TypeError, ValueError):
            target_num = None
        if target_num is not None:
            for g in geoms.values():
                if g.car_number == target_num:
                    return g
        raise KeyError(f"Car {car_id_or_number!r} not found in manifest {manifest_path}")

    # Fallback to exact built-in W09 #44 defaults when no manifest path is given.
    if isinstance(car_id_or_number, int):
        return default_w09_geometry(asset_id=f"CAR_{car_id_or_number}", car_number=car_id_or_number, rocker_arm_m=rocker_arm_m)
    return default_w09_geometry(asset_id=str(car_id_or_number), car_number=44, rocker_arm_m=rocker_arm_m)


# ---------------------------------------------------------------------------
# Pure-NumPy quaternion (`xyzw`) and SE(3) rigid-transform utilities
# ---------------------------------------------------------------------------


def quat_normalize(q: np.ndarray) -> np.ndarray:
    """Normalize `xyzw` quaternion(s) with canonical positive scalar sign when w ~ 0 safe."""
    arr = np.asarray(q, dtype=np.float64)
    n = np.linalg.norm(arr, axis=-1, keepdims=True)
    safe = np.where(n > 1.0e-15, n, 1.0)
    out = arr / safe
    # Replace degenerate zero quaternions with identity [0, 0, 0, 1].
    if np.any(n <= 1.0e-15):
        ident = np.zeros_like(out)
        ident[..., 3] = 1.0
        out = np.where(n > 1.0e-15, out, ident)
    return out


def quat_to_matrix(q: np.ndarray) -> np.ndarray:
    """Convert `xyzw` quaternion(s) of shape `(..., 4)` to `(..., 3, 3)` rotation matrix."""
    qn = quat_normalize(q)
    x = qn[..., 0]
    y = qn[..., 1]
    z = qn[..., 2]
    w = qn[..., 3]

    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z

    r00 = 1.0 - 2.0 * (yy + zz)
    r01 = 2.0 * (xy - wz)
    r02 = 2.0 * (xz + wy)

    r10 = 2.0 * (xy + wz)
    r11 = 1.0 - 2.0 * (xx + zz)
    r12 = 2.0 * (yz - wx)

    r20 = 2.0 * (xz - wy)
    r21 = 2.0 * (yz + wx)
    r22 = 1.0 - 2.0 * (xx + yy)

    return np.stack(
        [
            np.stack([r00, r01, r02], axis=-1),
            np.stack([r10, r11, r12], axis=-1),
            np.stack([r20, r21, r22], axis=-1),
        ],
        axis=-2,
    )


def quat_rotate_vec(q: np.ndarray, v: np.ndarray) -> np.ndarray:
    """Rotate vector(s) `v` `(..., 3)` by `xyzw` quaternion(s) `q` `(..., 4)`."""
    qn = quat_normalize(q)
    qv = qn[..., :3]
    qw = qn[..., 3:4]
    vv = np.asarray(v, dtype=np.float64)
    t = 2.0 * np.cross(qv, vv)
    return vv + qw * t + np.cross(qv, t)


def quat_from_axis_angle(axis: np.ndarray, angle_rad: float) -> np.ndarray:
    """Build a unit `xyzw` quaternion rotating right-handedly about `axis` by `angle_rad`."""
    u = normalize(axis)
    half = 0.5 * float(angle_rad)
    s = float(np.sin(half))
    c = float(np.cos(half))
    return np.array([u[0] * s, u[1] * s, u[2] * s, c], dtype=np.float64)


def quat_signed_angle_about_axis(q: np.ndarray, axis: np.ndarray) -> float:
    """Extract signed rotation angle (rad) of `xyzw` quaternion `q` about unit `axis`."""
    qn = quat_normalize(q)
    u = normalize(axis)
    proj = float(np.dot(qn[:3], u))
    w = float(qn[3])
    if w < 0.0:
        proj = -proj
        w = -w
    return float(2.0 * np.arctan2(proj, w))


def quat_slerp(q0: np.ndarray, q1: np.ndarray, alpha: float) -> np.ndarray:
    """Shortest-arc SLERP between `xyzw` quaternion array(s) `q0` and `q1`."""
    a = quat_normalize(q0)
    b = quat_normalize(q1)
    dot = np.sum(a * b, axis=-1, keepdims=True)
    b = np.where(dot < 0.0, -b, b)
    dot = np.clip(np.abs(dot), 0.0, 1.0)

    t = float(alpha)
    theta = np.arccos(dot)
    sin_theta = np.sin(theta)
    use_lerp = sin_theta < 1.0e-6

    w0 = np.where(use_lerp, 1.0 - t, np.sin((1.0 - t) * theta) / np.where(use_lerp, 1.0, sin_theta))
    w1 = np.where(use_lerp, t, np.sin(t * theta) / np.where(use_lerp, 1.0, sin_theta))
    return quat_normalize(w0 * a + w1 * b)


def transform_point(pos: np.ndarray, quat_xyzw: np.ndarray, local_point: np.ndarray) -> np.ndarray:
    """Apply rigid transform `(pos, quat_xyzw)` to `local_point`."""
    return np.asarray(pos, dtype=np.float64) + quat_rotate_vec(quat_xyzw, local_point)


def compose_local_to_world(
    asset_pos: np.ndarray,
    chassis_quat_xyzw: np.ndarray,
    local_points: np.ndarray,
) -> np.ndarray:
    """Map car-local points `(..., 3)` into world space via `(asset_pos, chassis_quat_xyzw)`.

    Supports broadcasting:
    - `asset_pos`: `[T, C, 3]`
    - `chassis_quat_xyzw`: `[T, C, 4]`
    - `local_points`: `[T, C, ..., 3]` (e.g. `[T, C, 4, 6, 3]` or `[T, C, 4, 3]`)
    """
    pts = np.asarray(local_points, dtype=np.float64)
    p0 = np.asarray(asset_pos, dtype=np.float64)
    q0 = quat_normalize(chassis_quat_xyzw)
    extra_dims = pts.ndim - p0.ndim
    if extra_dims < 0:
        raise ValueError(f"local_points ndim ({pts.ndim}) < asset_pos ndim ({p0.ndim})")
    expand_shape_p = p0.shape[:-1] + (1,) * extra_dims + (3,)
    expand_shape_q = q0.shape[:-1] + (1,) * extra_dims + (4,)
    return p0.reshape(expand_shape_p) + quat_rotate_vec(q0.reshape(expand_shape_q), pts)


def upright_steer_angle_rad(upright_quat_xyzw: np.ndarray) -> float:
    """Measure wheel steer angle (+Z left turn, rad) from upright delta quaternion.

    The upright's nominal axle/spin axis is `+Y = (0, 1, 0)`. After rotating by
    camber `gamma` about X and steer `delta` about Z, the axle vector becomes
    `(-sin(delta)*cos(gamma), cos(delta)*cos(gamma), sin(gamma))`, so
    `atan2(-a_x, a_y)` recovers `delta` cleanly without camber crosstalk.
    """
    axle = quat_rotate_vec(upright_quat_xyzw, np.array([0.0, 1.0, 0.0], dtype=np.float64))
    return float(np.arctan2(-axle[0], axle[1]))
