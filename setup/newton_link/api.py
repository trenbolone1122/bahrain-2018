"""Pure-NumPy consumer API for Newton linkage caches (`demo_links.npz`, `race_links.npz`).

This module NEVER imports `newton` or `warp` at module import time, so USD rig
scripts (`cars/rig.py`), `setup/demo.py`, and reconstruction camera passes can
load, sample, and audit linkage caches in any Python+NumPy environment.
"""

from __future__ import annotations

import json
from pathlib import Path
import sys
from typing import Any

import numpy as np

if __package__ in (None, ""):
    _PKG_DIR = Path(__file__).resolve().parent
    if str(_PKG_DIR) not in sys.path:
        sys.path.insert(0, str(_PKG_DIR))
    from geometry import CORNERS, LINKS_PER_CORNER, compose_local_to_world, quat_normalize, quat_slerp
else:
    from .geometry import CORNERS, LINKS_PER_CORNER, compose_local_to_world, quat_normalize, quat_slerp

REQUIRED_CACHE_KEYS: tuple[str, ...] = (
    "time",
    "car",
    "asset_id",
    "wheel",
    "corners_solved",
    "link_name",
    "nominal_length",
    "link_in",
    "link_out",
    "link_quat",
    "upright_pos",
    "upright_quat",
    "link_in_world",
    "link_out_world",
    "upright_pos_world",
    "rack_slide",
    "rocker_angle",
    "wishbone_angle",
    "length_error",
    "joint_error",
    "compression_error",
    "steer_error",
    "solver_meta",
)


class LinkageCache:
    """In-memory reader and interpolator for a Newton-solved suspension linkage NPZ."""

    def __init__(self, path: str | Path) -> None:
        self.path = Path(path)
        with np.load(self.path, allow_pickle=False) as data:
            missing = [k for k in REQUIRED_CACHE_KEYS if k not in data]
            if missing:
                raise KeyError(f"Linkage cache {self.path} missing required keys: {missing}")
            self.time = np.asarray(data["time"], dtype=np.float64)
            self.car = np.asarray(data["car"], dtype=np.int64)
            self.asset_id = np.asarray(data["asset_id"]).astype(str)
            self.wheel = np.asarray(data["wheel"]).astype(str)
            self.corners_solved = np.asarray(data["corners_solved"], dtype=bool)
            self.link_name = np.asarray(data["link_name"]).astype(str)
            self.nominal_length = np.asarray(data["nominal_length"], dtype=np.float64)
            self.link_in = np.asarray(data["link_in"], dtype=np.float64)
            self.link_out = np.asarray(data["link_out"], dtype=np.float64)
            self.link_quat = np.asarray(data["link_quat"], dtype=np.float64)
            self.upright_pos = np.asarray(data["upright_pos"], dtype=np.float64)
            self.upright_quat = np.asarray(data["upright_quat"], dtype=np.float64)
            self.link_in_world = np.asarray(data["link_in_world"], dtype=np.float64)
            self.link_out_world = np.asarray(data["link_out_world"], dtype=np.float64)
            self.upright_pos_world = np.asarray(data["upright_pos_world"], dtype=np.float64)
            self.rack_slide = np.asarray(data["rack_slide"], dtype=np.float64)
            self.rocker_angle = np.asarray(data["rocker_angle"], dtype=np.float64)
            self.wishbone_angle = np.asarray(data["wishbone_angle"], dtype=np.float64)
            self.length_error = np.asarray(data["length_error"], dtype=np.float64)
            self.joint_error = np.asarray(data["joint_error"], dtype=np.float64)
            self.compression_error = np.asarray(data["compression_error"], dtype=np.float64)
            self.steer_error = np.asarray(data["steer_error"], dtype=np.float64)
            self.upright_steer = (
                np.asarray(data["upright_steer"], dtype=np.float64)
                if "upright_steer" in data
                else np.zeros_like(self.steer_error)
            )
            raw_meta = data["solver_meta"].item() if data["solver_meta"].ndim == 0 else str(data["solver_meta"])
            self.solver_meta: dict[str, Any] = json.loads(str(raw_meta))

        if self.time.ndim != 1 or len(self.time) == 0:
            raise ValueError(f"Invalid time array shape: {self.time.shape}")
        if len(self.time) > 1 and not np.all(np.diff(self.time) > 0.0):
            raise ValueError("Linkage cache time array must be strictly increasing")

    @property
    def num_frames(self) -> int:
        return int(self.time.shape[0])

    @property
    def num_cars(self) -> int:
        return int(self.car.shape[0])

    def car_index(self, car: int | str = 0) -> int:
        """Resolve a car by asset_id (e.g. 'W09_44'), race number (e.g. 44), or slot index."""
        if isinstance(car, str):
            matches = np.where(self.asset_id == car)[0]
            if len(matches) == 1:
                return int(matches[0])
            raise KeyError(f"Car asset_id {car!r} not in cache {self.asset_id.tolist()}")
        val = int(car)
        matches = np.where(self.car == val)[0]
        if len(matches) == 1:
            return int(matches[0])
        if 0 <= val < self.num_cars:
            return val
        raise KeyError(f"Car {car!r} not found in cache cars={self.car.tolist()}")

    def _interp_indices(self, t: float) -> tuple[int, int, float]:
        t_val = float(t)
        if t_val <= float(self.time[0]):
            return 0, 0, 0.0
        if t_val >= float(self.time[-1]):
            last = self.num_frames - 1
            return last, last, 0.0
        i1 = int(np.searchsorted(self.time, t_val, side="right"))
        i0 = i1 - 1
        dt = float(self.time[i1] - self.time[i0])
        alpha = (t_val - float(self.time[i0])) / dt if dt > 0.0 else 0.0
        return i0, i1, float(np.clip(alpha, 0.0, 1.0))

    def frame(self, frame_idx: int, car: int | str = 0) -> dict[str, np.ndarray]:
        """Return exact car-local `CarRig.drive(..., links=...)` payload for one frame."""
        c = self.car_index(car)
        i = int(frame_idx)
        return {
            "in_m": self.link_in[i, c].copy(),
            "out_m": self.link_out[i, c].copy(),
            "quat": self.link_quat[i, c].copy(),
            "upright_pos": self.upright_pos[i, c].copy(),
            "upright_quat": self.upright_quat[i, c].copy(),
        }

    def sample(self, t: float, car: int | str = 0) -> dict[str, np.ndarray]:
        """Interpolate car-local `CarRig.drive(..., links=...)` payload at time `t` [s]."""
        c = self.car_index(car)
        i0, i1, alpha = self._interp_indices(t)
        if i0 == i1 or alpha <= 0.0:
            return self.frame(i0, c)
        if alpha >= 1.0:
            return self.frame(i1, c)
        w0 = 1.0 - alpha
        w1 = alpha
        return {
            "in_m": w0 * self.link_in[i0, c] + w1 * self.link_in[i1, c],
            "out_m": w0 * self.link_out[i0, c] + w1 * self.link_out[i1, c],
            "quat": quat_slerp(self.link_quat[i0, c], self.link_quat[i1, c], alpha),
            "upright_pos": w0 * self.upright_pos[i0, c] + w1 * self.upright_pos[i1, c],
            "upright_quat": quat_slerp(self.upright_quat[i0, c], self.upright_quat[i1, c], alpha),
        }

    def sample_world(self, t: float, car: int | str = 0) -> dict[str, np.ndarray]:
        """Interpolate world-space link endpoints and upright centers at time `t` [s]."""
        c = self.car_index(car)
        i0, i1, alpha = self._interp_indices(t)
        if i0 == i1 or alpha <= 0.0:
            return {
                "link_in_world": self.link_in_world[i0, c].copy(),
                "link_out_world": self.link_out_world[i0, c].copy(),
                "upright_pos_world": self.upright_pos_world[i0, c].copy(),
            }
        w0 = 1.0 - alpha
        w1 = alpha
        return {
            "link_in_world": w0 * self.link_in_world[i0, c] + w1 * self.link_in_world[i1, c],
            "link_out_world": w0 * self.link_out_world[i0, c] + w1 * self.link_out_world[i1, c],
            "upright_pos_world": w0 * self.upright_pos_world[i0, c] + w1 * self.upright_pos_world[i1, c],
        }


def load_links_frame(npz_path: str | Path, frame_idx: int, car: int | str = 0) -> dict[str, np.ndarray]:
    """Convenience one-shot loader returning `CarRig.drive(..., links=...)` dict for one frame."""
    return LinkageCache(npz_path).frame(frame_idx, car=car)


def sample_links(npz_path: str | Path, t: float, car: int | str = 0) -> dict[str, np.ndarray]:
    """Convenience one-shot loader returning interpolated `CarRig.drive(..., links=...)` dict."""
    return LinkageCache(npz_path).sample(t, car=car)


def validate_linkage_cache(
    npz_path: str | Path,
    *,
    physx_npz_path: str | Path | None = None,
    max_length_error_m: float = 5.0e-4,
    max_joint_error_m: float = 5.0e-4,
    max_compression_error_m: float = 5.0e-4,
    max_steer_error_rad: float = 3.0e-3,
) -> dict[str, Any]:
    """Independent pure-NumPy auditor for a linkage NPZ cache.

    Checks schema, shapes, finite numbers, unit quaternions, actual Euclidean
    fixed-length preservation in BOTH local and world frames, and optional
    consistency with the source PhysX cache (`asset_pos`, `quat`).
    """
    cache = LinkageCache(npz_path)
    T = cache.num_frames
    C = cache.num_cars
    active = cache.corners_solved
    if active.shape != (4,) or not np.any(active):
        raise ValueError(f"Invalid corners_solved mask: {active}")

    expected_shapes = {
        "link_in": (T, C, 4, LINKS_PER_CORNER, 3),
        "link_out": (T, C, 4, LINKS_PER_CORNER, 3),
        "link_quat": (T, C, 4, LINKS_PER_CORNER, 4),
        "upright_pos": (T, C, 4, 3),
        "upright_quat": (T, C, 4, 4),
        "link_in_world": (T, C, 4, LINKS_PER_CORNER, 3),
        "link_out_world": (T, C, 4, LINKS_PER_CORNER, 3),
        "upright_pos_world": (T, C, 4, 3),
        "nominal_length": (C, 4, LINKS_PER_CORNER),
        "length_error": (T, C, 4, LINKS_PER_CORNER),
        "joint_error": (T, C, 4),
        "compression_error": (T, C, 4),
        "steer_error": (T, C, 4),
    }
    for name, shp in expected_shapes.items():
        arr = getattr(cache, name)
        if arr.shape != shp:
            raise ValueError(f"Array {name} shape {arr.shape} != expected {shp}")
        if not np.isfinite(arr).all():
            raise ValueError(f"Array {name} contains non-finite values")

    # Recompute lengths independently from stored endpoints (local & world).
    local_len = np.linalg.norm(cache.link_out[:, :, active] - cache.link_in[:, :, active], axis=-1)
    world_len = np.linalg.norm(cache.link_out_world[:, :, active] - cache.link_in_world[:, :, active], axis=-1)
    nom_len = cache.nominal_length[None, :, active, :]
    recomputed_local_err = float(np.max(np.abs(local_len - nom_len)))
    recomputed_world_err = float(np.max(np.abs(world_len - nom_len)))
    stored_len_err = float(np.max(np.abs(cache.length_error[:, :, active])))
    max_joint_err = float(np.max(np.abs(cache.joint_error[:, :, active])))
    max_comp_err = float(np.max(np.abs(cache.compression_error[:, :, active])))
    max_steer_err = float(np.max(np.abs(cache.steer_error[:, :, active])))

    lq_norm_err = float(np.max(np.abs(np.linalg.norm(cache.link_quat[:, :, active], axis=-1) - 1.0)))
    uq_norm_err = float(np.max(np.abs(np.linalg.norm(cache.upright_quat[:, :, active], axis=-1) - 1.0)))

    world_transform_err = 0.0
    if physx_npz_path is not None:
        with np.load(physx_npz_path, allow_pickle=False) as px:
            if len(px["time"]) == T and px["asset_pos"].shape[1] == C:
                re_in_w = compose_local_to_world(px["asset_pos"], px["quat"], cache.link_in)
                re_out_w = compose_local_to_world(px["asset_pos"], px["quat"], cache.link_out)
                world_transform_err = max(
                    float(np.max(np.abs(re_in_w[:, :, active] - cache.link_in_world[:, :, active]))),
                    float(np.max(np.abs(re_out_w[:, :, active] - cache.link_out_world[:, :, active]))),
                )

    passed = (
        recomputed_local_err <= max_length_error_m
        and recomputed_world_err <= max_length_error_m
        and max_joint_err <= max_joint_error_m
        and max_comp_err <= max_compression_error_m
        and max_steer_err <= max_steer_error_rad
        and lq_norm_err <= 1.0e-5
        and uq_norm_err <= 1.0e-5
        and world_transform_err <= 1.0e-5
    )

    return {
        "passed": bool(passed),
        "frames": T,
        "cars": cache.car.tolist(),
        "asset_ids": cache.asset_id.tolist(),
        "corners_solved": [CORNERS[i] for i in range(4) if active[i]],
        "max_length_error_m": recomputed_local_err,
        "max_length_error_mm": recomputed_local_err * 1000.0,
        "max_world_length_error_m": recomputed_world_err,
        "max_world_length_error_mm": recomputed_world_err * 1000.0,
        "stored_length_error_m": stored_len_err,
        "max_joint_error_m": max_joint_err,
        "max_joint_error_mm": max_joint_err * 1000.0,
        "max_compression_error_m": max_comp_err,
        "max_compression_error_mm": max_comp_err * 1000.0,
        "max_steer_error_rad": max_steer_err,
        "max_steer_error_deg": float(np.rad2deg(max_steer_err)),
        "max_quat_norm_error": max(lq_norm_err, uq_norm_err),
        "max_world_transform_consistency_m": world_transform_err,
        "solver_meta": cache.solver_meta,
    }


def run_linkage_pass(
    physx_npz: str | Path,
    out_npz: str | Path,
    *,
    manifest_path: str | Path | None = None,
    report_path: str | Path | None = None,
    device: str = "cuda:0",
    cars: list[int] | None = None,
    corners: list[str] | None = None,
    xpbd_iterations: int = 80,
    stride: int = 1,
    max_frames: int | None = None,
    use_cuda_graph: bool = False,
) -> dict[str, Any]:
    """Programmatic entry point for Stage 01 & Stage 03 camera-matched reconstruction."""
    if __package__ in (None, ""):
        from solve_cache import solve_physx_cache  # noqa: PLC0415
    else:
        from .solve_cache import solve_physx_cache  # noqa: PLC0415

    return solve_physx_cache(
        physx_path=Path(physx_npz),
        out_path=Path(out_npz),
        manifest_path=Path(manifest_path) if manifest_path is not None else None,
        report_path=Path(report_path) if report_path is not None else None,
        device=device,
        selected_cars=cars,
        selected_corners=corners,
        xpbd_iterations=xpbd_iterations,
        stride=stride,
        max_frames=max_frames,
        use_cuda_graph=use_cuda_graph,
    )
