"""CLI connecting PhysX vehicle cache NPZ to Newton closed-loop suspension solver.

Reads a PhysX vehicle cache (`setup/physx/demo.npz` or `setup/physx/race.npz`)
and `cars/manifest.json`, solves all active corners through genuine Newton
`SolverXPBD` closed-loop multi-body constraints, composes car-local and world
endpoints (`link_in_world`, `link_out_world`, `upright_pos_world`), audits every
fixed-length and joint constraint, and writes the linkage NPZ + JSON report.

Also supports `--sweep` for standalone full-envelope kinematics tests without a
PhysX cache.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import time
from typing import Any

import numpy as np

if __package__ in (None, ""):
    _PKG_DIR = Path(__file__).resolve().parent
    if str(_PKG_DIR) not in sys.path:
        sys.path.insert(0, str(_PKG_DIR))
    from api import validate_linkage_cache
    from geometry import (
        CORNERS,
        LINKS_PER_CORNER,
        CarGeometry,
        CornerGeometry,
        compose_local_to_world,
        default_w09_geometry,
        load_car_geometry,
    )
    from solver import BatchedSuspensionSolver
else:
    from .api import validate_linkage_cache
    from .geometry import (
        CORNERS,
        LINKS_PER_CORNER,
        CarGeometry,
        CornerGeometry,
        compose_local_to_world,
        default_w09_geometry,
        load_car_geometry,
    )
    from .solver import BatchedSuspensionSolver


def _default_manifest_path() -> Path | None:
    """Locate `bahrain-2018/cars/manifest.json` relative to this module if present."""
    cand = Path(__file__).resolve().parents[2] / "cars" / "manifest.json"
    return cand if cand.is_file() else None


def _resolve_car_geometries(
    car_numbers: np.ndarray,
    manifest_path: Path | None,
) -> list[CarGeometry]:
    mpath = manifest_path if manifest_path is not None else _default_manifest_path()
    geoms: list[CarGeometry] = []
    for num in car_numbers.tolist():
        geoms.append(load_car_geometry(int(num), mpath))
    return geoms


def solve_physx_cache(
    physx_path: Path,
    out_path: Path,
    *,
    manifest_path: Path | None = None,
    report_path: Path | None = None,
    device: str = "cuda:0",
    selected_cars: list[int] | None = None,
    selected_corners: list[str] | None = None,
    xpbd_iterations: int = 80,
    stride: int = 1,
    max_frames: int | None = None,
    use_cuda_graph: bool = False,
) -> dict[str, Any]:
    """Solve all frames of a PhysX NPZ cache via Newton `SolverXPBD` and write NPZ + report."""
    t_wall_start = time.perf_counter()
    with np.load(physx_path, allow_pickle=False) as px:
        time_all = np.asarray(px["time"], dtype=np.float64)
        cars_all = np.asarray(px["car"], dtype=np.int64)
        wheel_all = np.asarray(px["wheel"]).astype(str)
        asset_pos_all = np.asarray(px["asset_pos"], dtype=np.float64)
        quat_all = np.asarray(px["quat"], dtype=np.float64)
        comp_all = np.asarray(px["compression"], dtype=np.float64)
        steer_all = np.asarray(px["wheel_steer"], dtype=np.float64)

    if tuple(wheel_all.tolist()) != CORNERS:
        raise ValueError(f"Expected wheel order {CORNERS}, got {tuple(wheel_all.tolist())}")

    # Frame selection
    frame_indices = np.arange(0, len(time_all), max(1, int(stride)), dtype=np.int64)
    if max_frames is not None and max_frames > 0:
        frame_indices = frame_indices[: int(max_frames)]

    # Car selection
    if selected_cars:
        car_slots = []
        for req_car in selected_cars:
            m = np.where(cars_all == int(req_car))[0]
            if len(m) != 1:
                raise KeyError(f"Requested car {req_car} not found in PhysX cache cars={cars_all.tolist()}")
            car_slots.append(int(m[0]))
        car_idx = np.array(car_slots, dtype=np.int64)
    else:
        car_idx = np.arange(len(cars_all), dtype=np.int64)

    # Corner selection
    active_corner_names = list(CORNERS) if not selected_corners else [c.upper() for c in selected_corners]
    for cname in active_corner_names:
        if cname not in CORNERS:
            raise ValueError(f"Invalid corner name {cname!r}; expected subset of {CORNERS}")
    corners_solved = np.array([c in active_corner_names for c in CORNERS], dtype=bool)
    active_corner_indices = [i for i, flag in enumerate(corners_solved) if flag]

    times = time_all[frame_indices]
    cars = cars_all[car_idx]
    asset_pos = asset_pos_all[np.ix_(frame_indices, car_idx)]  # (T, C, 3)
    chassis_quat = quat_all[np.ix_(frame_indices, car_idx)]  # (T, C, 4)
    comp_in = comp_all[np.ix_(frame_indices, car_idx)]  # (T, C, 4)
    steer_in = steer_all[np.ix_(frame_indices, car_idx)]  # (T, C, 4)

    T = int(len(times))
    C = int(len(cars))
    car_geoms = _resolve_car_geometries(cars, manifest_path)
    asset_ids = np.array([g.asset_id for g in car_geoms], dtype="U32")

    # Build batched list of active (car, corner) instances for one GPU/CPU Newton model.
    batch_corners: list[CornerGeometry] = []
    batch_map: list[tuple[int, int]] = []  # (car_slot, corner_slot)
    for c_slot, cg_car in enumerate(car_geoms):
        for k_slot in active_corner_indices:
            batch_corners.append(cg_car.corners[CORNERS[k_slot]])
            batch_map.append((c_slot, k_slot))

    print(
        f"[newton_link] Initializing BatchedSuspensionSolver: "
        f"T={T} frames, C={C} cars ({cars.tolist()}), corners={active_corner_names}, "
        f"batch={len(batch_corners)}, device={device}, xpbd_iters={xpbd_iterations}",
        flush=True,
    )
    t_init_start = time.perf_counter()
    solver = BatchedSuspensionSolver(
        batch_corners,
        device=device,
        xpbd_iterations=xpbd_iterations,
        use_cuda_graph=use_cuda_graph,
    )
    t_init_sec = time.perf_counter() - t_init_start
    print(
        f"[newton_link] Model & Jacobian calibrated in {t_init_sec:.2f}s "
        f"on {solver.device_info['device_alias']} ({solver.device_info['device_name']}) "
        f"newton={solver.device_info['newton_version']} warp={solver.device_info['warp_version']}",
        flush=True,
    )

    # Preallocate output arrays (filled with nominal geometry for any unsolved corners).
    link_name = np.empty((4, LINKS_PER_CORNER), dtype="U32")
    for k_slot, cname in enumerate(CORNERS):
        for l_i, lk in enumerate(car_geoms[0].corners[cname].links):
            link_name[k_slot, l_i] = lk.name

    nominal_length = np.zeros((C, 4, LINKS_PER_CORNER), dtype=np.float64)
    link_in = np.zeros((T, C, 4, LINKS_PER_CORNER, 3), dtype=np.float64)
    link_out = np.zeros((T, C, 4, LINKS_PER_CORNER, 3), dtype=np.float64)
    link_quat = np.zeros((T, C, 4, LINKS_PER_CORNER, 4), dtype=np.float64)
    link_quat[..., 3] = 1.0
    upright_pos = np.zeros((T, C, 4, 3), dtype=np.float64)
    upright_quat = np.zeros((T, C, 4, 4), dtype=np.float64)
    upright_quat[..., 3] = 1.0
    upright_steer = np.zeros((T, C, 4), dtype=np.float64)
    rack_slide = np.zeros((T, C, 4), dtype=np.float64)
    rocker_angle = np.zeros((T, C, 4), dtype=np.float64)
    wishbone_angle = np.zeros((T, C, 4, 2), dtype=np.float64)
    length_error = np.zeros((T, C, 4, LINKS_PER_CORNER), dtype=np.float64)
    joint_error = np.zeros((T, C, 4), dtype=np.float64)
    compression_error = np.zeros((T, C, 4), dtype=np.float64)
    steer_error = np.zeros((T, C, 4), dtype=np.float64)

    for c_slot, cg_car in enumerate(car_geoms):
        for k_slot, cname in enumerate(CORNERS):
            cg = cg_car.corners[cname]
            nominal_length[c_slot, k_slot] = cg.nominal_lengths
            if not corners_solved[k_slot]:
                for l_i, lk in enumerate(cg.links):
                    link_in[:, c_slot, k_slot, l_i] = lk.in_m
                    link_out[:, c_slot, k_slot, l_i] = lk.out_m
                upright_pos[:, c_slot, k_slot] = cg.hub_m

    t_solve_start = time.perf_counter()
    total_outer_iters = 0
    total_xpbd_passes = 0
    target_comp_buf = np.zeros(len(batch_corners), dtype=np.float64)
    target_steer_buf = np.zeros(len(batch_corners), dtype=np.float64)

    for t_i in range(T):
        for b_i, (c_slot, k_slot) in enumerate(batch_map):
            target_comp_buf[b_i] = comp_in[t_i, c_slot, k_slot]
            target_steer_buf[b_i] = steer_in[t_i, c_slot, k_slot]

        res = solver.solve_targets(target_comp_buf, target_steer_buf)
        total_outer_iters += res.outer_iters
        total_xpbd_passes += res.xpbd_passes

        for b_i, (c_slot, k_slot) in enumerate(batch_map):
            link_in[t_i, c_slot, k_slot] = res.link_in[b_i]
            link_out[t_i, c_slot, k_slot] = res.link_out[b_i]
            link_quat[t_i, c_slot, k_slot] = res.link_quat[b_i]
            upright_pos[t_i, c_slot, k_slot] = res.upright_pos[b_i]
            upright_quat[t_i, c_slot, k_slot] = res.upright_quat[b_i]
            upright_steer[t_i, c_slot, k_slot] = res.upright_steer[b_i]
            rack_slide[t_i, c_slot, k_slot] = res.rack_slide[b_i]
            rocker_angle[t_i, c_slot, k_slot] = res.rocker_angle[b_i]
            wishbone_angle[t_i, c_slot, k_slot] = res.wishbone_angle[b_i]
            length_error[t_i, c_slot, k_slot] = res.length_error[b_i]
            joint_error[t_i, c_slot, k_slot] = res.joint_error[b_i]
            compression_error[t_i, c_slot, k_slot] = res.compression_error[b_i]
            steer_error[t_i, c_slot, k_slot] = res.steer_error[b_i]

        if (t_i + 1) % 200 == 0 or (t_i + 1) == T:
            elapsed = time.perf_counter() - t_solve_start
            cur_len_mm = float(np.max(np.abs(length_error[: t_i + 1, :, corners_solved]))) * 1000.0
            cur_jnt_mm = float(np.max(joint_error[: t_i + 1, :, corners_solved])) * 1000.0
            print(
                f"[newton_link] frame {t_i + 1}/{T} ({elapsed:.2f}s) "
                f"max_len_err={cur_len_mm:.4f}mm max_joint_err={cur_jnt_mm:.4f}mm "
                f"avg_outer={total_outer_iters / (t_i + 1):.2f}",
                flush=True,
            )

    t_solve_sec = time.perf_counter() - t_solve_start

    # Compose world-space coordinates from PhysX asset_pos + chassis_quat (xyzw).
    link_in_world = compose_local_to_world(asset_pos, chassis_quat, link_in)
    link_out_world = compose_local_to_world(asset_pos, chassis_quat, link_out)
    upright_pos_world = compose_local_to_world(asset_pos, chassis_quat, upright_pos)

    solver_meta = {
        **solver.metadata(),
        "physx_source": str(physx_path),
        "manifest_source": str(manifest_path if manifest_path is not None else (_default_manifest_path() or "builtin")),
        "frames": T,
        "stride": int(stride),
        "init_sec": round(t_init_sec, 4),
        "solve_sec": round(t_solve_sec, 4),
        "avg_outer_iters": round(total_outer_iters / max(T, 1), 3),
        "avg_xpbd_passes": round(total_xpbd_passes / max(T, 1), 3),
    }

    out_path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        out_path,
        time=times,
        car=cars,
        asset_id=asset_ids,
        wheel=np.array(CORNERS, dtype="U2"),
        corners_solved=corners_solved,
        link_name=link_name,
        nominal_length=nominal_length,
        link_in=link_in,
        link_out=link_out,
        link_quat=link_quat,
        upright_pos=upright_pos,
        upright_quat=upright_quat,
        upright_steer=upright_steer,
        link_in_world=link_in_world,
        link_out_world=link_out_world,
        upright_pos_world=upright_pos_world,
        rack_slide=rack_slide,
        rocker_angle=rocker_angle,
        wishbone_angle=wishbone_angle,
        length_error=length_error,
        joint_error=joint_error,
        compression_error=compression_error,
        steer_error=steer_error,
        solver_meta=np.array(json.dumps(solver_meta)),
    )

    # Run independent pure-NumPy cache audit on the written NPZ.
    audit = validate_linkage_cache(
        out_path,
        physx_npz_path=physx_path if (stride == 1 and max_frames is None and not selected_cars) else None,
    )

    per_corner_stats: dict[str, dict[str, float]] = {}
    for k_slot in active_corner_indices:
        cname = CORNERS[k_slot]
        per_corner_stats[cname] = {
            "max_length_error_mm": float(np.max(np.abs(length_error[:, :, k_slot]))) * 1000.0,
            "max_joint_error_mm": float(np.max(joint_error[:, :, k_slot])) * 1000.0,
            "max_compression_error_mm": float(np.max(np.abs(compression_error[:, :, k_slot]))) * 1000.0,
            "max_steer_error_deg": float(np.rad2deg(np.max(np.abs(steer_error[:, :, k_slot])))),
            "peak_rocker_angle_deg": float(np.rad2deg(np.max(np.abs(rocker_angle[:, :, k_slot])))),
            "peak_rack_slide_mm": float(np.max(np.abs(rack_slide[:, :, k_slot]))) * 1000.0,
            "peak_upright_steer_deg": float(np.rad2deg(np.max(np.abs(upright_steer[:, :, k_slot])))),
        }

    report: dict[str, Any] = {
        "status": "PASS" if audit["passed"] else "FAIL",
        "out_npz": str(out_path),
        "out_npz_bytes": int(out_path.stat().st_size),
        "total_wall_sec": round(time.perf_counter() - t_wall_start, 3),
        "audit": audit,
        "per_corner": per_corner_stats,
        "input_ranges": {
            "compression_min_mm": float(np.min(comp_in[:, :, corners_solved])) * 1000.0,
            "compression_max_mm": float(np.max(comp_in[:, :, corners_solved])) * 1000.0,
            "front_steer_min_deg": float(np.rad2deg(np.min(steer_in[:, :, :2]))),
            "front_steer_max_deg": float(np.rad2deg(np.max(steer_in[:, :, :2]))),
        },
    }

    if report_path is not None:
        report_path.parent.mkdir(parents=True, exist_ok=True)
        report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")

    return report


def run_envelope_sweep(
    out_path: Path,
    *,
    manifest_path: Path | None = None,
    report_path: Path | None = None,
    device: str = "cuda:0",
    xpbd_iterations: int = 80,
    steps: int = 121,
) -> dict[str, Any]:
    """Standalone smooth full-envelope kinematics sweep (`±0.045 m`, `±0.42 rad`) in Newton."""
    mpath = manifest_path if manifest_path is not None else _default_manifest_path()
    car = load_car_geometry("W09_44", mpath) if mpath is not None else default_w09_geometry()
    corners = [car.corners[c] for c in CORNERS]
    solver = BatchedSuspensionSolver(corners, device=device, xpbd_iterations=xpbd_iterations)

    t = np.linspace(0.0, 2.0, int(steps), dtype=np.float64)
    comp_wave = 0.045 * np.sin(2.0 * np.pi * t / 2.0)
    steer_wave = 0.42 * np.sin(4.0 * np.pi * t / 2.0)

    T = len(t)
    C = 1
    link_in = np.zeros((T, C, 4, LINKS_PER_CORNER, 3), dtype=np.float64)
    link_out = np.zeros((T, C, 4, LINKS_PER_CORNER, 3), dtype=np.float64)
    link_quat = np.zeros((T, C, 4, LINKS_PER_CORNER, 4), dtype=np.float64)
    upright_pos = np.zeros((T, C, 4, 3), dtype=np.float64)
    upright_quat = np.zeros((T, C, 4, 4), dtype=np.float64)
    upright_steer = np.zeros((T, C, 4), dtype=np.float64)
    rack_slide = np.zeros((T, C, 4), dtype=np.float64)
    rocker_angle = np.zeros((T, C, 4), dtype=np.float64)
    wishbone_angle = np.zeros((T, C, 4, 2), dtype=np.float64)
    length_error = np.zeros((T, C, 4, LINKS_PER_CORNER), dtype=np.float64)
    joint_error = np.zeros((T, C, 4), dtype=np.float64)
    compression_error = np.zeros((T, C, 4), dtype=np.float64)
    steer_error = np.zeros((T, C, 4), dtype=np.float64)

    for i in range(T):
        tc = np.array([comp_wave[i], -comp_wave[i], comp_wave[i], -comp_wave[i]], dtype=np.float64)
        ts = np.array([steer_wave[i], steer_wave[i], 0.0, 0.0], dtype=np.float64)
        res = solver.solve_targets(tc, ts)
        link_in[i, 0] = res.link_in
        link_out[i, 0] = res.link_out
        link_quat[i, 0] = res.link_quat
        upright_pos[i, 0] = res.upright_pos
        upright_quat[i, 0] = res.upright_quat
        upright_steer[i, 0] = res.upright_steer
        rack_slide[i, 0] = res.rack_slide
        rocker_angle[i, 0] = res.rocker_angle
        wishbone_angle[i, 0] = res.wishbone_angle
        length_error[i, 0] = res.length_error
        joint_error[i, 0] = res.joint_error
        compression_error[i, 0] = res.compression_error
        steer_error[i, 0] = res.steer_error

    link_name = np.array([[lk.name for lk in car.corners[c].links] for c in CORNERS], dtype="U32")
    nominal_length = np.array([[car.corners[c].nominal_lengths for c in CORNERS]], dtype=np.float64)
    solver_meta = {**solver.metadata(), "mode": "envelope_sweep", "steps": T}

    out_path.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        out_path,
        time=t,
        car=np.array([car.car_number], dtype=np.int64),
        asset_id=np.array([car.asset_id], dtype="U32"),
        wheel=np.array(CORNERS, dtype="U2"),
        corners_solved=np.array([True, True, True, True], dtype=bool),
        link_name=link_name,
        nominal_length=nominal_length,
        link_in=link_in,
        link_out=link_out,
        link_quat=link_quat,
        upright_pos=upright_pos,
        upright_quat=upright_quat,
        upright_steer=upright_steer,
        link_in_world=link_in.copy(),
        link_out_world=link_out.copy(),
        upright_pos_world=upright_pos.copy(),
        rack_slide=rack_slide,
        rocker_angle=rocker_angle,
        wishbone_angle=wishbone_angle,
        length_error=length_error,
        joint_error=joint_error,
        compression_error=compression_error,
        steer_error=steer_error,
        solver_meta=np.array(json.dumps(solver_meta)),
    )

    audit = validate_linkage_cache(out_path)
    report = {
        "status": "PASS" if audit["passed"] else "FAIL",
        "mode": "envelope_sweep",
        "out_npz": str(out_path),
        "audit": audit,
    }
    if report_path is not None:
        report_path.parent.mkdir(parents=True, exist_ok=True)
        report_path.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    return report


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Solve F1 suspension linkage from PhysX NPZ via Newton SolverXPBD.")
    parser.add_argument("--physx", "--in", dest="physx", type=Path, default=None, help="Input PhysX NPZ cache path.")
    parser.add_argument("--out", type=Path, required=True, help="Output linkage NPZ path.")
    parser.add_argument("--manifest", type=Path, default=None, help="Path to cars/manifest.json (auto-discovered if omitted).")
    parser.add_argument("--report", type=Path, default=None, help="Optional JSON validation report path.")
    parser.add_argument("--device", default="cuda:0", help="Warp/Newton device (e.g. cuda:0 or cpu).")
    parser.add_argument("--cars", type=int, nargs="+", default=None, help="Optional subset of race car numbers.")
    parser.add_argument("--corners", type=str, nargs="+", default=None, help="Optional subset of corners (FL FR RL RR).")
    parser.add_argument("--xpbd-iters", type=int, default=80, help="XPBD constraint iterations per pass.")
    parser.add_argument("--stride", type=int, default=1, help="Frame stride over input PhysX cache.")
    parser.add_argument("--max-frames", type=int, default=None, help="Optional frame cap for quick smoke tests.")
    parser.add_argument("--cuda-graph", action="store_true", help="Opt-in CUDA graph capture for SolverXPBD passes.")
    parser.add_argument("--sweep", action="store_true", help="Run standalone ±45 mm / ±0.42 rad envelope sweep without PhysX cache.")
    args = parser.parse_args(argv)

    if args.sweep:
        report = run_envelope_sweep(
            out_path=args.out,
            manifest_path=args.manifest,
            report_path=args.report,
            device=args.device,
            xpbd_iterations=args.xpbd_iters,
        )
    else:
        if args.physx is None:
            parser.error("--physx PATH is required unless --sweep is specified")
        report = solve_physx_cache(
            physx_path=args.physx,
            out_path=args.out,
            manifest_path=args.manifest,
            report_path=args.report,
            device=args.device,
            selected_cars=args.cars,
            selected_corners=args.corners,
            xpbd_iterations=args.xpbd_iters,
            stride=args.stride,
            max_frames=args.max_frames,
            use_cuda_graph=args.cuda_graph,
        )

    print(json.dumps(report, indent=2), flush=True)
    return 0 if report["status"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
