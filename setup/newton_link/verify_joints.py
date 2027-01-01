"""Stage 01 headless Newton joint and closed-loop suspension verification CLI.

Verifies the actual Newton v1.9.0 (`SolverXPBD`) toolchain on the requested device
(and optionally compares CUDA vs CPU parity via `--also-cpu`):
1. Revolute hinge joint: pendulum swings under gravity while preserving pivot
   distance and planar hinge axis.
2. Prismatic sliding joint: slider translates under gravity while preserving
   linear axis, orientation lock, and travel bounds.
3. Ball joint: spherical pendulum swings in 3D while preserving exact rigid
   tether length to pivot.
4. Closed-loop planar 4-bar linkage: driven kinematic crank drives dynamic coupler
   and rocker through an explicit loop-closing BALL joint with fixed link lengths.
5. W09 #44 F1 suspension corners (`FL`, `FR`, `RL`, `RR`): actual
   `BatchedSuspensionSolver` tested across full `±0.040 m` heave and `±0.35 rad`
   front steer, checking fixed-length errors, joint anchor gaps, chassis pickup
   stationarity, and L/R mirror symmetry.

Refuses silent CUDA -> CPU fallback: requesting `--device cuda:0` raises an error
if CUDA is unavailable.
"""

from __future__ import annotations

import argparse
import inspect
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
    from geometry import CORNERS, default_w09_geometry, load_car_geometry, quat_rotate_vec, transform_point
    from solver import BatchedSuspensionSolver, resolve_newton_device
else:
    from .geometry import CORNERS, default_w09_geometry, load_car_geometry, quat_rotate_vec, transform_point
    from .solver import BatchedSuspensionSolver, resolve_newton_device


def _make_xpbd_solver(wp, newton, model, **kwargs):
    det_mode = getattr(wp, "DeterministicMode", None)
    if (
        det_mode is not None
        and hasattr(det_mode, "RUN_TO_RUN")
        and "deterministic" in inspect.signature(newton.solvers.SolverXPBD.__init__).parameters
    ):
        kwargs["deterministic"] = det_mode.RUN_TO_RUN
    return newton.solvers.SolverXPBD(model, **kwargs)


def _test_basic_joints(device_str: str) -> dict[str, Any]:
    """Run headless revolute, prismatic, and ball joint checks in Newton SolverXPBD."""
    import warp as wp  # noqa: PLC0415
    import newton  # noqa: PLC0415

    dev, dev_info = resolve_newton_device(device_str)
    builder = newton.ModelBuilder(up_axis=newton.Axis.Z, gravity=(0.0, 0.0, -9.81))

    def mat_i(val: float):
        return wp.mat33(val, 0.0, 0.0, 0.0, val, 0.0, 0.0, 0.0, val)

    # 1) Revolute pendulum (hinge axis +X at (0, -2, 2), bar length 0.75 m)
    rev_piv = np.array([0.0, -2.0, 2.0], dtype=np.float64)
    rev_len = 0.75
    b_rev = builder.add_link(
        xform=wp.transform(wp.vec3(0.0, -2.0 + rev_len, 2.0), wp.quat_identity()),
        mass=1.0,
        inertia=mat_i(0.05),
        com=wp.vec3(0.0, 0.0, 0.0),
        label="rev_pendulum",
    )
    j_rev = builder.add_joint_revolute(
        parent=-1,
        child=b_rev,
        axis=wp.vec3(1.0, 0.0, 0.0),
        parent_xform=wp.transform(wp.vec3(*rev_piv.tolist()), wp.quat_identity()),
        child_xform=wp.transform(wp.vec3(0.0, -rev_len, 0.0), wp.quat_identity()),
        label="j_rev",
    )
    builder.add_articulation([j_rev], label="art_rev")

    # 2) Prismatic slider (slides along +Z from (0, 0, 2), limits [-0.30, +0.30])
    pri_orig = np.array([0.0, 0.0, 2.0], dtype=np.float64)
    b_pri = builder.add_link(
        xform=wp.transform(wp.vec3(*pri_orig.tolist()), wp.quat_identity()),
        mass=1.0,
        inertia=mat_i(0.05),
        com=wp.vec3(0.0, 0.0, 0.0),
        label="pri_slider",
    )
    j_pri = builder.add_joint_prismatic(
        parent=-1,
        child=b_pri,
        axis=wp.vec3(0.0, 0.0, 1.0),
        parent_xform=wp.transform(wp.vec3(*pri_orig.tolist()), wp.quat_identity()),
        child_xform=wp.transform(wp.vec3(0.0, 0.0, 0.0), wp.quat_identity()),
        limit_lower=-0.30,
        limit_upper=0.30,
        label="j_pri",
    )
    builder.add_articulation([j_pri], label="art_pri")

    # 3) Ball spherical pendulum (pivot at (0, +2, 2), tether 0.75 m, tilted off-axis)
    ball_piv = np.array([0.0, 2.0, 2.0], dtype=np.float64)
    ball_len = 0.75
    b_ball = builder.add_link(
        xform=wp.transform(wp.vec3(0.35, 2.0 + 0.45, 2.0 - 0.4873397), wp.quat_identity()),
        mass=1.0,
        inertia=mat_i(0.05),
        com=wp.vec3(0.0, 0.0, 0.0),
        label="ball_pendulum",
    )
    j_ball = builder.add_joint_ball(
        parent=-1,
        child=b_ball,
        parent_xform=wp.transform(wp.vec3(*ball_piv.tolist()), wp.quat_identity()),
        child_xform=wp.transform(wp.vec3(0.0, 0.0, ball_len), wp.quat_identity()),
        label="j_ball",
    )
    builder.add_articulation([j_ball], label="art_ball")

    model = builder.finalize(device=dev)
    solver = _make_xpbd_solver(
        wp,
        newton,
        model,
        iterations=24,
        joint_linear_relaxation=0.5,
        joint_angular_relaxation=0.4,
        joint_linear_compliance=0.0,
        joint_angular_compliance=0.0,
        angular_damping=0.0,
    )

    state_0 = model.state()
    state_1 = model.state()
    control = model.control()

    # Initialize revolute at horizontal (0.0 rad) and ball slightly swung out in X+Y.
    q_init = model.joint_q.numpy().copy()
    q_ball_start = int(model.joint_q_start.numpy()[j_ball])
    q_tilt = wp.quat_rpy(0.55, 0.35, 0.0)
    q_init[q_ball_start : q_ball_start + 4] = [q_tilt[0], q_tilt[1], q_tilt[2], q_tilt[3]]
    state_0.joint_q.assign(q_init)
    state_0.joint_qd.zero_()
    newton.eval_fk(model, state_0.joint_q, state_0.joint_qd, state_0)

    dt = 1.0 / 240.0
    steps = 120
    max_rev_len_err = 0.0
    max_rev_axis_err = 0.0
    max_pri_offaxis_err = 0.0
    max_pri_rot_err = 0.0
    max_ball_len_err = 0.0
    pri_z_min = float("inf")
    rev_z_min = float("inf")
    ball_z_min = float("inf")

    for _ in range(steps):
        state_0.clear_forces()
        solver.step(state_0, state_1, control, None, dt)
        state_0, state_1 = state_1, state_0

        bq = state_0.body_q.numpy().astype(np.float64)
        # Revolute checks
        p_rev = bq[b_rev, :3]
        q_rev = bq[b_rev, 3:7]
        rev_anchor = transform_point(p_rev, q_rev, np.array([0.0, -rev_len, 0.0]))
        max_rev_len_err = max(max_rev_len_err, float(np.linalg.norm(rev_anchor - rev_piv)))
        rev_axis_cur = quat_rotate_vec(q_rev, np.array([1.0, 0.0, 0.0]))
        max_rev_axis_err = max(max_rev_axis_err, float(np.linalg.norm(np.cross(rev_axis_cur, np.array([1.0, 0.0, 0.0])))))
        rev_z_min = min(rev_z_min, float(p_rev[2]))

        # Prismatic checks
        p_pri = bq[b_pri, :3]
        q_pri = bq[b_pri, 3:7]
        pri_off = np.hypot(p_pri[0] - pri_orig[0], p_pri[1] - pri_orig[1])
        max_pri_offaxis_err = max(max_pri_offaxis_err, float(pri_off))
        pri_rot = 2.0 * np.arccos(float(np.clip(abs(q_pri[3]), 0.0, 1.0)))
        max_pri_rot_err = max(max_pri_rot_err, float(pri_rot))
        pri_z_min = min(pri_z_min, float(p_pri[2]))

        # Ball checks
        p_ball = bq[b_ball, :3]
        q_ball = bq[b_ball, 3:7]
        ball_anchor = transform_point(p_ball, q_ball, np.array([0.0, 0.0, ball_len]))
        max_ball_len_err = max(max_ball_len_err, float(np.linalg.norm(ball_anchor - ball_piv)))
        ball_z_min = min(ball_z_min, float(p_ball[2]))

    pri_travel = float(pri_orig[2] - pri_z_min)
    rev_drop = float(rev_piv[2] - rev_z_min)
    ball_drop = float(ball_piv[2] - ball_z_min)

    passed = (
        max_rev_len_err < 5.0e-4
        and max_rev_axis_err < 1.0e-3
        and rev_drop > 0.35
        and max_pri_offaxis_err < 5.0e-4
        and max_pri_rot_err < 1.0e-3
        and 0.25 < pri_travel < 0.32
        and max_ball_len_err < 5.0e-4
        and ball_drop > 0.65
    )
    return {
        "passed": bool(passed),
        "device": dev_info,
        "revolute_max_anchor_err_m": max_rev_len_err,
        "revolute_max_axis_err_rad": max_rev_axis_err,
        "revolute_swing_drop_m": rev_drop,
        "prismatic_max_offaxis_err_m": max_pri_offaxis_err,
        "prismatic_max_rot_err_rad": max_pri_rot_err,
        "prismatic_travel_m": pri_travel,
        "ball_max_anchor_err_m": max_ball_len_err,
        "ball_swing_drop_m": ball_drop,
    }


def _test_closed_four_bar(device_str: str) -> dict[str, Any]:
    """Run a closed-loop 4-bar test with kinematic crank + loop-closing BALL joint."""
    import warp as wp  # noqa: PLC0415
    import newton  # noqa: PLC0415

    dev, _ = resolve_newton_device(device_str)
    builder = newton.ModelBuilder(up_axis=newton.Axis.Z, gravity=(0.0, 0.0, 0.0))

    def mat_i(val: float):
        return wp.mat33(val, 0.0, 0.0, 0.0, val, 0.0, 0.0, 0.0, val)

    # Parallel 4-bar in X-Z plane: crank L=0.25 at x=0, coupler L=0.50, rocker L=0.25 at x=0.50
    L_arm = 0.25
    L_bar = 0.50
    z0 = 1.0

    b_crank = builder.add_link(
        xform=wp.transform(wp.vec3(0.0, 0.0, z0), wp.quat_identity()),
        mass=1.0,
        inertia=mat_i(0.03),
        com=wp.vec3(0.0, 0.0, 0.0),
        is_kinematic=True,
        label="crank",
    )
    b_coupler = builder.add_link(
        xform=wp.transform(wp.vec3(0.5 * L_bar, 0.0, z0 - L_arm), wp.quat_identity()),
        mass=1.0,
        inertia=mat_i(0.04),
        com=wp.vec3(0.0, 0.0, 0.0),
        label="coupler",
    )
    b_rocker = builder.add_link(
        xform=wp.transform(wp.vec3(L_bar, 0.0, z0), wp.quat_identity()),
        mass=1.0,
        inertia=mat_i(0.03),
        com=wp.vec3(0.0, 0.0, 0.0),
        label="rocker",
    )

    j_crank = builder.add_joint_revolute(
        parent=-1,
        child=b_crank,
        axis=wp.vec3(0.0, 1.0, 0.0),
        parent_xform=wp.transform(wp.vec3(0.0, 0.0, z0), wp.quat_identity()),
        child_xform=wp.transform(wp.vec3(0.0, 0.0, 0.0), wp.quat_identity()),
        label="j_crank",
    )
    j_coupler = builder.add_joint_revolute(
        parent=b_crank,
        child=b_coupler,
        axis=wp.vec3(0.0, 1.0, 0.0),
        parent_xform=wp.transform(wp.vec3(0.0, 0.0, -L_arm), wp.quat_identity()),
        child_xform=wp.transform(wp.vec3(-0.5 * L_bar, 0.0, 0.0), wp.quat_identity()),
        label="j_coupler",
    )
    j_rocker = builder.add_joint_revolute(
        parent=-1,
        child=b_rocker,
        axis=wp.vec3(0.0, 1.0, 0.0),
        parent_xform=wp.transform(wp.vec3(L_bar, 0.0, z0), wp.quat_identity()),
        child_xform=wp.transform(wp.vec3(0.0, 0.0, 0.0), wp.quat_identity()),
        label="j_rocker",
    )
    builder.add_articulation([j_crank, j_coupler, j_rocker], label="four_bar")
    # Loop-closing BALL joint outside add_articulation().
    builder.add_joint_ball(
        parent=b_coupler,
        child=b_rocker,
        parent_xform=wp.transform(wp.vec3(0.5 * L_bar, 0.0, 0.0), wp.quat_identity()),
        child_xform=wp.transform(wp.vec3(0.0, 0.0, -L_arm), wp.quat_identity()),
        label="j_loop_close",
    )

    model = builder.finalize(device=dev)
    solver = _make_xpbd_solver(
        wp,
        newton,
        model,
        iterations=60,
        joint_linear_relaxation=0.3,
        joint_angular_relaxation=0.3,
        joint_linear_compliance=0.0,
        joint_angular_compliance=0.0,
        angular_damping=0.0,
    )
    state_0 = model.state()
    state_1 = model.state()
    control = model.control()
    newton.eval_fk(model, model.joint_q, model.joint_qd, state_0)

    q_host = model.joint_q.numpy().copy()
    qd_host = np.zeros_like(model.joint_qd.numpy())
    q_crank_idx = int(model.joint_q_start.numpy()[j_crank])

    angles = np.linspace(0.0, 0.55, 25)
    max_loop_gap = 0.0
    max_len_err = 0.0
    max_rocker_track_err = 0.0
    for theta in angles:
        q_host[q_crank_idx] = np.float32(theta)
        state_0.joint_q.assign(q_host)
        state_0.joint_qd.assign(qd_host)
        newton.eval_fk(
            model,
            state_0.joint_q,
            state_0.joint_qd,
            state_0,
            body_flag_filter=newton.BodyFlags.KINEMATIC,
        )
        for _ in range(3):
            state_0.clear_forces()
            state_0.body_qd.zero_()
            solver.step(state_0, state_1, control, None, 1.0 / 120.0)
            state_0, state_1 = state_1, state_0

        bq = state_0.body_q.numpy().astype(np.float64)
        p_c_end = transform_point(bq[b_coupler, :3], bq[b_coupler, 3:7], np.array([0.5 * L_bar, 0.0, 0.0]))
        p_r_end = transform_point(bq[b_rocker, :3], bq[b_rocker, 3:7], np.array([0.0, 0.0, -L_arm]))
        p_c_start = transform_point(bq[b_coupler, :3], bq[b_coupler, 3:7], np.array([-0.5 * L_bar, 0.0, 0.0]))
        gap = float(np.linalg.norm(p_c_end - p_r_end))
        coupler_len_err = abs(float(np.linalg.norm(p_r_end - p_c_start)) - L_bar)
        # Parallel 4-bar: rocker angle equals crank angle.
        q_rk = bq[b_rocker, 3:7]
        rocker_ang = float(2.0 * np.arctan2(q_rk[1], q_rk[3]))
        max_loop_gap = max(max_loop_gap, gap)
        max_len_err = max(max_len_err, coupler_len_err)
        max_rocker_track_err = max(max_rocker_track_err, abs(rocker_ang - float(theta)))

    passed = max_loop_gap < 2.0e-4 and max_len_err < 2.0e-4 and max_rocker_track_err < 1.0e-2
    return {
        "passed": bool(passed),
        "max_loop_gap_m": max_loop_gap,
        "max_coupler_length_err_m": max_len_err,
        "max_rocker_angle_err_rad": max_rocker_track_err,
    }


def _test_f1_corners(device_str: str, manifest_path: Path | None) -> tuple[dict[str, Any], dict[str, np.ndarray]]:
    """Run full-envelope W09 #44 4-corner suspension verification in Newton SolverXPBD."""
    car = load_car_geometry("W09_44", manifest_path) if manifest_path is not None else default_w09_geometry()
    corners = [car.corners[c] for c in CORNERS]
    solver = BatchedSuspensionSolver(corners, device=device_str, xpbd_iterations=80)

    # Smooth path sweeping nominal -> full jounce -> rebound -> full left/right steer -> combined corners.
    waypoints = [
        (0.000, 0.000),
        (0.020, 0.000),
        (0.040, 0.000),
        (0.000, 0.000),
        (-0.020, 0.000),
        (-0.040, 0.000),
        (0.000, 0.000),
        (0.000, 0.180),
        (0.000, 0.350),
        (0.025, 0.350),
        (-0.025, 0.350),
        (0.000, 0.000),
        (0.000, -0.180),
        (0.000, -0.350),
        (0.025, -0.350),
        (-0.025, -0.350),
        (0.000, 0.000),
    ]

    max_len_err = 0.0
    max_joint_err = 0.0
    max_comp_err = 0.0
    max_steer_err = 0.0
    max_chassis_in_drift = 0.0
    max_sym_err = 0.0
    snapshots: list[np.ndarray] = []

    nominal_fixed_in = np.array(
        [[cg.links[i].in_m for i in range(4)] for cg in corners], dtype=np.float64
    )

    for comp_val, steer_val in waypoints:
        tc = np.array([comp_val, comp_val, comp_val, comp_val], dtype=np.float64)
        ts = np.array([steer_val, steer_val, 0.0, 0.0], dtype=np.float64)
        res = solver.solve_targets(tc, ts)
        max_len_err = max(max_len_err, float(np.max(np.abs(res.length_error))))
        max_joint_err = max(max_joint_err, float(np.max(res.joint_error)))
        max_comp_err = max(max_comp_err, float(np.max(np.abs(res.compression_error))))
        max_steer_err = max(max_steer_err, float(np.max(np.abs(res.steer_error))))
        drift = float(np.max(np.linalg.norm(res.link_in[:, :4, :] - nominal_fixed_in, axis=-1)))
        max_chassis_in_drift = max(max_chassis_in_drift, drift)

        # Mirror symmetry check on symmetric pure-heave waypoints (steer == 0).
        if abs(steer_val) < 1.0e-9:
            for l_i, r_i in ((0, 1), (2, 3)):
                mirror_out = res.link_out[r_i].copy()
                mirror_out[:, 1] *= -1.0
                max_sym_err = max(max_sym_err, float(np.max(np.linalg.norm(res.link_out[l_i] - mirror_out, axis=-1))))

        snapshots.append(res.link_out.copy())

    passed = (
        max_len_err < 5.0e-4
        and max_joint_err < 5.0e-4
        and max_comp_err < 5.0e-4
        and max_steer_err < 3.0e-3
        and max_chassis_in_drift < 2.0e-4
        and max_sym_err < 5.0e-4
    )
    report = {
        "passed": bool(passed),
        "waypoints_tested": len(waypoints),
        "solver_meta": solver.metadata(),
        "max_length_error_m": max_len_err,
        "max_length_error_mm": max_len_err * 1000.0,
        "max_joint_error_m": max_joint_err,
        "max_joint_error_mm": max_joint_err * 1000.0,
        "max_compression_error_m": max_comp_err,
        "max_compression_error_mm": max_comp_err * 1000.0,
        "max_steer_error_rad": max_steer_err,
        "max_steer_error_deg": float(np.rad2deg(max_steer_err)),
        "max_chassis_inboard_drift_m": max_chassis_in_drift,
        "max_lr_symmetry_error_m": max_sym_err,
    }
    return report, {"link_out_snapshots": np.stack(snapshots, axis=0)}


def _run_suite_on_device(device_str: str, manifest_path: Path | None) -> tuple[dict[str, Any], dict[str, np.ndarray]]:
    t0 = time.perf_counter()
    basic = _test_basic_joints(device_str)
    four_bar = _test_closed_four_bar(device_str)
    f1, snaps = _test_f1_corners(device_str, manifest_path)
    elapsed = time.perf_counter() - t0
    passed = bool(basic["passed"] and four_bar["passed"] and f1["passed"])
    return (
        {
            "passed": passed,
            "elapsed_sec": elapsed,
            "basic_joints": basic,
            "closed_four_bar": four_bar,
            "f1_w09_corners": f1,
        },
        snaps,
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Verify Newton v1.9.0 joint & closed-loop suspension toolchain.")
    parser.add_argument("--device", default="cuda:0", help="Primary Warp/Newton device (e.g. cuda:0 or cpu).")
    parser.add_argument(
        "--also-cpu",
        action="store_true",
        help="Also run the full suite on CPU and check CUDA-vs-CPU numerical parity.",
    )
    parser.add_argument(
        "--manifest",
        type=Path,
        default=None,
        help="Optional path to cars/manifest.json (defaults to built-in W09 #44 geometry if omitted).",
    )
    parser.add_argument(
        "--out",
        "--report",
        dest="report",
        type=Path,
        default=None,
        help="Optional path to write JSON verification report.",
    )
    args = parser.parse_args(argv)

    primary, primary_snaps = _run_suite_on_device(args.device, args.manifest)
    summary: dict[str, Any] = {
        "status": "PASS" if primary["passed"] else "FAIL",
        "primary_device": args.device,
        "primary": primary,
    }

    if args.also_cpu and args.device != "cpu":
        cpu_res, cpu_snaps = _run_suite_on_device("cpu", args.manifest)
        parity_max_diff_m = float(
            np.max(np.linalg.norm(primary_snaps["link_out_snapshots"] - cpu_snaps["link_out_snapshots"], axis=-1))
        )
        parity_ok = parity_max_diff_m < 5.0e-4
        summary["cpu"] = cpu_res
        summary["cuda_vs_cpu_parity"] = {
            "passed": bool(parity_ok),
            "max_link_out_diff_m": parity_max_diff_m,
            "max_link_out_diff_mm": parity_max_diff_m * 1000.0,
        }
        if not (primary["passed"] and cpu_res["passed"] and parity_ok):
            summary["status"] = "FAIL"

    text = json.dumps(summary, indent=2)
    print(text)
    if args.report is not None:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        args.report.write_text(text + "\n", encoding="utf-8")

    return 0 if summary["status"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
