"""Genuine closed-loop multi-body Newton `SolverXPBD` suspension corner solver.

Each F1 corner (`FL`, `FR`, `RL`, `RR`) is modeled as an exact constrained
closed-loop rigid-body mechanism in car-local asset coordinates (`gravity = 0`,
zero duplicate spring/damper forces):

- Kinematic root `b_lower` (lower wishbone, REVOLUTE on chassis about `in_fwd - in_aft`).
- Dynamic `b_upright` (wheel upright / hub carrier, body origin at exact nominal
  hub center `hub_m`, connected to `b_lower` by BALL joint at `lower_out`).
- Dynamic `b_upper` (upper wishbone, REVOLUTE on chassis about `in_fwd - in_aft`,
  closed onto `b_upright` via loop-closing BALL joint at `upper_out`).
- Dynamic `b_rocker` (inboard bellcrank, REVOLUTE on chassis about `+X`) and
  dynamic `b_rod` (front Pushrod / rear Pullrod, BALL on `b_rocker`, closed onto
  `b_upright` via loop-closing BALL joint at `rod.out_m`).
- Front (`steered=True`): kinematic root `b_rack` (steering rack, PRISMATIC on
  chassis along `+Y`) and dynamic `b_tie` (TrackRod, BALL on `b_rack`, closed onto
  `b_upright` via loop-closing BALL joint at `tie.out_m`).
- Rear (`steered=False`): dynamic `b_tie` (ToeLink, BALL on chassis at `tie.in_m`,
  closed onto `b_upright` via loop-closing BALL joint at `tie.out_m`).

Topology compliance with Newton v1.9.0 `ModelBuilder.finalize()`:
All tree joints of each corner live in ONE contiguous `add_articulation([...])`
call, and all loop-closing BALL joints are appended after all articulations so
every loop closure connects two bodies in the same articulation with zero
orphan or cross-articulation joints.
"""

from __future__ import annotations

from dataclasses import dataclass
import inspect
from pathlib import Path
import sys
from typing import Any

import numpy as np

if __package__ in (None, ""):
    _PKG_DIR = Path(__file__).resolve().parent
    if str(_PKG_DIR) not in sys.path:
        sys.path.insert(0, str(_PKG_DIR))
    from geometry import (
        CornerGeometry,
        quat_normalize,
        quat_rotate_vec,
        quat_signed_angle_about_axis,
        transform_point,
        upright_steer_angle_rad,
    )
else:
    from .geometry import (
        CornerGeometry,
        quat_normalize,
        quat_rotate_vec,
        quat_signed_angle_about_axis,
        transform_point,
        upright_steer_angle_rad,
    )


def _import_newton_warp():
    """Import Warp and Newton lazily so pure-NumPy callers need neither installed."""
    import warp as wp  # noqa: PLC0415
    import newton  # noqa: PLC0415

    return wp, newton


def resolve_newton_device(device_str: str = "cuda:0") -> tuple[Any, dict[str, Any]]:
    """Initialize Warp and resolve `device_str` strictly without silent fallback."""
    wp, newton = _import_newton_warp()
    wp.init()
    req = str(device_str).strip()
    if req.startswith("cuda") and not wp.is_cuda_available():
        raise RuntimeError(
            f"Requested CUDA device {req!r} is unavailable in Warp {wp.__version__}. "
            "Refusing silent CPU fallback; pass --device cpu explicitly for CPU runs."
        )
    dev = wp.get_device(req)
    info = {
        "newton_version": str(getattr(newton, "__version__", "unknown")),
        "warp_version": str(getattr(wp, "__version__", "unknown")),
        "device_requested": req,
        "device_alias": str(dev.alias),
        "device_name": str(dev.name),
        "is_cuda": bool(dev.is_cuda),
        "arch": int(getattr(dev, "arch", 0)) if dev.is_cuda else 0,
    }
    return dev, info


@dataclass(frozen=True)
class _CornerHandle:
    """Indices into the batched Newton `Model` for one suspension corner."""

    geom: CornerGeometry
    b_lower: int
    b_upright: int
    b_upper: int
    b_rack: int  # -1 if unsteered rear corner
    b_tie: int
    b_rocker: int
    b_rod: int
    j_lower: int
    j_rack: int  # -1 if unsteered rear corner
    q_idx_lower: int
    q_idx_rack: int  # -1 if unsteered rear corner
    all_joints: tuple[int, ...]  # every tree + loop joint belonging to this corner
    mid_rod: np.ndarray
    mid_tie: np.ndarray


@dataclass
class BatchSolveResult:
    """Solved poses and honest residuals for all corners in a batch at one instant."""

    link_in: np.ndarray  # (N, 6, 3) float64 car-local
    link_out: np.ndarray  # (N, 6, 3) float64 car-local
    link_quat: np.ndarray  # (N, 6, 4) float64 xyzw
    upright_pos: np.ndarray  # (N, 3) float64 car-local
    upright_quat: np.ndarray  # (N, 4) float64 xyzw
    upright_steer: np.ndarray  # (N,) float64 actual upright yaw/toe [rad]
    rack_slide: np.ndarray  # (N,) float64 [m]
    rocker_angle: np.ndarray  # (N,) float64 [rad]
    wishbone_angle: np.ndarray  # (N, 2) float64 [upper_rad, lower_rad]
    length_error: np.ndarray  # (N, 6) float64 signed [m]
    joint_error: np.ndarray  # (N,) float64 max anchor gap across all corner joints [m]
    compression_error: np.ndarray  # (N,) float64 signed [m]
    steer_error: np.ndarray  # (N,) float64 signed [rad] (0 on unsteered rear)
    outer_iters: int
    xpbd_passes: int


class BatchedSuspensionSolver:
    """Batched Newton `SolverXPBD` closed-loop suspension solver for `N` corners."""

    def __init__(
        self,
        corners: list[CornerGeometry],
        *,
        device: str = "cuda:0",
        xpbd_iterations: int = 80,
        joint_linear_relaxation: float = 0.25,
        joint_angular_relaxation: float = 0.25,
        sim_dt: float = 1.0 / 120.0,
        joint_tol_m: float = 5.0e-5,
        comp_tol_m: float = 5.0e-5,
        steer_tol_rad: float = 2.0e-4,
        max_xpbd_passes: int = 12,
        max_outer_iters: int = 14,
        use_cuda_graph: bool = False,
    ) -> None:
        if not corners:
            raise ValueError("corners list must be non-empty")
        wp, newton = _import_newton_warp()
        self._wp = wp
        self._newton = newton

        self.wp_device, self.device_info = resolve_newton_device(device)
        self.corners = list(corners)
        self.num_corners = len(self.corners)
        self.xpbd_iterations = int(xpbd_iterations)
        if self.xpbd_iterations % 2 != 0:
            # Even iteration count keeps XPBD's ping-pong buffer count aligned.
            self.xpbd_iterations += 1
        self.joint_linear_relaxation = float(joint_linear_relaxation)
        self.joint_angular_relaxation = float(joint_angular_relaxation)
        self.sim_dt = float(sim_dt)
        self.joint_tol_m = float(joint_tol_m)
        self.comp_tol_m = float(comp_tol_m)
        self.steer_tol_rad = float(steer_tol_rad)
        self.max_xpbd_passes = int(max_xpbd_passes)
        self.max_outer_iters = int(max_outer_iters)
        self.use_cuda_graph = bool(use_cuda_graph and self.wp_device.is_cuda)

        self._build_model()
        self._init_solver_and_states()
        self._calibrate_jacobians()

    def _xform(self, p: np.ndarray) -> Any:
        wp = self._wp
        return wp.transform(wp.vec3(float(p[0]), float(p[1]), float(p[2])), wp.quat_identity())

    def _inertia(self, val: float) -> Any:
        wp = self._wp
        return wp.mat33(
            val, 0.0, 0.0,
            0.0, val, 0.0,
            0.0, 0.0, val,
        )

    def _build_model(self) -> None:
        wp = self._wp
        newton = self._newton
        builder = newton.ModelBuilder(up_axis=newton.Axis.Z, gravity=(0.0, 0.0, 0.0))

        zero_v = np.zeros(3, dtype=np.float64)
        pending_loops: list[tuple[int, int, int, np.ndarray, np.ndarray, str]] = []
        raw_handles: list[dict[str, Any]] = []

        for idx, cg in enumerate(self.corners):
            rod = cg.links[4]
            tie = cg.links[5]
            mid_rod = 0.5 * (rod.in_m + rod.out_m)
            mid_tie = 0.5 * (tie.in_m + tie.out_m)

            b_lower = builder.add_link(
                xform=self._xform(cg.lower_pivot_m),
                mass=1.0,
                inertia=self._inertia(0.05),
                com=wp.vec3(0.0, 0.0, 0.0),
                is_kinematic=True,
                label=f"c{idx}_{cg.corner}_lower",
            )
            b_upright = builder.add_link(
                xform=self._xform(cg.hub_m),
                mass=2.0,
                inertia=self._inertia(0.06),
                com=wp.vec3(0.0, 0.0, 0.0),
                label=f"c{idx}_{cg.corner}_upright",
            )
            b_upper = builder.add_link(
                xform=self._xform(cg.upper_pivot_m),
                mass=1.0,
                inertia=self._inertia(0.04),
                com=wp.vec3(0.0, 0.0, 0.0),
                label=f"c{idx}_{cg.corner}_upper",
            )
            if cg.steered:
                b_rack = builder.add_link(
                    xform=self._xform(tie.in_m),
                    mass=1.0,
                    inertia=self._inertia(0.05),
                    com=wp.vec3(0.0, 0.0, 0.0),
                    is_kinematic=True,
                    label=f"c{idx}_{cg.corner}_rack",
                )
            else:
                b_rack = -1

            b_tie = builder.add_link(
                xform=self._xform(mid_tie),
                mass=0.5,
                inertia=self._inertia(0.02),
                com=wp.vec3(0.0, 0.0, 0.0),
                label=f"c{idx}_{cg.corner}_tie",
            )
            b_rocker = builder.add_link(
                xform=self._xform(cg.rocker_pivot_m),
                mass=0.5,
                inertia=self._inertia(0.02),
                com=wp.vec3(0.0, 0.0, 0.0),
                label=f"c{idx}_{cg.corner}_rocker",
            )
            b_rod = builder.add_link(
                xform=self._xform(mid_rod),
                mass=0.5,
                inertia=self._inertia(0.02),
                com=wp.vec3(0.0, 0.0, 0.0),
                label=f"c{idx}_{cg.corner}_rod",
            )

            # Tree joints for corner `idx` (strictly contiguous for add_articulation).
            j_lower = builder.add_joint_revolute(
                parent=-1,
                child=b_lower,
                axis=wp.vec3(*cg.lower_axis.tolist()),
                parent_xform=self._xform(cg.lower_pivot_m),
                child_xform=self._xform(zero_v),
                label=f"c{idx}_{cg.corner}_j_lower",
            )
            j_upright = builder.add_joint_ball(
                parent=b_lower,
                child=b_upright,
                parent_xform=self._xform(cg.lower_out_m - cg.lower_pivot_m),
                child_xform=self._xform(cg.lower_out_m - cg.hub_m),
                label=f"c{idx}_{cg.corner}_j_upright",
            )
            j_upper = builder.add_joint_revolute(
                parent=-1,
                child=b_upper,
                axis=wp.vec3(*cg.upper_axis.tolist()),
                parent_xform=self._xform(cg.upper_pivot_m),
                child_xform=self._xform(zero_v),
                label=f"c{idx}_{cg.corner}_j_upper",
            )

            tree_joints = [j_lower, j_upright, j_upper]
            if cg.steered:
                j_rack = builder.add_joint_prismatic(
                    parent=-1,
                    child=b_rack,
                    axis=wp.vec3(*cg.rack_axis.tolist()),
                    parent_xform=self._xform(tie.in_m),
                    child_xform=self._xform(zero_v),
                    label=f"c{idx}_{cg.corner}_j_rack",
                )
                j_tie_in = builder.add_joint_ball(
                    parent=b_rack,
                    child=b_tie,
                    parent_xform=self._xform(zero_v),
                    child_xform=self._xform(tie.in_m - mid_tie),
                    label=f"c{idx}_{cg.corner}_j_tie_in",
                )
                tree_joints.extend([j_rack, j_tie_in])
            else:
                j_rack = -1
                j_tie_in = builder.add_joint_ball(
                    parent=-1,
                    child=b_tie,
                    parent_xform=self._xform(tie.in_m),
                    child_xform=self._xform(tie.in_m - mid_tie),
                    label=f"c{idx}_{cg.corner}_j_tie_in",
                )
                tree_joints.append(j_tie_in)

            j_rocker = builder.add_joint_revolute(
                parent=-1,
                child=b_rocker,
                axis=wp.vec3(*cg.rocker_axis.tolist()),
                parent_xform=self._xform(cg.rocker_pivot_m),
                child_xform=self._xform(zero_v),
                label=f"c{idx}_{cg.corner}_j_rocker",
            )
            j_rod_in = builder.add_joint_ball(
                parent=b_rocker,
                child=b_rod,
                parent_xform=self._xform(rod.in_m - cg.rocker_pivot_m),
                child_xform=self._xform(rod.in_m - mid_rod),
                label=f"c{idx}_{cg.corner}_j_rod_in",
            )
            tree_joints.extend([j_rocker, j_rod_in])

            builder.add_articulation(tree_joints, label=f"c{idx}_{cg.corner}_art")

            # Defer loop-closing BALL joints until after all articulations are created.
            pending_loops.append(
                (idx, b_upper, b_upright, cg.upper_out_m - cg.upper_pivot_m, cg.upper_out_m - cg.hub_m, "loop_upper")
            )
            pending_loops.append(
                (idx, b_tie, b_upright, tie.out_m - mid_tie, tie.out_m - cg.hub_m, "loop_tie")
            )
            pending_loops.append(
                (idx, b_rod, b_upright, rod.out_m - mid_rod, rod.out_m - cg.hub_m, "loop_rod")
            )

            raw_handles.append(
                {
                    "geom": cg,
                    "b_lower": b_lower,
                    "b_upright": b_upright,
                    "b_upper": b_upper,
                    "b_rack": b_rack,
                    "b_tie": b_tie,
                    "b_rocker": b_rocker,
                    "b_rod": b_rod,
                    "j_lower": j_lower,
                    "j_rack": j_rack,
                    "joints": list(tree_joints),
                    "mid_rod": mid_rod,
                    "mid_tie": mid_tie,
                }
            )

        # Append all loop-closing BALL joints outside add_articulation().
        for idx, p_body, c_body, p_off, c_off, tag in pending_loops:
            cg = self.corners[idx]
            j_loop = builder.add_joint_ball(
                parent=p_body,
                child=c_body,
                parent_xform=self._xform(p_off),
                child_xform=self._xform(c_off),
                label=f"c{idx}_{cg.corner}_{tag}",
            )
            raw_handles[idx]["joints"].append(j_loop)

        self.model = builder.finalize(device=self.wp_device)

        q_starts = self.model.joint_q_start.numpy()
        self.handles: list[_CornerHandle] = []
        for h in raw_handles:
            q_idx_lower = int(q_starts[h["j_lower"]])
            q_idx_rack = int(q_starts[h["j_rack"]]) if h["j_rack"] >= 0 else -1
            self.handles.append(
                _CornerHandle(
                    geom=h["geom"],
                    b_lower=int(h["b_lower"]),
                    b_upright=int(h["b_upright"]),
                    b_upper=int(h["b_upper"]),
                    b_rack=int(h["b_rack"]),
                    b_tie=int(h["b_tie"]),
                    b_rocker=int(h["b_rocker"]),
                    b_rod=int(h["b_rod"]),
                    j_lower=int(h["j_lower"]),
                    j_rack=int(h["j_rack"]),
                    q_idx_lower=q_idx_lower,
                    q_idx_rack=q_idx_rack,
                    all_joints=tuple(int(j) for j in h["joints"]),
                    mid_rod=h["mid_rod"],
                    mid_tie=h["mid_tie"],
                )
            )

        # Cache static joint tables on host for exact anchor-gap residual auditing.
        self._joint_type = self.model.joint_type.numpy().astype(np.int64)
        self._joint_parent = self.model.joint_parent.numpy().astype(np.int64)
        self._joint_child = self.model.joint_child.numpy().astype(np.int64)
        self._joint_Xp_p = self.model.joint_X_p.numpy()[:, :3].astype(np.float64)
        self._joint_Xc_p = self.model.joint_X_c.numpy()[:, :3].astype(np.float64)
        self._joint_qd_start = self.model.joint_qd_start.numpy().astype(np.int64)
        self._joint_axis = self.model.joint_axis.numpy().astype(np.float64)
        self._jt_prismatic = int(self._newton.JointType.PRISMATIC)
        self._jt_revolute = int(self._newton.JointType.REVOLUTE)

    def _init_solver_and_states(self) -> None:
        wp = self._wp
        newton = self._newton

        xpbd_kwargs: dict[str, Any] = {
            "iterations": self.xpbd_iterations,
            "joint_linear_relaxation": self.joint_linear_relaxation,
            "joint_angular_relaxation": self.joint_angular_relaxation,
            "joint_linear_compliance": 0.0,
            "joint_angular_compliance": 0.0,
            "angular_damping": 0.0,
        }
        det_mode = getattr(wp, "DeterministicMode", None)
        if (
            det_mode is not None
            and hasattr(det_mode, "RUN_TO_RUN")
            and "deterministic" in inspect.signature(newton.solvers.SolverXPBD.__init__).parameters
        ):
            xpbd_kwargs["deterministic"] = det_mode.RUN_TO_RUN
        self.solver = newton.solvers.SolverXPBD(self.model, **xpbd_kwargs)
        self.state_0 = self.model.state()
        self.state_1 = self.model.state()
        self.control = self.model.control()

        self._joint_q_host = self.model.joint_q.numpy().astype(np.float32).copy()
        self._joint_qd_host = np.zeros_like(self.model.joint_qd.numpy(), dtype=np.float32)

        self._q_lower_cur = np.zeros(self.num_corners, dtype=np.float64)
        self._q_rack_cur = np.zeros(self.num_corners, dtype=np.float64)
        self._comp_cur = np.zeros(self.num_corners, dtype=np.float64)
        self._steer_cur = np.zeros(self.num_corners, dtype=np.float64)

        self._step_graph = None
        self.reset_to_nominal()

        if self.use_cuda_graph:
            # Warm up eager kernels once before graph capture.
            self._run_one_xpbd_pass_eager()
            try:
                with wp.ScopedCapture(device=self.wp_device) as cap:
                    self._run_one_xpbd_pass_in_place()
                self._step_graph = cap.graph
            except Exception:
                self._step_graph = None
                self.use_cuda_graph = False
            self.reset_to_nominal()

    def reset_to_nominal(self) -> None:
        """Reset all bodies and joint coordinates to exact nominal ride pose."""
        newton = self._newton
        self._joint_q_host[:] = self.model.joint_q.numpy().astype(np.float32)
        self._joint_qd_host[:] = 0.0
        self.state_0.joint_q.assign(self._joint_q_host)
        self.state_0.joint_qd.assign(self._joint_qd_host)
        self.state_0.clear_forces()
        newton.eval_fk(self.model, self.state_0.joint_q, self.state_0.joint_qd, self.state_0)
        self.state_0.body_qd.zero_()
        self._q_lower_cur[:] = 0.0
        self._q_rack_cur[:] = 0.0
        self._comp_cur[:] = 0.0
        self._steer_cur[:] = 0.0

    def _run_one_xpbd_pass_eager(self) -> None:
        self.state_0.clear_forces()
        self.state_0.body_qd.zero_()
        self.solver.step(self.state_0, self.state_1, self.control, None, self.sim_dt)
        self.state_0, self.state_1 = self.state_1, self.state_0
        self.state_0.body_qd.zero_()

    def _run_one_xpbd_pass_in_place(self) -> None:
        wp = self._wp
        self.state_0.clear_forces()
        self.state_0.body_qd.zero_()
        self.solver.step(self.state_0, self.state_1, self.control, None, self.sim_dt)
        wp.copy(self.state_0.body_q, self.state_1.body_q)
        self.state_0.body_qd.zero_()

    def _run_one_xpbd_pass(self) -> None:
        if self._step_graph is not None:
            self._wp.capture_launch(self._step_graph)
        else:
            self._run_one_xpbd_pass_eager()

    def _apply_kinematic_inputs(self, q_lower: np.ndarray, q_rack: np.ndarray) -> None:
        newton = self._newton
        for idx, h in enumerate(self.handles):
            self._joint_q_host[h.q_idx_lower] = np.float32(q_lower[idx])
            if h.q_idx_rack >= 0:
                self._joint_q_host[h.q_idx_rack] = np.float32(q_rack[idx])
        self.state_0.joint_q.assign(self._joint_q_host)
        self.state_0.joint_qd.assign(self._joint_qd_host)
        newton.eval_fk(
            self.model,
            self.state_0.joint_q,
            self.state_0.joint_qd,
            self.state_0,
            body_flag_filter=newton.BodyFlags.KINEMATIC,
        )

    def _measure_body_q_metrics(self, bq: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Compute `(comp[N], steer[N], max_joint_gap[N])` directly from Newton `body_q`."""
        comp = np.zeros(self.num_corners, dtype=np.float64)
        steer = np.zeros(self.num_corners, dtype=np.float64)
        j_err = np.zeros(self.num_corners, dtype=np.float64)

        for idx, h in enumerate(self.handles):
            p_up = bq[h.b_upright, :3]
            q_up = bq[h.b_upright, 3:7]
            comp[idx] = float(p_up[2] - h.geom.hub_m[2])
            steer[idx] = upright_steer_angle_rad(q_up)

            max_gap = 0.0
            for j in h.all_joints:
                pb = int(self._joint_parent[j])
                cb = int(self._joint_child[j])
                jt = int(self._joint_type[j])
                p_loc = self._joint_Xp_p[j]
                c_loc = self._joint_Xc_p[j]
                p_w = p_loc if pb < 0 else transform_point(bq[pb, :3], bq[pb, 3:7], p_loc)
                c_w = transform_point(bq[cb, :3], bq[cb, 3:7], c_loc)
                diff = c_w - p_w
                if jt == self._jt_prismatic:
                    # Prismatic slider allows displacement along its axis; measure off-axis residual.
                    axis = self._joint_axis[int(self._joint_qd_start[j])]
                    axis_n = float(np.linalg.norm(axis))
                    axis_u = axis / axis_n if axis_n > 1.0e-12 else np.array([0.0, 1.0, 0.0])
                    if pb >= 0:
                        axis_u = quat_rotate_vec(bq[pb, 3:7], axis_u)
                    perp = diff - float(np.dot(diff, axis_u)) * axis_u
                    gap = float(np.linalg.norm(perp))
                else:
                    gap = float(np.linalg.norm(diff))
                if gap > max_gap:
                    max_gap = gap
            j_err[idx] = max_gap

        return comp, steer, j_err

    def solve_inputs(
        self,
        q_lower: np.ndarray,
        q_rack: np.ndarray,
        *,
        max_step_q_lower: float = 0.03,
        max_step_q_rack: float = 0.012,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, int]:
        """Drive kinematic inputs `(q_lower, q_rack)` and converge Newton `SolverXPBD`.

        Large steps are ramped via continuation sub-steps so `SolverXPBD` tracks
        the physical suspension branch cleanly across the full ±45 mm / ±0.42 rad envelope.
        """
        q_l_tgt = np.asarray(q_lower, dtype=np.float64)
        q_r_tgt = np.asarray(q_rack, dtype=np.float64)

        dq_l = float(np.max(np.abs(q_l_tgt - self._q_lower_cur)))
        dq_r = float(np.max(np.abs(q_r_tgt - self._q_rack_cur)))
        n_ramp = max(1, int(np.ceil(dq_l / max_step_q_lower)), int(np.ceil(dq_r / max_step_q_rack)))

        q_l_start = self._q_lower_cur.copy()
        q_r_start = self._q_rack_cur.copy()
        total_passes = 0

        bq = None
        comp = self._comp_cur
        steer = self._steer_cur
        j_err = np.zeros(self.num_corners, dtype=np.float64)

        for step_i in range(1, n_ramp + 1):
            frac = step_i / n_ramp
            ql_s = q_l_start + frac * (q_l_tgt - q_l_start)
            qr_s = q_r_start + frac * (q_r_tgt - q_r_start)
            self._apply_kinematic_inputs(ql_s, qr_s)

            # Intermediate continuation steps need only 1 pass; final target converges to tol.
            passes_allowed = 1 if step_i < n_ramp else self.max_xpbd_passes
            for _ in range(passes_allowed):
                self._run_one_xpbd_pass()
                total_passes += 1
                if step_i == n_ramp:
                    bq = self.state_0.body_q.numpy().astype(np.float64)
                    comp, steer, j_err = self._measure_body_q_metrics(bq)
                    if float(np.max(j_err)) <= self.joint_tol_m:
                        break

        if bq is None:
            bq = self.state_0.body_q.numpy().astype(np.float64)
            comp, steer, j_err = self._measure_body_q_metrics(bq)
        self._q_lower_cur[:] = q_l_tgt
        self._q_rack_cur[:] = q_r_tgt
        self._comp_cur[:] = comp
        self._steer_cur[:] = steer
        return bq, comp, steer, j_err, total_passes

    def _calibrate_jacobians(self) -> None:
        """Measure exact 2x2 Newton sensitivity `J = d(comp, steer) / d(q_lower, q_rack)`."""
        self.reset_to_nominal()
        dq_l = 5.0e-3
        dq_r = 2.0e-3

        zeros = np.zeros(self.num_corners, dtype=np.float64)
        _, c0, s0, _, _ = self.solve_inputs(zeros, zeros)

        ql_probe = np.full(self.num_corners, dq_l, dtype=np.float64)
        _, c1, s1, _, _ = self.solve_inputs(ql_probe, zeros)

        qr_probe = np.array([dq_r if h.geom.steered else 0.0 for h in self.handles], dtype=np.float64)
        _, c2, s2, _, _ = self.solve_inputs(zeros, qr_probe)

        self._jac = np.zeros((self.num_corners, 2, 2), dtype=np.float64)
        self._jac_inv = np.zeros((self.num_corners, 2, 2), dtype=np.float64)

        for idx, h in enumerate(self.handles):
            dc_dl = (c1[idx] - c0[idx]) / dq_l
            ds_dl = (s1[idx] - s0[idx]) / dq_l
            if h.geom.steered:
                dc_dr = (c2[idx] - c0[idx]) / dq_r
                ds_dr = (s2[idx] - s0[idx]) / dq_r
                J = np.array([[dc_dl, dc_dr], [ds_dl, ds_dr]], dtype=np.float64)
                det = float(np.linalg.det(J))
                if abs(det) < 1.0e-9:
                    raise RuntimeError(f"Singular suspension Jacobian for corner {h.geom.corner}: {J}")
                self._jac[idx] = J
                self._jac_inv[idx] = np.linalg.inv(J)
            else:
                if abs(dc_dl) < 1.0e-6:
                    raise RuntimeError(f"Singular heave sensitivity for corner {h.geom.corner}: {dc_dl}")
                self._jac[idx] = np.array([[dc_dl, 0.0], [0.0, 1.0]], dtype=np.float64)
                self._jac_inv[idx] = np.array([[1.0 / dc_dl, 0.0], [0.0, 0.0]], dtype=np.float64)

        self.reset_to_nominal()

    def _extract_result(
        self,
        bq: np.ndarray,
        comp: np.ndarray,
        steer: np.ndarray,
        j_err: np.ndarray,
        target_comp: np.ndarray,
        target_steer: np.ndarray,
        outer_iters: int,
        xpbd_passes: int,
    ) -> BatchSolveResult:
        """Extract all endpoints, orientations, joint angles, and residuals strictly from `bq`."""
        n = self.num_corners
        link_in = np.zeros((n, 6, 3), dtype=np.float64)
        link_out = np.zeros((n, 6, 3), dtype=np.float64)
        link_quat = np.zeros((n, 6, 4), dtype=np.float64)
        upright_pos = np.zeros((n, 3), dtype=np.float64)
        upright_quat = np.zeros((n, 4), dtype=np.float64)
        rack_slide = np.zeros(n, dtype=np.float64)
        rocker_angle = np.zeros(n, dtype=np.float64)
        wishbone_angle = np.zeros((n, 2), dtype=np.float64)
        length_error = np.zeros((n, 6), dtype=np.float64)
        comp_err = np.zeros(n, dtype=np.float64)
        steer_err = np.zeros(n, dtype=np.float64)

        for idx, h in enumerate(self.handles):
            cg = h.geom
            p_up = bq[h.b_upright, :3]
            q_up = quat_normalize(bq[h.b_upright, 3:7])
            p_u = bq[h.b_upper, :3]
            q_u = quat_normalize(bq[h.b_upper, 3:7])
            p_l = bq[h.b_lower, :3]
            q_l = quat_normalize(bq[h.b_lower, 3:7])
            p_rk = bq[h.b_rocker, :3]
            q_rk = quat_normalize(bq[h.b_rocker, 3:7])
            q_rod = quat_normalize(bq[h.b_rod, 3:7])
            q_tie = quat_normalize(bq[h.b_tie, 3:7])

            upright_pos[idx] = p_up
            upright_quat[idx] = q_up

            # Outboard endpoints from solved upright body; inboard endpoints from solved parent body.
            # This ensures ||link_out - link_in|| - L_nom honestly reflects true Newton joint closure.
            out_upper = transform_point(p_up, q_up, cg.upper_out_m - cg.hub_m)
            out_lower = transform_point(p_up, q_up, cg.lower_out_m - cg.hub_m)
            out_rod = transform_point(p_up, q_up, cg.links[4].out_m - cg.hub_m)
            out_tie = transform_point(p_up, q_up, cg.links[5].out_m - cg.hub_m)

            in_rod = transform_point(p_rk, q_rk, cg.links[4].in_m - cg.rocker_pivot_m)
            if h.b_rack >= 0:
                p_rack = bq[h.b_rack, :3]
                in_tie = p_rack.copy()
                rack_slide[idx] = float(np.dot(p_rack - cg.links[5].in_m, cg.rack_axis))
            else:
                in_tie = cg.links[5].in_m.copy()
                rack_slide[idx] = 0.0

            # Links 0..1: UpperForward, UpperAft (rigidly attached to b_upper; inboard on hinge axis)
            link_in[idx, 0] = transform_point(p_u, q_u, cg.links[0].in_m - cg.upper_pivot_m)
            link_out[idx, 0] = out_upper
            link_quat[idx, 0] = q_u

            link_in[idx, 1] = transform_point(p_u, q_u, cg.links[1].in_m - cg.upper_pivot_m)
            link_out[idx, 1] = out_upper
            link_quat[idx, 1] = q_u

            # Links 2..3: LowerForward, LowerAft (rigidly attached to b_lower; inboard on hinge axis)
            link_in[idx, 2] = transform_point(p_l, q_l, cg.links[2].in_m - cg.lower_pivot_m)
            link_out[idx, 2] = out_lower
            link_quat[idx, 2] = q_l

            link_in[idx, 3] = transform_point(p_l, q_l, cg.links[3].in_m - cg.lower_pivot_m)
            link_out[idx, 3] = out_lower
            link_quat[idx, 3] = q_l

            # Link 4: Pushrod / Pullrod
            link_in[idx, 4] = in_rod
            link_out[idx, 4] = out_rod
            link_quat[idx, 4] = q_rod

            # Link 5: TrackRod / ToeLink
            link_in[idx, 5] = in_tie
            link_out[idx, 5] = out_tie
            link_quat[idx, 5] = q_tie

            solved_lengths = np.linalg.norm(link_out[idx] - link_in[idx], axis=-1)
            length_error[idx] = solved_lengths - cg.nominal_lengths

            rocker_angle[idx] = quat_signed_angle_about_axis(q_rk, cg.rocker_axis)
            wishbone_angle[idx, 0] = quat_signed_angle_about_axis(q_u, cg.upper_axis)
            wishbone_angle[idx, 1] = quat_signed_angle_about_axis(q_l, cg.lower_axis)

            comp_err[idx] = comp[idx] - target_comp[idx]
            steer_err[idx] = (steer[idx] - target_steer[idx]) if cg.steered else 0.0

        return BatchSolveResult(
            link_in=link_in,
            link_out=link_out,
            link_quat=link_quat,
            upright_pos=upright_pos,
            upright_quat=upright_quat,
            upright_steer=steer.copy(),
            rack_slide=rack_slide,
            rocker_angle=rocker_angle,
            wishbone_angle=wishbone_angle,
            length_error=length_error,
            joint_error=j_err.copy(),
            compression_error=comp_err,
            steer_error=steer_err,
            outer_iters=outer_iters,
            xpbd_passes=xpbd_passes,
        )

    def solve_targets(
        self,
        target_compression: np.ndarray,
        target_steer: np.ndarray,
    ) -> BatchSolveResult:
        """Solve all `N` corners via Newton `SolverXPBD` to match PhysX targets."""
        tc = np.asarray(target_compression, dtype=np.float64).reshape(self.num_corners)
        ts = np.asarray(target_steer, dtype=np.float64).reshape(self.num_corners)

        # Predict initial kinematic inputs from previous solved state using calibrated Jacobian.
        q_l = self._q_lower_cur.copy()
        q_r = self._q_rack_cur.copy()
        for idx, h in enumerate(self.handles):
            dc = tc[idx] - self._comp_cur[idx]
            ds = (ts[idx] - self._steer_cur[idx]) if h.geom.steered else 0.0
            du = self._jac_inv[idx] @ np.array([dc, ds], dtype=np.float64)
            q_l[idx] += float(np.clip(du[0], -0.25, 0.25))
            if h.geom.steered:
                q_r[idx] += float(np.clip(du[1], -0.08, 0.08))

        total_passes = 0
        outer_used = 0
        bq = None
        comp = self._comp_cur
        steer = self._steer_cur
        j_err = np.zeros(self.num_corners, dtype=np.float64)

        for it in range(1, self.max_outer_iters + 1):
            outer_used = it
            bq, comp, steer, j_err, passes = self.solve_inputs(q_l, q_r)
            total_passes += passes

            ec = comp - tc
            es = np.array([(steer[i] - ts[i]) if h.geom.steered else 0.0 for i, h in enumerate(self.handles)])
            max_ec = float(np.max(np.abs(ec)))
            max_es = float(np.max(np.abs(es)))
            max_je = float(np.max(j_err))

            if max_ec <= self.comp_tol_m and max_es <= self.steer_tol_rad and max_je <= self.joint_tol_m:
                break

            # Newton-Raphson outer update (lightly damped on late iterations for extreme angles).
            gain = 1.0 if it <= 4 else 0.7
            for idx, h in enumerate(self.handles):
                du = self._jac_inv[idx] @ np.array([ec[idx], es[idx]], dtype=np.float64)
                q_l[idx] -= gain * float(np.clip(du[0], -0.08, 0.08))
                if h.geom.steered:
                    q_r[idx] -= gain * float(np.clip(du[1], -0.03, 0.03))

        assert bq is not None
        return self._extract_result(bq, comp, steer, j_err, tc, ts, outer_used, total_passes)

    def metadata(self) -> dict[str, Any]:
        return {
            **self.device_info,
            "solver": "newton.solvers.SolverXPBD",
            "xpbd_iterations": self.xpbd_iterations,
            "joint_linear_relaxation": self.joint_linear_relaxation,
            "joint_angular_relaxation": self.joint_angular_relaxation,
            "joint_linear_compliance": 0.0,
            "joint_angular_compliance": 0.0,
            "sim_dt": self.sim_dt,
            "joint_tol_m": self.joint_tol_m,
            "comp_tol_m": self.comp_tol_m,
            "steer_tol_rad": self.steer_tol_rad,
            "use_cuda_graph": self.use_cuda_graph,
            "num_corners": self.num_corners,
        }
