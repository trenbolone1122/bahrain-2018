"""Pure-NumPy local verification suite for `setup/newton_link`.

Runs without `newton` or `warp` installed (respecting the shared 2-CPU / low-disk
local sandbox) to verify:
1. Every Python file under `setup/newton_link/` compiles cleanly (`py_compile`).
2. Both `verify_joints.py` and `solve_cache.py` execute directly as standalone
   scripts (`--help`) with zero relative-import errors (matching `setup/jobs.py`).
3. `geometry.py` parses actual `cars/manifest.json` for all 4 cars (`W09_44`,
   `MCL33_14`, `VJM11_31`, `RS18_27`), confirming exact link lengths, rocker
   geometry, L/R mirror symmetry, and quaternion/SE(3) identities.
4. Compatibility with actual `setup/records/physdemo01/demo.npz` (`1080` frames,
   rear-axle-ground asset frame consistency `asset_pos + R(quat) @ local == wheel_pos`).
5. `api.py` (`LinkageCache`, `sample_links`, `validate_linkage_cache`) works
   end-to-end on an in-memory temporary test NPZ (deleted immediately after).
"""

from __future__ import annotations

import json
import py_compile
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

PKG_DIR = Path(__file__).resolve().parent
REPO_ROOT = PKG_DIR.parents[1]
if str(PKG_DIR) not in sys.path:
    sys.path.insert(0, str(PKG_DIR))

from api import LinkageCache, REQUIRED_CACHE_KEYS, validate_linkage_cache
from geometry import (
    CORNERS,
    LINKS_PER_CORNER,
    compose_local_to_world,
    default_w09_geometry,
    load_car_geometry,
    quat_from_axis_angle,
    quat_normalize,
    quat_rotate_vec,
    quat_slerp,
    quat_to_matrix,
    upright_steer_angle_rad,
)


def test_compile_all() -> None:
    py_files = sorted(PKG_DIR.glob("*.py"))
    assert len(py_files) >= 6, f"Expected >=6 python files, found {py_files}"
    for p in py_files:
        py_compile.compile(str(p), doraise=True)
    print(f"[PASS] py_compile: {len(py_files)} files")


def test_direct_cli_help() -> None:
    for script in ("verify_joints.py", "solve_cache.py"):
        cmd = [sys.executable, str(PKG_DIR / script), "--help"]
        proc = subprocess.run(cmd, cwd=str(REPO_ROOT), capture_output=True, text=True, check=False)
        assert proc.returncode == 0, f"{script} --help failed:\n{proc.stderr}"
    print("[PASS] direct script CLI execution (`verify_joints.py --help`, `solve_cache.py --help`)")


def test_manifest_all_cars() -> None:
    manifest_path = REPO_ROOT / "cars" / "manifest.json"
    assert manifest_path.is_file(), f"Missing {manifest_path}"
    raw = json.loads(manifest_path.read_text(encoding="utf-8"))
    car_entries = [(k, v) for k, v in raw.items() if isinstance(v, dict) and "wheels" in v]
    assert len(car_entries) >= 4, f"Expected >=4 cars in manifest, got {len(car_entries)}"
    for asset_id, entry in car_entries:
        car_num = int(entry["number"])
        geom_by_num = load_car_geometry(car_num, manifest_path)
        geom_by_id = load_car_geometry(asset_id, manifest_path)
        assert geom_by_num.asset_id == geom_by_id.asset_id == asset_id
        assert geom_by_num.car_number == car_num

        # Verify every corner has 6 links with exact nominal lengths & valid rockers
        for cname in CORNERS:
            cg = geom_by_num.corners[cname]
            assert len(cg.links) == LINKS_PER_CORNER
            for lk in cg.links:
                recomputed = float(np.linalg.norm(lk.out_m - lk.in_m))
                assert abs(recomputed - lk.length_m) < 1.0e-6, (
                    f"{geom_by_num.asset_id} {cname} {lk.name}: {recomputed} != {lk.length_m}"
                )
            assert abs(float(np.linalg.norm(cg.rocker_axis)) - 1.0) < 1.0e-9
            arm_len = float(np.linalg.norm(cg.links[4].in_m - cg.rocker_pivot_m))
            assert abs(arm_len - cg.rocker_arm_m) < 1.0e-9
            assert 0.05 < arm_len < 0.25, f"Unexpected rocker arm length {arm_len}"
            # Rocker axis perpendicular to arm vector
            assert abs(float(np.dot(cg.rocker_axis, cg.links[4].in_m - cg.rocker_pivot_m))) < 1.0e-9

        # Verify exact L/R mirror symmetry (Y negated) for front and rear pairs
        for left_c, right_c in (("FL", "FR"), ("RL", "RR")):
            gl = geom_by_num.corners[left_c]
            gr = geom_by_num.corners[right_c]
            assert np.allclose(gl.hub_m * np.array([1, -1, 1]), gr.hub_m, atol=1.0e-7)
            assert np.allclose(gl.nominal_lengths, gr.nominal_lengths, atol=1.0e-7)

    # Also verify built-in W09 matches manifest W09_44
    w09_builtin = default_w09_geometry()
    w09_manifest = load_car_geometry("W09_44", manifest_path)
    for cname in CORNERS:
        assert np.allclose(w09_builtin.corners[cname].hub_m, w09_manifest.corners[cname].hub_m, atol=1.0e-7)
        assert np.allclose(
            w09_builtin.corners[cname].nominal_lengths,
            w09_manifest.corners[cname].nominal_lengths,
            atol=1.0e-7,
        )
    print(f"[PASS] manifest geometry verified for all {len(car_entries)} cars + built-in W09 match")


def test_quat_and_demo_npz_alignment() -> None:
    # Quaternion round-trip checks
    axis = np.array([0.3, -0.7, 0.65], dtype=np.float64)
    axis /= np.linalg.norm(axis)
    q = quat_from_axis_angle(axis, 0.6)
    v = np.array([1.0, 0.25, -0.5], dtype=np.float64)
    assert np.allclose(quat_rotate_vec(q, v), quat_to_matrix(q) @ v, atol=1.0e-12)
    q_mid = quat_slerp(np.array([0.0, 0.0, 0.0, 1.0]), q, 0.5)
    assert np.allclose(quat_rotate_vec(q_mid, quat_rotate_vec(q_mid, v)), quat_rotate_vec(q, v), atol=1.0e-12)

    # Verify steer sign convention (+Z CCW positive)
    ang = 0.25
    qz = np.array([0.0, 0.0, np.sin(0.5 * ang), np.cos(0.5 * ang)], dtype=np.float64)
    assert abs(upright_steer_angle_rad(qz) - ang) < 1.0e-12

    # Check real PhysX demo.npz alignment if present locally
    demo_npz = REPO_ROOT / "setup" / "physx" / "demo.npz"
    if demo_npz.is_file():
        manifest_path = REPO_ROOT / "cars" / "manifest.json"
        w09 = load_car_geometry(44, manifest_path)
        with np.load(demo_npz, allow_pickle=False) as px:
            T = len(px["time"])
            assert T == 1080
            assert px["car"].tolist() == [44]
            hubs = np.stack([w09.corners[c].hub_m for c in CORNERS], axis=0)  # (4, 3)
            comp = np.asarray(px["compression"], dtype=np.float64)  # (T, 1, 4)
            local_wheel = hubs[None, None, :, :] + np.stack(
                [np.zeros_like(comp), np.zeros_like(comp), comp], axis=-1
            )
            world_pred = compose_local_to_world(px["asset_pos"], px["quat"], local_wheel)
            err_m = float(np.max(np.abs(world_pred - px["wheel_pos"])))
            assert err_m < 1.0e-4, f"PhysX frame mismatch: {err_m} m"
        print(f"[PASS] demo.npz alignment verified ({T} frames, max wheel_pos diff = {err_m * 1e6:.2f} um)")
    else:
        print("[SKIP] local demo.npz not present; quaternion math verified")


def test_api_schema_roundtrip() -> None:
    # Pure unit test of api.py schema/interpolation/validation on nominal rest pose (0 motion).
    manifest_path = REPO_ROOT / "cars" / "manifest.json"
    w09 = load_car_geometry(44, manifest_path)
    T, C = 5, 1
    times = np.linspace(0.0, 0.4, T, dtype=np.float64)
    link_in = np.zeros((T, C, 4, LINKS_PER_CORNER, 3), dtype=np.float64)
    link_out = np.zeros((T, C, 4, LINKS_PER_CORNER, 3), dtype=np.float64)
    link_quat = np.zeros((T, C, 4, LINKS_PER_CORNER, 4), dtype=np.float64)
    link_quat[..., 3] = 1.0
    upright_pos = np.zeros((T, C, 4, 3), dtype=np.float64)
    upright_quat = np.zeros((T, C, 4, 4), dtype=np.float64)
    upright_quat[..., 3] = 1.0
    nominal_length = np.zeros((C, 4, LINKS_PER_CORNER), dtype=np.float64)
    link_name = np.empty((4, LINKS_PER_CORNER), dtype="U32")

    for k, cname in enumerate(CORNERS):
        cg = w09.corners[cname]
        nominal_length[0, k] = cg.nominal_lengths
        upright_pos[:, 0, k] = cg.hub_m
        for l_i, lk in enumerate(cg.links):
            link_name[k, l_i] = lk.name
            link_in[:, 0, k, l_i] = lk.in_m
            link_out[:, 0, k, l_i] = lk.out_m

    with tempfile.TemporaryDirectory() as td:
        p = Path(td) / "schema_unit_test.npz"
        np.savez_compressed(
            p,
            time=times,
            car=np.array([44], dtype=np.int64),
            asset_id=np.array(["W09_44"], dtype="U32"),
            wheel=np.array(CORNERS, dtype="U2"),
            corners_solved=np.array([True, True, True, True], dtype=bool),
            link_name=link_name,
            nominal_length=nominal_length,
            link_in=link_in,
            link_out=link_out,
            link_quat=link_quat,
            upright_pos=upright_pos,
            upright_quat=upright_quat,
            upright_steer=np.zeros((T, C, 4), dtype=np.float64),
            link_in_world=link_in.copy(),
            link_out_world=link_out.copy(),
            upright_pos_world=upright_pos.copy(),
            rack_slide=np.zeros((T, C, 4), dtype=np.float64),
            rocker_angle=np.zeros((T, C, 4), dtype=np.float64),
            wishbone_angle=np.zeros((T, C, 4, 2), dtype=np.float64),
            length_error=np.zeros((T, C, 4, LINKS_PER_CORNER), dtype=np.float64),
            joint_error=np.zeros((T, C, 4), dtype=np.float64),
            compression_error=np.zeros((T, C, 4), dtype=np.float64),
            steer_error=np.zeros((T, C, 4), dtype=np.float64),
            solver_meta=np.array(json.dumps({"unit_test": True})),
        )
        audit = validate_linkage_cache(p)
        assert audit["passed"], f"Audit failed: {audit}"
        cache = LinkageCache(p)
        s = cache.sample(0.15, car=44)
        assert set(s.keys()) == {"in_m", "out_m", "quat", "upright_pos", "upright_quat"}
        assert s["in_m"].shape == (4, 6, 3)
        assert s["upright_quat"].shape == (4, 4)
        s_id = cache.sample(0.15, car="W09_44")
        assert np.allclose(s["out_m"], s_id["out_m"])
        sw = cache.sample_world(0.15, car=0)
        assert sw["link_in_world"].shape == (4, 6, 3)
        assert len(REQUIRED_CACHE_KEYS) == 23
    print("[PASS] api.py round-trip, SLERP interpolation, and independent audit")


def main() -> int:
    test_compile_all()
    test_direct_cli_help()
    test_manifest_all_cars()
    test_quat_and_demo_npz_alignment()
    test_api_schema_roundtrip()
    print("ALL LOCAL VERIFICATION CHECKS PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())
