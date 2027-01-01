# `setup/newton_link` - Newton Closed-Loop F1 Suspension Linkage Solver

Genuine closed-loop multi-body suspension linkage solver using **NVIDIA Newton `SolverXPBD`** (`newton==1.9.0`, `warp-lang==1.19.0` on `/env/joint`, RTX PRO 6000 Blackwell `sm_120`).

Every exported link pose, upright orientation, rocker rotation, and rack slide comes directly from Newton's `SolverXPBD` rigid-body constraint solver-never from analytical placeholders or fabricated caches.

## Package Pins (`requirements.txt`)
- `newton==1.9.0`
- `warp-lang>=1.19.0,<1.21` (verified active `/env/joint` runtime: `warp-lang==1.19.0`, CUDA 13.4, Driver 620.70.10)
- `numpy>=1.26,<3`

## Mechanism Topology (Per Corner)
Solved in car-local asset coordinates (rear-axle ground midpoint origin, `+X` forward, `+Y` left, `+Z` up, SI meters, `xyzw` quaternions, `gravity=(0, 0, 0)`, zero duplicate spring/damper forces):

- `b_lower` (kinematic root): Lower wishbone (`REVOLUTE` on chassis about `LowerForward.in - LowerAft.in`).
- `b_upright` (dynamic): Wheel upright pivoted at nominal hub `center_m` (`BALL` on `b_lower` at `Lower.out`).
- `b_upper` (dynamic): Upper wishbone (`REVOLUTE` on chassis, closed onto `b_upright` via loop `BALL` at `Upper.out`).
- `b_rocker` + `b_rod` (dynamic): Inboard bellcrank (`REVOLUTE` on chassis about `+X`, 75 mm arm) + front `Pushrod` / rear `Pullrod` (`BALL` on `b_rocker`, closed onto `b_upright` via loop `BALL`).
- Front (`FL`/`FR`): `b_rack` (kinematic root, `PRISMATIC` along `+Y`) + `b_tie` (`TrackRod`, `BALL` on `b_rack`, loop `BALL` on `b_upright`).
- Rear (`RL`/`RR`): `b_tie` (`ToeLink`, `BALL` on chassis at `in_m`, loop `BALL` on `b_upright`).

All tree joints per corner live in one contiguous `add_articulation([...])`, with all loop-closing `BALL` joints appended afterward for Newton v1.9.0 compliance. A calibrated 2x2 outer feedback loop drives `(q_lower, q_rack)` to match PhysX `(compression, wheel_steer)` without relaxing fixed-length or joint-closure tolerances.

## Modules
- `geometry.py`: Pure-NumPy `cars/manifest.json` parser (`W09_44`, `MCL33_14`, `VJM11_31`, `RS18_27`), rocker geometry derivation, `xyzw` quaternion & SE(3) transforms.
- `solver.py`: `BatchedSuspensionSolver` (Newton `SolverXPBD`, strict CUDA/CPU device selection, honest body-transform residual audit).
- `verify_joints.py`: Headless verification suite (basic revolute/prismatic/ball, closed 4-bar, full `±45 mm / ±0.42 rad` W09 4-corner envelope, optional `--also-cpu` parity).
- `solve_cache.py`: CLI connecting PhysX NPZ (`demo.npz` / `race.npz`) + `cars/manifest.json` -> linkage NPZ + audited JSON report.
- `api.py`: Pure-NumPy consumer API (`LinkageCache`, `load_links_frame`, `sample_links`, `validate_linkage_cache`, `run_linkage_pass`) with zero Newton/Warp import for `/env/usd` (`cars/rig.py`, `replay/r01/compose.py`, `setup/demo.py`).
- `race_job.py`: Isolated managed RTX PRO 6000 production launcher (`linksrace01`) with representative-corner validation gate and small-receipt-only return.
- `test_local.py`: Pure-NumPy local verification suite (`py_compile`, direct CLI `--help`, all-4-car manifest check, `demo.npz` alignment, `api.py` round-trip).

## Commands
```bash
# Local pure-NumPy verification (zero GPU, zero local installs)
python3 bahrain-2018/setup/newton_link/test_local.py

# Remote joint verification (/env/joint)
/env/joint/bin/python -u setup/newton_link/verify_joints.py --device cuda:0 --also-cpu --out newton_joints.json

# Remote PhysX cache -> Newton linkage NPZ (/env/joint)
/env/joint/bin/python -u setup/newton_link/solve_cache.py \
  --physx /work/jobs/physdemo01/demo.npz \
  --device cuda:0 \
  --out /work/jobs/linksdemo01/demo_links.npz \
  --report newton_demo.json

# Managed RTX PRO 6000 production race job (leaves race_links.npz on volume, returns small receipts only)
BH_PROFILE=fx BH_ACCEL=rtx BH_NVIDIA_AUTHORIZED=1 BH_RAM=24576 \
  modal run --detach setup/newton_link/race_job.py --run linksrace01
```

## Consumer API (`CarRig.drive` & `replay/r01/compose.py`)
```python
from setup.newton_link.api import LinkageCache

cache = LinkageCache("/work/jobs/linksrace01/race_links.npz")
rig.drive(tc, spin, steer, compression, cockpit=cockpit, drs=drs, links=cache.sample(t_sec, car=44))
```
