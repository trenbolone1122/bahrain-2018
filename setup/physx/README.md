# Bahrain vehicle motion

The accepted take is `physfit02`. Use its **same** `race.npz` for dry and wet. It is a fitted visualization, not F1 telemetry, a tire-compound test or a prediction of wet stopping distances. All four chassis and 16 wheel contacts are simulated by OVPhysX in CPU mode.

## Reproduce

Run from the project root after the authorized installation in `setup/STATUS.md`. The sim environment must stay separate from the USD, renderer and Newton environments. Package pins are in `setup/sim.txt`, with the core simulation subset in `setup/physx/requirements.txt`.

```bash
SIM="$BH_ENVS/sim/bin/python"
"$SIM" setup/physx/run.py smoke --out setup/records/check-physx/demo.npz
# Separate process on a CUDA-capable host; never run the vehicles in DirectGPU.
"$SIM" setup/physx/run.py sphere --device cuda --out setup/records/check-physx/sphere_cuda.npz
"$SIM" setup/physx/run.py race --hz 120 --drive lsd --grip 2.60 --downforce .00355 --drag .0008 \
  --manifest cars/manifest.json --road setup/targets/road.npz --targets setup/targets/chassis.csv \
  --out setup/records/check-physx/race.npz
```

The race command also reads `setup/targets/crossings.csv`. It writes a dynamic USDA input scene, the full NPZ, a JSON report and a separate 240 Hz braking scene and cache. The controller must run to reproduce the maneuver; starting the USDA scene alone does not replay the controls. For the managed launcher, the task is `physfit`, CPU profile `fx`. The retained artifacts are under `jobs/physfit02/` on volume `bahrain-ovrtx-work`. The local projection and driver extracts are for checking, not rendering.

## Setup evidence

- `setup/records/physdemo01/`: the installed [vehicle sample](https://nvidia-omniverse.github.io/PhysX/ovphysx/latest/read_write/vehicles.html) ran unchanged, with chassis, engine and four wheel readouts. The stock scene uses Y up and +Z forward; the new scenes author +Z up and +X forward instead of copying those transforms.
- The project demo checks all four managed inputs after every tick. Across 1,080 samples at 120 Hz, maximum normalized input error was 1.43e-8. Peak/final speeds were 19.8334 and 0.0000177 m/s. Travel was +64.634 m forward and +8.772 m left, peak steering +0.036 rad, change in front-minus-rear compression 5.547 mm. All wheels reported contact. The cache is also under `setup/physx/demo.npz`.
- CPU and CUDA sphere tests are separate. Both settled to 0.24999997 m center height for a 0.25 m radius. A GPU-enabled scene with ordinary readback had returned host memory, insufficient evidence of CUDA dynamics. The accepted `setup/records/warpphys03/sphere_cuda.json` uses [DirectGPU](https://nvidia-omniverse.github.io/PhysX/ovphysx/latest/simulation_data/gpu_data.html): GPU dynamics, suppressed automatic host readback, device 0, position and linear velocity both on `cuda:0` before copying. Tail speed peaked at 2.68e-6 m/s on GPU and 0 m/s on CPU. Vehicle tests do not claim GPU dynamics.

## Model and driver

The four rigs share the dimensions checked against the supplied manifest: 3.725 m wheelbase, 1.628/1.544 m front/rear track, 0.327410/0.326835 m loaded radii. Mass and handling are **estimates** for this reconstruction, not verified team settings. Each body has mass 815 kg, diagonal inertia (255, 1200, 1340) kg m² and center of mass (1.70, 0, 0.29) m from the rear-axle ground origin. Each front/rear spring is 185/220 kN/m with 7.10/8.25 kN s/m damping, 85 mm travel and approximately 9.9 mm static sag. Brake limits are 4,400/3,500 N m per wheel, rear drive limit 5,200 N m total. The effective dry tire-friction parameter 2.60 is a model fit. Aerodynamic accelerations are 0.00355 times horizontal speed squared downwards and 0.0008 times that squared speed against travel, applied at the center of mass via the [one-step force channel](https://nvidia-omniverse.github.io/PhysX/ovphysx/latest/read_write/attributes/rigid_body.html).

The simulated origin is near Turn 1 at world (710, −10, 3) m. A 0.6 s off-camera pre-roll begins on the graded mesh with one initial body velocity write, including an allowance for wheel inertia. Read-only wheel speeds build up through rolling contact. From then on only steering, drive and brake commands plus the aerodynamic force are written. There are no per-frame pose or velocity edits, substantial external tracking forces, or kinematic intervals. Gravity is handled by the vehicle component; the chassis must not receive it a second time.

The controller differentiates the reference front-axle XY positions using a 150 ms local cubic. It combines feed-forward acceleration with position and velocity feedback, estimates required front lateral force using the measured rear force and yaw moment, and solves for steering using an approximation of the [PhysX tire model](https://github.com/NVIDIA-Omniverse/PhysX/blob/ovphysx-0.8.1/physx/source/physxvehicle/src/tire/VhTireFunctions.cpp). The SDK, not the controller, integrates forces, suspension and angular velocity. The example's vehicle controls and raw-wheel API patterns are illustrated in [NVIDIA's mixed-drive scene](https://github.com/NVIDIA-Omniverse/PhysX/blob/ovphysx-0.8.1/ovphysx/tests/data/vehicle_read_write.usda).

The first calibration, `physfit01` (basic drive, friction 2.55, downforce coefficient 0.0032), failed tracking and rolling: the equal torque split spun the unloaded inside rear wheel, with 0.315 peak longitudinal slip and 1.049 m peak path error. The selected run uses a load-sensitive limited-slip approximation capped at a 4.5:1 ratio. It trims throttle against combined-slip capacity and splits torque across the rear hubs only. It is not a detailed gearbox or differential simulation.

[Raw-wheel torque commands](https://nvidia-omniverse.github.io/PhysX/ovphysx/latest/read_write/attributes/vehicle_wheel.html) are write-only. The driver checks all mapped float32 values before commit, actual steering after each step, and the wheel response independently via inertia times angular acceleration, damping and measured tire moment. The mapped pedal and measured steering error peaked at 7.95e-8 normalized. Torque residual was 12.12 N m RMS and 19.60 N m at the 95th percentile. The 181.02 N m peak is not an exact instantaneous comparison: PhysX exports the last substep's tire force, not the interval mean. No torque readback is inferred from the write buffer.

## Accepted validation

The job receipt and numerical evidence are in `setup/records/physfit02/receipt.json` and `race.json`. The retained 5,503,578-byte race cache has SHA-256 `b042619bc462776bc6583934c7edb4cd128731f8b7f0f931b94bed2a543475ab`.

| Test | Result |
| --- | --- |
| Path versus fitted XY, −3.36 s onward | RMS 3.38 mm, p95 5.37 mm, maximum 18.78 mm (#27 at 6.6833 s). This is not optical or broadcast accuracy. |
| #44's front axle level by road station | #14 at 2.397859 s, #31 at 6.613277 s, #27 at 9.370115 s. Largest discrepancy from target crossings: 0.1092 frame at 50 Hz. Road-plane station projection cross-checked to 4.02 mm against the target stations. |
| Separation | Minimum sampled separating-axis bound 0.1618 m between #27 and #31 at 8.4667 s, for 2 m × 5.6159 m oriented rectangles. A conservative sampled XY test, not a mesh collision solver. |
| Wheel contact | 43,504 of 43,504 SDK samples in contact; normal loads 185-8,766 N. This does not replace the independent Warp check against rendered road geometry. |
| Slip | Peak absolute longitudinal slip 0.10735, #31 braking at 6.7583 s. At below 1% throttle and both brakes, p95 absolute SDK slip was 0.000978 across 132 wheel samples. |
| Pitch and roll | Body pitch −1.900° to +1.751°, roll −1.735° to +0.804°, including road grade. Front-minus-rear compression changed 8.72-13.59 mm from approach to braking. |
| Finer step | Independent 240 Hz solve, compared at 343 common ticks over 5.95-8.80 s. Max front XY difference 3.27 mm, velocity difference 0.101 m/s, compression difference 0.255 mm. Both runs had continuous contact. |

## Cache contract

Time is continuous race seconds, not picture frames. `time` is 2,719 samples from −4 through 18.65 s at 120 Hz. `car` is [44, 14, 31, 27], `wheel` is [FL, FR, RL, RR]. Arrays use time, car, then optional wheel and vector axes. Distances are metres and angles are radians. Positions are already transformed back into the rendered world.

- `pos`, `quat`, `vel`, `angvel`: chassis COM world pose (xyzw) and world velocities. `asset_pos` already subtracts the rotated body offset once. Pair it with `quat` for the nominal rear-axle origin. `front_pos` is the corresponding front-axle floor anchor, including heave and pitch.
- `wheel_pos`, `wheel_quat`: measured world hub center and xyzw orientation. They include suspension, steer and wheel rotation; do not apply these twice. `wheel_steer` is positive left about +Z, `wheel_speed` positive rolling about +Y. `spin` lifts native `rotation_angle` by whole turns consistent with angular velocity. `compression` is jounce minus static sag, positive upwards.
- `throttle`, `brake`, `brake_rear`, `steer`: normalized commands and actual steering. `drive_torque`, `brake_torque` are individual mapped commands in N m. `aero_force` stores the only non-vehicle input force.
- `contact`, `normal`, `load`, `suspension_force`, `slip`, `slip_angle`, `tire_force`, `mu`, `wheel_dir` are wheel telemetry or projections of it. `hit` is the SDK's query point, not a new ray from the end-of-step pose. For end-of-step spray and clearance checks, raycast from the current hub positions.
