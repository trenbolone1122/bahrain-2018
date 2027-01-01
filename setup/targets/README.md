# Bahrain live take: cameras, fitted targets and reference checks

Use one 1,094-frame live take at 50 Hz per half. This directory holds fitted reference paths for a controller, not race telemetry, a finished physics cache or rendered-image QA. There is no footage, optical flow, composited plate or colour sampling from the clip in the export.

## Evidence and limits

[Formula 1's account](https://www.formula1.com/en/latest/article/triple-overtake-was-risky-hamilton.2Qm8LHNOSs4ySauWwkwogW) identifies Alonso, Ocon and Hülkenberg as the three cars passed by Hamilton on lap five. [The race recap](https://www.haasf1team.com/news/bahrain-grand-prix-race-recap-0) reports clear conditions. The wet half is a visualization on the same paths, not a second driving prediction.

The [official video page](https://www.formula1.com/en/video/race-hamiltons-triple-overtake-at-turn-1.6060953035001) identifies the move. Measurements were taken from the supplied copy of [Formula 1's broadcast extract](https://www.youtube.com/watch?v=tjBUOiirSQc), SHA-256 `05b2245a7a96882042c54d95d857d08ed4e3c09c7e12cc167abe00eb85098946`, H.264, 1,920 × 1,080, 2,046 frames, 40.92 s. Timing cues use the project's `av_report.md`, `av_events.csv` and `av_pass_events.csv`; those cues are not withheld.

The [FIA lap chart](https://www.fia.com/sites/default/files/02-bahrain-lap-chart_1.pdf) establishes the event and grid, not within-lap distances. The [FIA circuit sheet](https://www.fia.com/sites/default/files/2018_bahrain_gp.pdf) gives 5.412 km and 246 m between timing and start; the [event map and media kit](https://www.fia.com/sites/default/files/2018_fia_f1_bahrain_grand_prix_media_kit.pdf#page=8) give a 1,090 m pit straight. The actual scene keeps its original fitted paint at station 249 m, a 3 m difference. Use the [race gallery](https://www.formula1.com/en/latest/article/gallery-the-best-images-from-bahrain-2018.24gKS7RBcs2q8acEMwIceM) for period appearance, not timing.

The [lap archive](https://f1archive.org/api/v1/sessions/2018/bahrain/race/laps) reports lap-four line times of 911.419, 911.475, 911.809 and 911.931 s for 27, 31, 14 and 44, respectively. These are session timestamps, not elapsed time from lights out. Lap-four records are marked `is_accurate=false`; lap-five sector-one durations are 31.366, 32.066, 31.114 and 30.206 s in the same car order. The [session metadata](https://f1archive.org/api/v1/sessions/2018/bahrain/race) says `has_telemetry=false`. The fit uses timing as a constraint, not as independent validation. Relative to 44, the three fitted timing-line leads are 0.50984, 0.45407 and 0.12110 s versus 0.512, 0.456 and 0.122 s in the archive. The fitted front axle of 44 reaches s=0 at t=+0.02047 s, about 1.02 frames later than the clock origin.

## Two clocks

Picture time is frame number n divided by 50. The picture stride is always 20 ms. For physics, read `cameras.csv:time` from `bh::raceTime`; do not rescale the camera or skip forward in the solver.

| Shot | Frames inclusive | Race time at first centre (s) | Full shutter (ms) | View |
|---|---:|---:|---:|---|
| S1 | 0-305 | −3.350 | 9.0 | High straight |
| S2 | 306-491 | +2.880 | 7.0 | Head-on straight |
| S3 | 492-719 | +6.600 | 6.5 | Braking and T1 |
| S4 | 720-959 | +11.160 | 8.0 | Exit pan |
| S5 | 960-1093 | +15.960 | 8.0 | Climb after T3 |

S1 uses `(n−167.5)/50`; S2-5 use `(n−162)/50`. The centres of 305 and 306 are 0.130 s apart: about 5.5 extra frames, or 0.110 s, of race time are absent at the cut. The original clock is uncertain by roughly 1-1.5 frames. Continue integrating through the omitted interval and sample only the requested picture shutters. No blend across cuts.

The reference wipe begins at 1071, leaves its last live sliver at 1093, fully covers 1094-1096 and reveals the onboard replay from 1097. The export continues the original dry lens under the wipe, not the graphic; late S5 is extrapolated. Last centre: picture 21.86 s, race 18.62 s. Duration: 21.88 s per half or 43.76 s for two identical 1,094-frame passes. No onboard, duplicate replay frames or end card.

## Coordinate and file contract

Original coordinates only: metres, timing line on centre at the origin, +X down the straight, +Y driver's left, +Z up. Any assembly translation must move camera, road, vehicles and spray together. Angles are radians; times seconds.

- `chassis.csv`: 2,719 ticks at 120 Hz from −4.000 to 18.650 inclusive; four rows per tick, car order 44, 14, 31, 27. Includes 650 ms of pre-roll before the first picture centre and 26 ms beyond the last shutter close. Position is the front axle projected on the ground. Do not use it as the rear-root asset position or centre of mass.
- `speed` is horizontal m/s, `ax,ay` longitudinal and lateral m/s². `steer` is handwheel angle; `frontL,frontR` are the authored tyre steer angles, positive left. Gear, pedals (0-1), rpm, accumulated spin (rad), heave (m), pitch (positive nose up) and roll (positive left side up) are fitted or inferred. For reference body orientation use Rz(yaw) Ry(−pitch) Rx(roll), then the minimum rotation from +Z to the road normal (`nx,ny`, positive z). Apply heave along the normal once. Never add these offsets to already solved physics transforms.
- `s,d`: closest horizontal station and signed lateral distance, positive left. `gaps.csv` samples all four cars, relative to 44, with projected axle coordinates even when hidden or off-screen. `crossings.csv` gives continuous roots: positive `ds_a_minus_b` means A ahead. Blank picture number means the event falls in the broadcast cut. Line events use 44 as comparison; level events list the passing car first.
- `road.npz`: float32 `points[N,3]`, int32 `indices[M,3]`, uint8 `kind[M]` (0 asphalt, 1 kerb tops, 2 support apron). Stations −380…1,200 m, 0.5 m rows near T1-3, 1-2 m on straights. Every sixth transverse vertex of the original 60-column asphalt, matching diagonal, +0.12 m overlap. Kerb tops are the dry surface triangles themselves. Use the highest downward hit; this is not a closed barrier mesh.
- `cameras.csv`: centre `eye,target,up` and open/close eye and target vectors from `bh::lens`, `vfov` in radians, `focal_px` at 1,920 wide, focus and nominal lens radius in metres. The dry plan's shutter values and `linear_exposure` are authored choices, not broadcast EXIF or physical RTX exposure multipliers.
- `camera_layer.write(stage,csv_path)` creates one `/World/ShotCam` at 50 fps and 50 time codes/s, centres 0…1093, shutter keys at `n ± 25 × shutter`, plus guards at four cuts. Sample OVStage with picture seconds, vehicle caches with race seconds. USD near/far 0.05/3,000 m, sensor rate (0,1), neutral exposure, DOF and native blur off for external linear-light accumulation. The 9.6 mm sensor is 0.096 in [USD's tenths of a scene unit](https://openusd.org/release/api/class_usd_geom_camera.html).

## Estimated passes and reference timing

Screen alignment is not longitudinal equality. For overlap estimates only, use a 5.65 m station window. It ignores corner radius and lateral separation and cannot establish contact or actual clearance.

| 44 vs | Enters window (frame) | Front axles level (frame) | Race time (s) | Station (m) | Lateral split (m) | Leaves window (frame) |
|---|---:|---:|---:|---:|---:|---:|
| 14 | 227.43 | 287.39 | 2.398 | 211.50 | 4.75 | 335.15 |
| 31 | 435.41 | 492.77 | 6.615 | 594.01 | 2.97 | 636.55 |
| 27 | 476.06 | 630.51 | 9.370 | 712.06 | 5.03 | 645.07 |

At the 661 m line the visible wing order is 27, 44, 31, 14 (clip f543.30, 547.05, 550.40, 565.30; estimated read error 0.3-0.4 frame). Fitted wing projections are f543.48, 546.87, 550.91, 564.72. Front axles cross later, at f544.47, 547.83, 551.99, 565.75. Car 14 then draws level with 31 at f699.41. By f1093, 27, 14 and 31 trail 44 by about 36.2, 42.7 and 71.0 m along the road.

The earlier nose alignment of 44/14 is read at f272.50, model f272.73; 44/31 camera bars f382.80, model f381.92. On exit the projected outlines are only approximations: C27W/C27T check 27's left front tyre/wing against 44's rear; C3127 checks 31's tyre against 27's rear; O1431/C1431 check overlap and clearance of 14/31. The largest error among the 15 reused cues is C1431 at f859.46 versus f868.0 ±0.5, **8.54 frames early** for the fitted target silhouettes. The S5 nose-versus-board check for 27 is 3.20 frames early. These are not measurements of the final car meshes.

## Reserved image checks

`withheld.csv` contains 83 readings from 18 zero-based source frames at native resolution. These were reserved for checking this export, not used to retune it. The S3 and S4 readings avoid the available original axle-click frames. They are not statistically independent of the historical solve, which used the same broadcast and nearby frames.

Pixels start at top left. `axle` estimates the midpoint between visible front tyre contacts; `capFR/RR` is the outside wheel-face centre; `nose` is the lower tip. Car 0 denotes a fixed feature: inner white paint boundary L/R, pit-exit knee, divider junction, apex marker foot or P ZERO left-edge midpoint. `read_tol_px` is a plausible reading tolerance, not a formal confidence interval; blurred S1 can be ±25 px. Lines use minimum point-to-projected-polyline distance, not two-axis registration. Car errors are Euclidean distances. Pair error is the residual of the 2D gap vector between matching features on two different cars in one picture.

| Shot | Car points | Median / worst (px) | Worst car check | Median pair error (px) |
|---|---:|---:|---|---:|
| S1 | 8 | 28.4 / 82.1 | 44, f275 | 22.0 |
| S2 | 10 | 47.9 / 75.5 | 27, f467 | 22.7 |
| S3 | 20 | 10.0 / 36.7 | 31, f526 | 14.8 |
| S4 | 12 | 78.4 / 210.6 | 27, f894 | 81.1 |
| S5 | 4 | 15.1 / 100.1 | 27, f985 | 61.8 |

The 54 car checks have median error 26.9 px. Worst: 27's right rear cap at f894, projected (1316.5, 701.0) versus observed (1527, 709) ±6 px. The 59 pair checks have median 19.1 px and maximum 173.4 px (14-27 rear caps at f894). The 22 paint checks have median 6.0 px and maximum 140.9 px (f787, left edge entering T2); seven fixed points have median 26.2 px and maximum 38.2 px (f553 divider). Do not infer a single global pan correction: at f954 car 14 is too far right while 27 is too far left.

As an integration check only, the first PhysX calibration return `physfit01/projection.npz` gave car median 26.5 px, worst 207.7 px on the same f894 wheel, maximum wing-line timing error 0.58 frame and C1431 6.61 frames early. This is not necessarily the selected cache. Recheck the selected simulation and compare pixels on the actual dry frames, especially S4.

## Reproduction

Run from the project root with C++17, Python and NumPy. Rebuilding needs the original `apex/` sources and `queue_plan.py`; the exported data, projection test and camera writer otherwise stand alone. Only the USD writer needs the `pxr` bindings.

```sh
bash setup/targets/build.sh
python3 -B setup/targets/validate.py
python3 -B setup/targets/validate.py --details
python3 -B setup/targets/validate.py --cache path/to/race.npz
python3 -B setup/targets/camera_layer.py
```

`--details` prints one CSV row per observation; combine with `--cache` for a solved cache. A reduced cache needs `time,car,front_pos,quat` (xyzw); its virtual front point can include heave and its wheel caps are rigid estimates. Full caches use actual `wheel_pos,wheel_quat,width` for caps. S4 timing uses simplified unsteered tyre/wing extents on the body. No occlusion or final raster test is implied.

The 120 Hz rebuild reproduced all five generated files byte for byte. Optional `bash setup/targets/build.sh --hz 240 --out DIR` produced 5,437 ticks; every second sample matched the 120 Hz file excluding tick IDs. CPU checks found 30,044 mesh points, 53,544 upward triangles and support under 43,504 nominal 120 Hz wheel rays, all on asphalt. Maximum front midpoint surface error 0.1564 mm. These are geometric checks, not Warp or vehicle contact results.

Use `camera_layer.py --output path/to/shot.usdc` for a standalone layer. Reopened USD verification of 3,282 shutter transforms gave maximum origin error 4.58e−13 m, axis-vector error 7.85e−16 and focal-length error 0.002721 px at 1080p. Those check the export against the fitted camera, not the camera against the race.
