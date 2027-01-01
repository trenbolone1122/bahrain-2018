# Sakhir wet road: tire displacement and shoulder deposits

The verified pass is `filmwake02` on `bahrain-ovrtx-work`, mounted at `/work`. Reference `/work/jobs/filmwake02/fx/WaterTracks.usdc` at the explicit prim `/World/WaterTracks` in the wet scene only. The crate's default prim is `/World`; metres, Z up, 50 fps, frames 0-1093. It contains no car, airborne spray, lighting, plate, texture or external geometry dependency.

The paired `/work/jobs/filmwake02/fx/displacement.npz` is the only water budget for both spray groups. The committed `fx/displacement-verified.json` certifies that file; require `ok` and the matching SHA-256. Require the top-level `result.json` to pass before referencing the crate. Local copies of the small evidence files are in `records/filmwake02/`; the copies of the large assets remain on the volume.

## Inputs and interpretation

The authoritative native clock is 2,719 samples at 120 Hz, −4.000 s to +18.650 s. The four foreground cars use the measured wheel centres, velocities, steer axes, contact state and load from the existing vehicle solve. The ten traffic cars use front-axle poses and the original traffic corner model, including the support envelope of both authored tire sets. Traffic axle load and pedal values are proxies, not another PhysX solve. Spin rate on those cars is the derivative of their authored spin angle.

Input | SHA-256
---|---
`/work/jobs/physfit02/race.npz` | `b042619bc462776bc6583934c7edb4cd128731f8b7f0f931b94bed2a543475ab`
`/work/replay/r01/traffic/traffic.npz` | `a5e433f3fc4a6900d493a02474b271459d79385e03a33f7d8bb8cd0025cf3337`
`setup/targets/road.npz` | `31ad8c3e219486a1a3c9d5422a8bfcae3b73cbcc952cd313166e684087157b33`
`setup/targets/cameras.csv` | `d2182a3644f3bf4a2f771862029b920d8a8169f3bcd29a05bc0c03d590b46c71`
`replay/r01/track/water.py` | `5f59632e7837639994d78226563424462f2abbe93b34b7104a4416dc1592e21b`

Load the ledger with NumPy and `allow_pickle=False`. Cars are in order 44, 14, 31, 27, 10, 20, 28, 55, 9, 18, 8, 2, 35, 11. The second axis slice `0:4` belongs to the primary spray, `4:14` to traffic. Wheels are FL, FR, RL, RR. All floats except native seconds are float32.

Field | Shape | Units or meaning
---|---|---
`time`, `car`, `wheel` | 2719, 14, 4 respectively | float64 seconds, int32 race numbers, Unicode labels
`wheel_pos`, `hub_vel` | 2719 × 14 × 4 × 3 | world hub metres and m/s
`contact_xyz`, `contact_xy` | 2719 × 14 × 4 × 3 or 2 | independent road hit, metres
`normal`, `forward`, `axis` | 2719 × 14 × 4 × 3 | up, rolling tangent, left tangent in world space
`contact`, `load`, `speed`, `wheel_speed` | 2719 × 14 × 4 | boolean, N, m/s, rad/s
`brake` | 2719 × 14 | normalized
`radius`, `width` | 14 × 4 | loaded radius and tread width, metres
`depth_mm` | 2718 × 14 × 4 | area-weighted incoming thickness in the swept patch
`available_l`, `swept_l`, `ridge_l`, `airborne_l` | 2718 × 14 × 4 | litres over each adjacent native interval

An invalid contact has a finite fallback centre one radius below its hub and +Z normal, not permission to emit. If either endpoint is invalid, the interval depth and all four volumes are zero. The ledger records `airborne_l = swept_l - ridge_l`; do not subtract the shoulder volume again or treat the base depth field as additional spray.

## Surface model

Warp on CUDA ray-tests all hub centres against the measured road mesh. Successive steering planes bound the swept patch through each 120 Hz interval. The shared road grid has 50 mm station spacing and 25 mm transverse spacing and uses the road-frame area Jacobian through the corners. Its starting water comes directly from the analytic `water.depth_mm` function. Tread and shoulder threads compete for a single owner per cell and step, so wheels cannot spend the same water simultaneously. Load, speed, tread pressure and available depth set partial removal. Shoulders receive a normalized, outward-biased share. Integer reductions use 10 nL quanta.

This is an effective shallow-film model, not a measured rain rate or a full tire-flow CFD solve. Exchange with adjacent unswept pavement is approximated by exponential refill (5.6 s) or ridge relaxation (1.15 s). The instantaneous sweep partition balances; the whole field is not a closed tank. The accounting totals accumulate repeated encounters with water and are not initial rain volumes.

The optical history samples the centre of each five-row, 250 mm strip element, retaining 25 mm lateral resolution. A road-fixed aggregate threshold controls where a partially recovered channel stops being visible; a later impulse always supersedes the old state. Exposure uses two rough, dark binder materials and a slightly smoother shoulder. Quads use the source ground height plus 2.23-2.41 mm for binder or 2.48-2.66 mm for the ridge. These offsets are render clearances, not the actual numerical water depth. Each mesh has fixed topology; inactive patches collapse to their own upstream edge. Sparse point keys cover the 1,094 picture frames as a union, with pre-roll and two additional keys across the 305/306 edit.

## Reproduction and checks

Use the source tree from the project root. A small, non-GPU fixture can be run with a standalone OpenUSD Python containing NumPy. It independently checks the two-pass arithmetic and authors/reopens a small sloped-road crate across the broadcast cut. It does not replace the live CUDA gate.

```sh
work=$(mktemp -d)
src=replay/r01/water_tracks
g++ -std=c++17 -O2 -ffp-contract=off -Iapex "$src/chart.cpp" -o "$work/chart"
PXR_WORK_THREAD_LIMIT=1 /env/usd/bin/python -B "$src/author.py" fixture "$work"
```

`job.py` is the isolated worker and contains the authorized submission and wait syntax. Do not restart the completed job to check status. A future rebuild needs new approval, a new output name and an unused call sentinel. The pinned fx image separates Warp 1.19.0 from standalone USD 25.11. A live, repeated CUDA fixture tests an overlapping third tire and a later second pass against an independent straight-sweep calculation before the full simulation. The worker then reopens the copied ledger, publishes the checkpoint, authors the crate on scratch, commits it and reopens the volume copy in a fresh process.

- Verified on one RTX PRO 6000, 6 CPUs, 32,768 MiB, 1,800 s limit, retries 0. Initial `filmwake01` was stopped at launcher import; it is not an input.
- Ledger SHA-256 `ebb9607059fe8d1bef5c36a7edfbcd93773893edc1b3a25f793d767401be6ab7`. All 43,504 foreground contact samples were accepted. The modeled airborne budgets are 608.627 L for the primary group and 1,031.239 L for traffic.
- Crate SHA-256 `bded2c932351f6e52cdc4b8672999209b60d77c4d17d0eda694484fc1ff1d417`. The fresh process checked all 12,418 meshes and their bindings, counted 3,518,348 triangles and 1,097 distinct point keys, and read 3,605 point arrays on sampled meshes.

These are native solver and USD checks, not image approval. In a wet OVRTX pilot inspect contrast beneath the tires, edge highlights, and painted lines at 333, 590, 640 and 844, plus grade clearance and the static track's atlas boundary near the end of the final shot. World-wide active counts in `WaterTracks.json` do not imply camera visibility.
