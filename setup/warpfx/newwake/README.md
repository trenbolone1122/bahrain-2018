# Bahrain wet-replay wakes

The four main cars and ten traffic cars consume disjoint columns of a single verified water film. This solver does not steer, retime or reposition cars, change the road, relight the set or add anything to the dry stage.

## Scene contract

- The main job, `warpwake01`, reads the measured simulation state from `jobs/physfit02/race.npz`. It selects car columns 0-3 in the order 44, 14, 31, 27.
- The separate field job uses `--traffic`. It selects columns 4-13 in the order 10, 20, 28, 55, 9, 18, 8, 2, 35, 11. These background cars use kinematic hubs, speed-based axle loads and deceleration proxies, not 10 additional PhysX vehicle solves.
- Both read `jobs/filmwake02/fx/displacement.npz`. Each interval's `airborne_l` is the water already removed from the film, less water returned to the sides of the tracks. No second efficiency multiplier is applied.
- Reference `fx/spray.usdc` with an explicit target path: `/World/Spray` for the main job and `/World/TrafficSpray` for traffic. Each contains `Fan`, `Mist` and `Looks`. Replace the previous spray reference rather than stacking it. The independent road effect references `/World/WaterTracks` from the film job.
- Units are metres, Z up, world coordinates. No additional chassis, wheel or stage offset belongs on a spray root.

## Motion, water and optical model

The 2,719 source states span −4.00 to 18.65 seconds at 120 Hz. Emitters interpolate hub and wheel state through the 2,718 intervals. Each packet samples a sub-tick location within the tread. The shared unshifted road-depth function shapes its contribution, normalized to the available dynamic film. The CUDA kernel checks the actual road mesh and rejects unloaded, dry, detached and near-stationary contacts. A nonzero water interval with no accepted emissions fails the job.

The fan represents 0.85-2.70 mm drops, the mist 0.16-0.50 mm drops. The solver adds the hub's world velocity to the local launch impulse. Speed, tread width, normal load, wheel rotation, braking and water depth affect launch. The air field is an authored model of two rolling vortices, rear upwash, lateral drift and turbulent shedding, not a measured airflow or a CFD solution. Gravity and quadratic relative-air drag act at 240 Hz. Road-segment hits retire packets; lifetime is bounded at 0.64 s. The 0.65 s pre-roll fills the first exposure.

Only `setup/targets/cameras.csv` maps the source clock to output. USD time codes are frames 0-1093 inclusive at 50 fps. Keys 305.499999 and 305.5 guard the source-time skip; these are not extra rendered frames. Thus each points attribute has 1,096 samples for 1,094 pictures. Particle IDs persist across exposures. A recycled mesh slot has two intervening collapsed samples, avoiding long interpolated streaks between unrelated trajectories.

Each packet is a numerical water parcel, not one literal millimetre drop. The renderer uses small, disconnected, two-sided triangles with fixed topology. Their combined broadside area scales with packet litres, with compressed inverse-diameter weighting and an age envelope. The number of facets may fall to respect the byte limit without changing any simulated water. Width and edge caps still take precedence; the sidecar reports the fraction of requested area retained. The maximum triangle edge is 39 mm for fans and 31 mm for mist. Scalar opacity is 0.88 for fans and 0.94 for mist. There are no attached textures, emissive colors, billboards or transparent rectangular patches.

## Reproduction and validation

Use the pinned simulation and OpenUSD environments in separate processes. These commands describe a reproduction on a prepared host from the project root. Use a new, empty output directory, not a verified cache. Simulating the main job requires its own approved GPU allocation. Do not resubmit a managed launcher to check status.

```sh
export OPENBLAS_NUM_THREADS=1 PXR_WORK_THREAD_LIMIT=8
scripts=setup/warpfx/newwake
film=/work/jobs/filmwake02/fx/displacement.npz
race=/work/jobs/physfit02/race.npz
out=/tmp/bahrain-new-primary
/env/sim/bin/python -B "$scripts/solve.py" --cache "$race" --film "$film" \
  --out "$out" --packets 2450000
/env/usd/bin/python -B "$scripts/author.py" "$out/droplets.npz" \
  --out "$out/spray.usdc" --grains 6 --filaments 4 --max-gb 17.5
/env/usd/bin/python -B "$scripts/author.py" "$out/spray.usdc" --verify-only
```

The managed launcher also verifies input hashes, runs the CPU/CUDA smoke comparison, checks the prior contact and spray jobs, compresses the cache member by member, caps all outputs at 20 decimal GB and reopens the volume copy. For the field group, use a different output directory and pass `--traffic` to all three commands. The group's packet and byte budgets are separate. The offline fixture `qa.py` needs OpenUSD and NumPy only. It tests water accounting, per-litre geometry, fixed slots, both roots and cut guards; it is not a CUDA run or an image test.

The main managed run uses volume `bahrain-ovrtx-work`, receipt `jobs/warpwake01/result.json` and files under `jobs/warpwake01/fx/`. Keep the large NPZ and USDC there. The small local records are collected in the `warpwake01/` subdirectory of this source folder.

- `warp.json` compares the smoke kernel against NumPy and Warp CPU. `wake_probe.json` checks a repeated live GPU subset with deliberate dry controls.
- `contacts.json` covers the principal wheel-road audit. `spray.json` records physical sample counts, interval volume, impacts and selected local wake profiles.
- `droplets.npz` stores IDs, birth and hit times, emitted volumes, diameters, world positions and velocities. Open with `allow_pickle=False`. `offsets[f]:offsets[f+1]` selects the active records at output frame `f`.
- `spray.film.json` records the closed-layer byte count, capacities, actual facets per packet, triangle limits and open-stage active counts/areas. These are geometric measurements, not optical-density measurements. Review motion and exposure in OVRTX before accepting appearance.

The reported width is the 2nd-to-98th percentile lateral span. Height and aft length are 98th percentiles of active packet centres behind the local rear axle, relative to the road tangent at emission. The centre fraction is the proportion of those packets in a 1.10 m wide centre strip. These diagnostics do not measure screen-space size or distinguish car occlusion.
