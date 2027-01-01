# Warp contact and wet-replay effects

Run these scripts from the project root after the approved environments are installed. The `sim` interpreter needs Warp 1.19.0 and NumPy, and the separate `usd` interpreter needs OpenUSD, NumPy and Pillow; the project pins are in `setup/sim.txt` and `setup/usd.txt`. No scene SDK needs importing into the other process.

## Connection test

```sh
SIM=.envs/sim/bin/python
USD=.envs/usd/bin/python
FX=setup/warpfx/demo
"$SIM" setup/warpfx/smoke.py --device cuda:0 --out "$FX/smoke.json"
"$SIM" setup/warpfx/spray.py setup/physx/demo.npz --demo --device cuda:0 --out "$FX" --strict
"$USD" setup/warpfx/mesh.py "$FX/droplets.npz" --out "$FX/spray.usdc"
"$USD" setup/warpfx/qa.py --demo setup/physx/demo.npz --layer "$FX/spray.usdc"
"$USD" setup/demo.py --cache setup/physx/demo.npz --spray "$FX/spray.usdc" --out "$FX/rig.usdc"
```

The demo's flat road is a two-triangle test pad. A 0.71 mm film is active from 1.72 to 3.50 seconds. Check USD frames 100 and 120, corresponding to 2.00 and 2.40 seconds. The rig loads the spray by relative path; keep each layer with its referenced files.

With seed 20180408 and 1,024 droplets, the smoke kernel gave 375 hits on CPU and CUDA, both bitwise repeatable. Maximum CPU-CUDA discrepancies were 0.00000191 m and 0.00000167 m/s, with zero hit-tick differences. The separate double-precision NumPy oracle is available via `--device numpy`; it does not certify either Warp backend. Use `--device cpu` for explicit Warp CPU diagnostics, never to stand in for a CUDA test. The GPU hardware, mode and numerical evidence are recorded in the smoke JSON.

The actual one-car CUDA connection test hit all 12,960 road rays; maximum absolute loaded clearance was 0.322 mm rounded up. It emitted 528 coarse and 429 fine parcels, 270 of which hit the ground. The reopened meshes had 116 and 163 active parcels at frames 100 and 120. These are setup results, not four-car or renderer validation.

## Replay

The original simulation used the full native 120 Hz race cache, not the reduced camera projection file. Its recipe below is for provenance, not a prerequisite for a new look. When `warprace01/fx/droplets.npz` is available, skip the simulation and proceed to the CPU conversion.

```sh
FX=replay/r01/cache/warp
"$SIM" setup/warpfx/spray.py setup/physx/race.npz --device cuda:0 \
  --road setup/targets/road.npz --cameras setup/targets/cameras.csv \
  --water replay/r01/track/water.py --out "$FX" --strict \
  --seed 20180408 --rate 288 --slots 128
```

Use `--dry-only` to check support and spin before the wet pass. With `--strict`, any persistent contact flag stops processing. Without it, a flagged diagnostic is still saved as FAIL, and the wet simulation can be previewed for diagnosis. Fix the source cache or road, then rerun the checks. Do not retime wheel motion or interpret the spray as a wet-grip prediction.

The authored layer is an overlay for the wet replay only. Meshes `/World/Spray/Fan` and `/World/Spray/Mist` are already in metres, Z up, with the same world origin as the input road and wheel centres. If the whole world is rebased, apply the same translation exactly once. The timeline uses USD frame IDs 0-1093 at 50 Hz. The source clock in `cameras.csv` is in seconds; the 0.11 s omission between frames 305 and 306 is not extra physical acceleration. Two fractional guard keys keep the shutter on its own side of that cut.

The dry diagnostics use three [Warp mesh rays](https://nvidia.github.io/warp/v1.19/language_reference/_generated/warp.mesh_query_ray.html) per wheel per physics tick: centre and ±40% of tread width along the axle. The closest normal-projected clearance relative to the loaded radius is compared with +18 mm floating and −24 mm penetration thresholds. Only grounded wheels with load over 1 N enter these gates. Rolling speed is angular speed times loaded radius, compared to hub velocity projected onto the local rolling tangent. The free-rolling gate uses speed at least 8 m/s, brake below 3%, and off-throttle rears or undriven fronts. Absolute slip over 8%, missing support or a clearance excursion persisting for at least 75 ms is flagged. Thresholds are reconstruction diagnostics, not measured tyre properties.

For `physfit02`, the strict CUDA contact job `wheelcheck01` covered 2,719 physics ticks on all 16 tyres. All 130,512 queries hit asphalt, none the kerb or apron. The 43,504 loaded observations had nearest support gaps from −2.600 to +0.108 mm (rounded) and absolute 95th percentile 1.413 mm. No unsupported wheel, single-tick threshold crossing or persistent flag was reported. The 18,182 eligible rolling checks included 17,912 fronts and only 270 rears. Absolute slip peaked at 1.032% (#44 FR), with 95th percentile 0.155%. This gate is distinct from the physics solver's all-pedals-under-1% coasting test. The real run did not exercise unload or kerb rejection; the synthetic tests inject unloaded and unsupported wheels.

The wet solver stratifies launches within each substep and across the tread. At every candidate XY it queries the same `depth_mm` field as road shading. The GPU interpolates hub motion, rechecks surface height and load, and samples the ejection using [per-candidate Warp random states](https://nvidia.github.io/warp/v1.19/language_reference/_generated/warp.rand_init.html). Width in metres times longitudinal speed in m/s times depth in mm gives the swept litres per second. The authored default is 36 representative parcels per litre, limited to 16 candidates per wheel per physics tick. Unloaded, dry, detached and near-stationary contacts do not emit.

Each accepted particle is integrated once at 240 Hz in world space, including hub velocity, independent of camera timing. The appearance model uses diameters of 1.15-3.00 mm for the low fan and 0.22-0.55 mm for mist, gravity of 9.81 m/s², and quadratic drag with coefficient 0.00045 divided by physical diameter in metres. A swept mesh segment retires the parcel at road impact, otherwise the lifetime limit is 0.59 s. The 0.65 s nominal pre-roll fills the opening view. Launch spread, lifetime, parcel display size and optical response are authored choices, not measured rainfall or CFD.

## Film conversion

Use the CPU-only `usd` profile, read the original sparse cache, and write to a new directory. The production launcher `thin_job.py` does this on scratch, copies both closed files into `jobs/warpthin01/fx/`, and checks their contents before reopening the volume copy.

```sh
FX=/work/jobs/warprace01/fx
"$USD" setup/warpfx/film_qa.py
"$USD" setup/warpfx/film.py "$FX/droplets.npz" --out /tmp/grain/spray.usdc \
  --grain --grains 4 --filaments 2 --mist-scale 1 --fan-scale 1 --grain-opacity .70
```

`--grain` uses two fan glints and four mist glints per **sampled trajectory** with these flags. These are double-sided triangles lit by the scene, not extra physical emissions, volumetric fluid, or a screen overlay. Their orientation and spread follow each packet, never the camera. The code enforces maximum edges of 39 mm (fan) and 31 mm (mist). Scalar Preview Surface opacities are .62 and .70 respectively, with no emission or texture inputs. Most of the light passes through the space between triangles. The default prim is `/World`; use an explicit reference to `/World/Spray` from that same path in the wet root. Only `spray.usdc` is required to render it. Keep `spray.film.json` as evidence and leave the original cache's `spray.json` intact.

The previous soft mode (no `--grain`) remains only for reproduction. It requires its sibling `spray.mist.png`. In OVRTX, overlapping rectangles appeared dark and solid in the wet pilots, notably at frames 333 and 844. The old layer passed structural checks, so a successful USD reopen alone does not establish image quality. Review the new opening and frames 333, 526, 640 and 844 under the actual lights, with the shutter enabled. Check for opaque plumes, bright diamonds or flickering before selecting the final look. Use `--mist-scale` to vary the glint size within bounds without reintegrating. The legacy `--mist-peak` does not affect grains.

## Interchange and review

- `contacts.json` reports device, thresholds, per-wheel metrics and persistent intervals. `contacts.npz` contains per-tick normal, support, face, surface, gap, load, speed and slip. Ray surface codes are 0 road, 1 kerb, 2 apron, 255 miss.
- `spray.json` records the seed, actual device, accepted and rejected counts, physical sizes, collisions and opening coverage. `droplets.npz` stores `frame` and `t` plus a sparse table: slice `offsets[i]:offsets[i+1]` for world `points`, `velocities`, visible diameter `widths`, `age`, unique physical `ids` and `kind` (0 fan, 1 mist). Match IDs to `emission_ids` for launch position, velocity, depth, physical diameter, lifetime and emitter index. Emitter order follows the cache's car order, then FL, FR, RL, RR.
- `mesh.json` describes only the connection-test layer from `mesh.py`. It uses large, conspicuous parcels for diagnostics. Use `--points` for an alternate native USD Points layer with IDs, widths and velocities. Both mesh exporters collapse every slot before and after a life to prevent streaks between recycled IDs.
