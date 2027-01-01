# Bahrain 2018 | OVRTX rain and tyre spray

The first 3.2 seconds show a dry-to-wet slider across a side pan. The next 3.2 seconds put the camera behind the spray with the halo, tyres and steering wheel in view. The 320-frame edit runs at 1920 x 1080 and 50 fps. This is a hypothetical weather change on reconstructed driving lines, not a claim that it rained during the pass.

OVRTX path traces the wet materials, tyre fans, mist, falling rain and the refractive water on the onboard camera. Warp runs the water simulation on CUDA. The image pipeline is mostly native, not exclusively OVRTX: it also uses a separate lamp exposure, an exterior atmosphere calculation, a pavement-only response, the original C++ sensor, a slider and an encoder. [Rendering boundaries and physical assumptions](docs/native-water.md) describe exactly where each operation runs.

## Start here

The first two commands need Python 3.11 or newer, but no SDK, GPU or cloud account. They print the two-view job plan and check the recorded frame clocks, simulation counts, render settings and source hashes. Neither command starts a worker.

```sh
bash build.sh ovrtx-water plan
bash build.sh ovrtx-water check
```

| Wet frame centres | Distinct tyre-spray trajectories | Distinct falling-rain seeds | Peak combined entries at one centre |
| --- | ---: | ---: | ---: |
| Side pan, 104 | 1,026,091 | 333,498 | 263,720 |
| Onboard, 160 | 4,187,183 | 1,184,178 | 737,597 |
| Both views, 264 | 5,213,274 | 1,517,676 | 737,597 |

The trajectories are weighted samples of 1,704,504 parent packets active in this cut. A packet can represent many physical drops. Rain uses a different, prescribed field. Counts are for the input caches, before occlusion, the slider mask and optical sampling. [Frame table](production/water/records/frames.csv) and [wheel contributions](production/water/records/active-by-wheel.csv) contain the measurements.

With the separate water data ZIP and NumPy, verify every active ID or replay a sample of the launch conditions. The last command uses Warp 1.19.0 on the CPU to compare against the archived CUDA states.

```sh
python3 -B production/water/verify.py Bahrain-2018-Water-Simulation.zip
python3 -B production/water/reintegrate.py Bahrain-2018-Water-Simulation.zip --device cpu
```

The [job runner](production/water/run.py) reads the [film ledger](replay/r01/water_tracks/solve.py) and runs [spray transport](replay/r02/sideflow.py), [OpenUSD water authoring](replay/r02/native_stage.py), [lens surfaces](replay/r02/cover_optics.py), [OVRTX tracing](replay/r02/full_trace.py) and the [two-view editor](replay/r02/short_edit.py). The [run guide](docs/native-water.md#running-the-workers) lists the external inputs. A fresh checkout contains source, small records and controls, not the multi-gigabyte production volume.

## Dry reconstruction

The dry film reconstructs the lap-five pass into Turn 1 at Sakhir. It uses OVPhysX for four cars, Newton for the suspension, Warp for tyre-contact checks and smoke visibility, and OVStage with OVRTX for rendering. The 30-second dry film and its original audit are separate from the 6.4-second comparison.

The driving lines are fitted to footage and timing. A feedback controller supplies steering, drive and braking commands. It does not overwrite the four cars' poses each frame. The model is a reconstruction of a known manoeuvre, not continuous race telemetry or a prediction of the result.

The [trackside terrain revision](docs/nvidia-pipeline.md#trackside-terrain-revision) covers the two shots from 14.40 seconds through the last exterior frame at 21.20 seconds. The vehicle fit and onboard replay are unchanged. The section plan and audit distinguish the replacements from the original camera images.

From the repository root, run the offline audit with Python 3.11 or newer. It needs no account, GPU, network access or third-party Python packages.

```sh
python3 -B production/verify.py
```

The audit checks the locked source files, solver reports, edit, 22 section boundaries and 1,500 frame records. It does not re-render anything. To verify the optional movie or full solver caches, see the [build and verification guide](docs/nvidia-pipeline.md).

## Follow one frame

| Step | Implementation | Output |
| --- | --- | --- |
| Fit motion targets and camera clocks | [Target exporter](setup/targets/export.cpp), [preparation](setup/targets/prepare.py) | Time-stamped front-axle targets, road mesh and calibrated camera tracks |
| Drive the four cars | [OVPhysX controller](setup/physx/race.py), [vehicle scene](setup/physx/scene.py) | Body motion, steering, contact, wheel speed, load and suspension travel at 120 Hz |
| Solve the moving suspension | [Newton XPBD solver](setup/newton_link/solver.py), [cache writer](setup/newton_link/solve_cache.py) | Uprights, rods and rocker motion at 16 corners |
| Check the tyres | [Warp contact tests](setup/warpfx/contact.py), [CUDA kernels](setup/warpfx/kernels.py) | Independent road support and free-rolling slip checks |
| Build and animate OpenUSD | [Car rigs](cars/rig.py), [circuit](replay/r01/track/author.py), [composition](replay/r01/compose.py) | Editable components with animated transforms |
| Calculate effects | [Spark motion](apex/bh_sparks.cpp), [burst inputs](replay/r01/incidents/contact_fit.py), [Warp smoke depth](replay/r01/incidents/cloud_trace.py) | Emissive particle geometry and per-pixel optical depth |
| Render the exposure | [OVRTX](setup/renderer/ovrender.py), [lamp visibility](setup/renderer/lamp_render.py) | Path-traced linear HDR at eight shutter positions |
| Finish the shot | [Lamp resolve](replay/r01/lamp_resolve.py), [camera](replay/r01/native_camera.cpp), [assembly](replay/r01/master_finish.py) | Lens response, colour, video, stereo mix and frame checks |

## What the simulation does and does not determine

The four cars have distinct visual designs and share estimated mechanical dimensions. Background traffic follows authored paths. The controller is fitted to the pass; the contact checks do not establish the real cars' setups. [Car inputs and limitations](cars/SOURCES.md) and [measurement notes](replay/r01/EVIDENCE.md) explain the differences.

Spark emission is timed to the footage. The C++ particle model calculates drag, gravity, bounces, fragmentation and cooling after emission. It does not detect the initial floor strike. Warp integrates light attenuation through prescribed tyre-smoke puffs, not a fluid velocity field. The separate [water displacement](replay/r01/water_tracks/README.md) and [spray](setup/warpfx/README.md) experiments are not in the dry film.

## Repository contents

The branch includes the project source, dependency pins, procedural geometry, car manifest, camera tables, numerical fixtures, rendering scripts and [production checks](production/records/verification.json). The generated full-size USD layers, full race caches, raw HDR frames, reference footage, finished movie, cloud credentials and proprietary runtime binaries are not in Git. Generating a fresh production scene requires the asset and simulation steps in the guide.

The [standalone toolchain report](setup/STATUS.md) records setup tests. The [earlier rendering path](docs/previous-renderer.md) is retained separately because its geometry, clock, optics and audio code are still inputs. Running the root `build.sh all` is not an OVRTX render.
