# Water in the Bahrain two-view cut

The wet pass changes the surface and the water in front of the camera. It deliberately keeps the reconstructed dry driving lines, poses, wheel motion, camera and exposure schedule. The cars do not react to a newly solved wet grip curve. This is a weather experiment, not a wet-race prediction or a measurement of the real event.

## The edit and its two clocks

| Clip frames, inclusive | Source | What reaches the final image |
| --- | --- | --- |
| 0 to 55 | Side 800 to 855 | Dry only |
| 56 to 106 | Side 856 to 906 | Matching dry and wet exposures split at a moving column |
| 107 to 159 | Side 907 to 959 | Wet only |
| 160 to 319 | Onboard 1114 to 1273 | Full wet image, including the camera cover |

The [timeline](../production/water/records/timeline.csv) records every split column, source frame, exposure and dry reference hash. The 107 dry plates and 264 wet exposures overlap for 51 frames. The cut is at exactly 3.200 s. The onboard camera replays earlier action, so the race clock goes from 15.94 s back to 2.40 s at the cut. Do not differentiate motion across this edit.

The trackside camera traces a 1920 x 1080 gate. The onboard camera traces a 2688 x 1512 overscan at the same pixel density, then resolves the calibrated lens into 1920 x 1080. Each exposure uses eight shutter positions, 32 samples per position, native denoising and an HDR colour buffer. The side shutter spans 8 ms and allows eight bounces. The onboard shutter spans 9.5 ms and allows three. There is no frame interpolation or resolution upscaling.

## Where the water comes from

| Step | Computation | Input or limitation |
| --- | --- | --- |
| Contact | [Warp contact rays](../replay/r01/water_tracks/kernels.py) intersect the reconstructed road. | The first four cars use reconstructed motion. Ten background cars use prescribed paths and proxy wheel inputs. |
| Film, 120 Hz | [Footprint, squeeze and deposit](../replay/r01/water_tracks/solve.py) update a road-fixed depth field. A swept volume is divided between a ridge and airborne water. | The starting depth, squeeze response and refill are model choices. The chart has 31,600 by 1,120 cells spaced 50 by 25 mm. |
| Emission | [Packet allocation](../setup/warpfx/newwake/solve.py) apportions litres by wheel and interval. A [Warp kernel](../setup/warpfx/newwake/wake_kernels.py) supplies the launch state and phase. | The primary and traffic groups use disjoint wheel columns. The two full source populations contain 2,450,000 and 3,000,000 parent packets. |
| Refinement | [Sample allocation](../replay/r02/water_side.py) keeps one coarse fan trajectory and allocates four equal-volume lanes per mist parent. | The three fine lanes have base diameter ratios 0.37, 0.205 and 0.115, seeded variations and a 33 micrometre floor. The lane weights add back to the parent weight. |
| Flight, 240 Hz | [Warp advection](../replay/r02/sideflow.py) integrates gravity, quadratic drag relative to moving air and position. Each segment tests the 53,544-triangle road and stops on first impact or expiry. | Upwash, crossflow, vortex shape and eddy seeds prescribe the carrier air. This is neither a CFD pressure solve nor a droplet collision or coalescence model. |
| Rain | [Side shower](../replay/r02/lit_kernels.py) and [onboard storm](../replay/r02/full_cache.py) evaluate a seeded world-space rain field on CUDA with wind, terminal velocity, vertical wrap and frustum selection. | Drops have model diameters from 0.62 to 3.26 mm. These seeds do not draw litres from the tyre ledger or refill it. |
| Cover | A [near-camera probe](../replay/r02/lens_flux.py) computes a weighted incoming spray signal. [Seeded contact paths](../replay/r02/cover_motion.py) set bead and trail motion at each shutter time. | The probe drives replenishment, not a one-to-one impact location. Cover motion is procedural, not a CUDA surface-fluid solve. |

The full input ledger contains 2,719 timestamps from -4.00 to 18.65 s and 2,718 intervals for 56 wheels. Its cumulative swept volume is 2,293.492 L: 653.626 L moved into ridges and 1,639.866 L allocated to spray, rounded independently. These are simulated flows across the full input including pre-roll. They are not the instantaneous volume in a shot, the amount of rain that fell, or a measurement at Sakhir.

## Counting without multiplying the result

The final cut has 1,704,504 distinct tyre-water parents and 5,213,274 distinct sampled trajectories present at one or more wet frame centres. A parent can have several lanes, and not every lane necessarily survives to a sampled centre. There are also 1,517,676 distinct atmospheric rain seeds. Repeated ID observations are not new emissions.

| Measure | Side | Onboard |
| --- | ---: | ---: |
| Wet frame centres | 104 | 160 |
| Active parent IDs, union | 368,132 | 1,336,372 |
| Spray trajectory IDs, union | 1,026,091 | 4,187,183 |
| Rain seed IDs, union | 333,498 | 1,184,178 |
| Peak simultaneous spray trajectories | 207,512 | 648,854 |
| Peak simultaneous spray plus rain entries | 263,720 | 737,597 |
| Frame of combined peak, zero-based | 102 | 201 |

At frame 201, 4.02 s into the movie, the cache holds 40,775 fan lanes, 607,963 mist lanes and 88,859 rain entries. These counts are taken before occlusion, screen clipping, the divider and renderer sampling. A weighted trajectory is not a physical drop. For a concrete example, the side pilot at source frame 947 uses additional small refractive surfaces to represent part of the same scattering budget. They add no new simulated mass.

The [extractor](../production/water/extract.py) checks each selected NPZ hash, the IDs, position and velocity digests for both source groups, phase, sample weight and lifetime. It packs a membership index with additions and removals per frame. The [offline verifier](../production/water/verify.py) reconstructs those sets. The [summary](../production/water/records/summary.json) separates selected-view counts from larger solver batches. Impact totals in those batches include pre-roll and adjacent frames. They are not clip-only impacts.

The [host cross-check](../production/water/records/host-check.json) re-integrated 67,584 sample observations using the same Warp trajectory kernel on CPU. There were no missing observations. The largest Euclidean position difference against the CUDA cache was 0.492 mm, rounded up to the nearest 0.001 mm. This tests execution consistency, not the validity of the assumed air field.

## Where rendering happens

1. [Weather composition](../replay/r02/full_base.py) applies the wet road and tyre variants to the dry stages. It checks the car and camera transforms, 16 wheel assemblies, cockpit, animated gloves, crowd and surface sources. It removes the older spray representations before the new layer is composed.
2. [OpenUSD authoring](../replay/r02/native_stage.py) uses the cached centre position and velocity at each of the eight shutter offsets. It evaluates lifetime support there. The fan gets 12 spatial support points per lane. Mist and fine liquid detail use [non-emitting 3D Gaussian fields](../replay/r02/water_volume.py). These are representations of unresolved water, not additional physical particles.
3. [Side interfaces](../replay/r02/parcel_skin.py) transfer optical area from the fine field into closed, velocity-oriented water surfaces with MDL reflection and transmission. [Cover optics](../replay/r02/cover_optics.py) author the onboard beads under the camera with water IOR 1.333. The projection continues on a tangent outside the calibrated gate to prevent folded normals on long departing trails. Reauthoring the reference at frame 1115 produced the same binary USD layer. Both script hashes are retained in the [edit record](../production/water/records/edit.json).
4. [OVRTX](../setup/renderer/ovrender.py) path traces the combined stage, including the airborne water and cover geometry. [The worker](../replay/r02/full_trace.py) requests linear HDR and world positions, checks convergence and records primary cover hits. The main water pass uses neither an image-space spray layer nor lamp-facing bright caps.
5. Outside the main trace, [ground response](../replay/r02/ground_response.py) compares world hits with the deck and uses a matched dry HDR guide for the wet reflection response. Pixels with no road support retain the original radiance at this step. The original exterior [atmosphere](../setup/renderer/source_air.py), [lamp AOV resolve](../replay/r01/lamp_resolve.py) and [C++ camera](../replay/r01/native_camera.cpp) remain separate. [The editor](../replay/r02/short_edit.py) compiles the wipe without the older glass overlay, adds the existing audio and encodes AVC and AAC. No glass effect is drawn over the onboard frame in the editor.

Earlier lighting and scatter experiments remain as source dependencies. The selected parameters do not enable reflection caps, the old airborne image compositor, or the older C++ RGB glass pass. The presence of those functions does not mean they were used in this edit.

## Running the workers

For a code and data check, start in the repository root:

```sh
bash build.sh ovrtx-water plan
bash build.sh ovrtx-water check
python3 -B production/verify.py
```

For the data ZIP, use Python 3.11 or newer and NumPy. Only the optional trajectory replay needs Warp and the road triangle file. The CUDA option requires the original RTX PRO 6000 profile. It fails rather than switching to CPU. CPU and CUDA evaluation need not be bit identical.

```sh
DATA=/path/to/Bahrain-2018-Water-Simulation.zip
python3 -B production/water/verify.py "$DATA"
python3 -B production/water/reintegrate.py "$DATA"
python3 -B production/water/reintegrate.py "$DATA" --device cpu
python3 -B production/water/reintegrate.py "$DATA" --device cuda:0
```

### Asset and runtime contract

The [runtime and original motion guide](nvidia-pipeline.md) describes the pinned SDKs, licence prerequisites, scene construction and earlier dry audit. The public tree does not ship proprietary SDKs, credentials, production textures, multi-gigabyte USD layers, uncompressed HDR or reference footage. The separate ZIP can replay sampled water trajectories without those film assets. It cannot reconstruct the entire scene on its own.

For a production run, mount the repository at `/src`, separate Python environments at `/env/usd`, `/env/sim` and `/env/rtx`, and a writable prepared volume at `/work`. Bind `production/records/frame-index.csv` to `/src/frame-index.csv` for the original lamp-worker mapping. Use the pins in `setup` and add SciPy 1.15.3 to the RTX environment. Keep the USD authoring and renderer runtimes in separate processes. A compiler, FFmpeg, ffprobe, the denoiser data and a writable scratch directory are required.

The job root is `/work/jobs`. The input set includes the fitted vehicle and suspension caches, the [displacement job](../replay/r01/water_tracks/README.md) named `filmwake02`, the exterior master and terrain layers, the onboard stage, edit and camera clocks, the cast and glove layers, and matching lamp exposures. Keep the original layer-relative paths. The wet guide is the later dry master `bhqdryfinish02`, not the earlier dry audit's frame table. Its [15 section ranges](../production/water/records/dry-sections.json) and [selected dry hashes](../production/water/records/timeline.csv) identify the exact inputs. The updated dry scene sources are in [replay/r03](../replay/r03). The asset-specific checks reject a mismatched master rather than treating it as the reference.

### Execution order

Use `bash build.sh ovrtx-water run JOB` for one named step from the plan. Each step creates its own directory and refuses to overwrite it. Restore verified prerequisites or build them in dependency order. Never mark a missing receipt complete.

1. Build the primary and traffic launches, then the two wet surface stages. The cast, hands, scene, cockpit detail and lighting jobs describe the matching dry base. If those jobs are already present, retain them.
2. Compose the live and ride weather stages, both ground decks and the three listed motion caches. The third cache supplies the tail used for normalising the cover signal. It does not request extra camera renders.
3. Run the lens probe, cover motion, reference USD layers, reference traces and dry plates. Run `bhxclipgate` to check all 2,112 wet shutter positions against the dry clock and the cached water files.
4. Run each of the 18 disjoint `bhx-side-*` and `bhx-onboard-*` jobs. Run `bhxduo` after all 18 have completed. An optional [detached queue](../replay/r02/two_views.py) can run the same sections on a configured account instead. It requires an authorized image in `BH_RUN_IMAGE`, the matching `BH_VOLUME`, and locally collected pilot, plate and clock receipts. Do not run both paths for the same sections.
5. Use `bash build.sh ovrtx-water collect JOB` for the two pilot jobs and the finished edit on a mounted host. Run `python3 -B replay/r02/short_verify.py out/native-tests/bhxduo` to decode and check the film. To rebuild the numerical archive from a volume, use `python3 -B production/water/extract.py --jobs /work/jobs --out /path/to/empty-folder`.

The [source lock](../production/water/records/source-lock.json) distinguishes captured, final working and published file hashes. The public loader reads recorded side-motion controls instead of requiring a retired test job. The batch wrapper can check just the selected clocks. The public atmosphere guard follows the comment-normalized header already in this repository. These packaging differences do not change the solver coefficients, camera, renderer settings or water materials.
