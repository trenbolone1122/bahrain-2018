# Building and checking the NVIDIA pipeline

Run commands from the repository root. Use separate Python environments: the OpenUSD authoring process, OVPhysX, Newton and the OVRTX runtime have different native dependencies. They exchange timestamped arrays and USD layers, not Python objects. The desktop Kit viewport is not required and was not verified.

## Runtime

The production host used Linux x86-64, Python 3.12, an RTX PRO 6000 Blackwell GPU and driver 620.70.10. The local checks also run on CPU with a separate OpenUSD build. Install the SDKs only after reviewing the [NVIDIA license](https://www.nvidia.com/en-us/agreements/enterprise-software/nvidia-software-license-agreement/) and applicable terms. The supplied checks expect uv, a C++17 compiler, FFmpeg, ffprobe, Vulkan utilities and a CUDA development toolkit for the cuBLAS probe.

| Process | Pinned components | Device |
| --- | --- | --- |
| [USD](../setup/usd.txt) | usd-core 25.11 | CPU |
| [Simulation](../setup/sim.txt) | OVPhysX 0.8.1.45833638316, OVStage 0.4.0.1794520352, Warp 1.19.0 | CPU vehicles; CUDA for separate kernels |
| [Joints](../setup/joint.txt) | Newton 1.9.0, Warp 1.19.0 | CUDA |
| [Renderer](../setup/rtx.txt) | OVRTX 0.7.0.1794596436 and OVStage 0.4.0.1794520352 | NVIDIA RTX |

```sh
export BH_ENVS="$PWD/.envs" BH_PYTHON=python3.12
export NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED=1
# Set only after the applicable terms have been accepted.
export BH_NVIDIA_AUTHORIZED=1
bash setup/install.sh usd sim joint rtx
U="$BH_ENVS/usd/bin/python"
S="$BH_ENVS/sim/bin/python"
N="$BH_ENVS/joint/bin/python"
R="$BH_ENVS/rtx/bin/python"
"$U" -B setup/renderer/test_ovrender.py
"$U" -B setup/bridge/smoke.py
"$U" -B setup/newton_link/test_local.py
"$U" -B replay/r01/test_compose.py
```

These are CPU tests of the file formats, timing, rendering interface and rig. They are not evidence of a live GPU. For a full hardware check run `bash setup/check_stack.sh` on the configured host. It probes actual CUDA, Vulkan, the solver and renderer. Native denoising requires matching driver data. Do not install or replace a host driver with this repository.

## Rebuild the motion

Use a new writable output directory. The commands here reproduce the solver configuration, not a promise of binary-identical results across hardware or SDK releases.

```sh
mkdir -p build/physics
bash setup/targets/build.sh --out build/physics/targets
"$S" -B setup/physx/run.py race --device cpu --hz 120 \
  --manifest cars/manifest.json --targets build/physics/targets/chassis.csv \
  --road build/physics/targets/road.npz --drive lsd --grip 2.60 \
  --downforce .00355 --drag .0008 --out build/physics/race.npz
"$N" -B setup/newton_link/solve_cache.py --device cuda:0 \
  --physx build/physics/race.npz --manifest cars/manifest.json \
  --out build/physics/race_links.npz --report build/physics/newton_race.json
"$S" -B setup/warpfx/spray.py build/physics/race.npz --device cuda:0 \
  --road build/physics/targets/road.npz --dry-only --strict --out build/physics/contacts
"$U" -B setup/targets/validate.py --cache build/physics/race.npz
```

The controller starts before the first picture. OVPhysX integrates the four dynamic bodies and their wheels. A separate 240 Hz braking run checks the 120 Hz solution. Newton consumes steering and compression without adding a second spring force. The rig uses its resulting upright and rod poses; it does not apply wheel steering twice. Warp sends three rays per tyre per sample and compares rolling velocity with road speed.

## Scene construction and rendering

1. Run `bash build.sh assets` to rebuild the source maps. The [road builder](../apex/surfaces/README.md) documents its external input. Follow [cars/README.md](../cars/README.md) for the per-car mesh and rig build, and [the track guide](../replay/r01/track/README.md) for the circuit. The C++ bridge exports geometry, not legacy rendered images.
2. Place the two caches, the car assets and the track layers at the paths in `replay/r01/compose.py:Paths`. Run `"$U" -B replay/r01/compose.py --dry-only`, then repeat it with `--verify-only`. This checks camera timing, body offsets, upright transforms, attachment points and wheel spin.
3. Use [the task dispatcher](../setup/jobs.py) with the recorded [stage options](../production/settings/jobs.json). The motion stage, display and traffic precede the exterior material pass. The cockpit uses a separate camera parented to car 44. The master-stage builder checks both cache hashes before composing the final exterior. The hash records refer to a particular production run and must be regenerated if the inputs change.
4. For a single supplied USD shot use the direct render command below. For the production split, use the task names `full-light` and `lamp-camera` with their respective options. The main scene supplies reflected and indirect light. The lamp exposure uses matching shutter times, black holdouts, zero secondary bounces and no denoising. It adds only visible emitter radiance before the lens response.
5. The [section encoder](../replay/r01/race_chunks.py) combines linear light and applies the original camera response. [sections.json](../production/settings/sections.json) lists the actual 22 half-open output intervals and their workers, including replacements. The master checks frame provenance, joins video packets, edits the original stereo mix, verifies every timestamp and decodes the finished film. The reference video is not an input to this encoder.

```sh
# Supply a composed stage with this camera and its own frame clock.
"$R" -B setup/renderer/ovrender.py render --stage "$SHOT_USD" \
  --camera /World/ShotCam --timeline setup/targets/cameras.csv \
  --frames 392 --width 1920 --height 1080 --fps 50 --subframes 8 \
  --spp 32 --spi 16 --bounces 8 --denoise --linear --format png --out build/shot392
```

The standalone exposure is not the combined master. The full production pass also requires the materials, smoke depth, lamp layers, original sensor and per-shot settings. The main camera used 1920 x 1080 with eight bounces; the onboard used 2688 x 1512 overscan with three bounces before resolving the lens to 1920 x 1080. Both used 32 samples at each of eight shutter positions.

## Worker layout

The optional Modal entry points require an authorized account, a compatible Linux image in `BH_RUN_IMAGE`, and an isolated volume named `bahrain-ovrtx-work`. The image must provide Python 3.12 at `/usr/bin/python3.12`, uv, a compiler, FFmpeg, graphics libraries and the required CUDA tools. Launchers are not run by the offline tests. Remote work can incur charges.

Source mounts under `/src`, outputs under `/work/jobs/<run>`, generated assets under `/work/model` and scene layers under `/work/replay`. Job directories are write-once. A submitted call is collected via `setup/receive.py`; do not resubmit a job to check its status. The dispatcher expects previous stages' files, logs and receipts. An empty volume cannot start with the final assembly task.

Use `BH_LOCK01=1` to select [locked source inputs](../setup/locked_sources.json). The shader and ripple header differ from the captured files only in comments. Their source guards use the public files' hashes. The earlier spark table is kept separately for the locked pass. `BH_SENSOR=1` mounts the lens code, `BH_MASTER_SOUND=1` mounts the reconstructed audio, and the optional exterior helmet loader reads `build/helmets/<number>.bin` generated by `replay/r01/helmet_paint.cpp`. No host-specific source checkout is required.

## Trackside terrain revision

This is a two-shot replacement in the dry cut. The old master layer remains read-only. Intervals below are half-open and use the output frame clock at 50 fps.

| Frames | Treatment |
| --- | --- |
| 0 to 719 | Preserve the original camera exposures and encoded sections. |
| 720 to 959 | Restore the [Turn 1 kerb geometry](../replay/r01/kerb/author.py) and [green runoff](../replay/r01/crest/verge.py). The shoulder includes a widened red and white kerb, a separate green apron, and support faces where the old edge moved. The mat and natural grass use different 4096 by 4096 material maps. |
| 960 to 1060 | Restore the [climb profile](../replay/r01/track/climb.py). The [dry surface builder](../replay/r01/crest/dry_review.py) adds worn lines, road seams, rubber and dark crossing marks, with separate stone colour and relief maps beyond both edges. The gravel bed is a static shaded surface, not a loose-particle dynamics simulation. |
| 1061 to 1499 | Preserve the original onboard camera exposures and encoded sections. |

Use the existing dry asset volume. The two original scene dependencies are the validated roadwear01 kerb delta and ogstraightvaluesmaster03 master. The comparison also reads masterfinish06's original frame hashes. On a new installation, these named inputs must be built or restored first. The repository alone does not contain the multi-gigabyte stages or the original frames.

1. Run the USD worker tasks `verge-dry-review` and `crest-dry-review` on CPU with new output directories named `ogstraightvaluesmasterverge01` and `ogstraightvaluesmastercrest01`. Each task writes its stronger stage and a terrain report. [Terrain illumination](../replay/r01/crest/terrain_light.py) is optional: `terrain-diffuse` adds a diffuse rectangular source linked to the specified ground geometry only. The fill is an approximation to the broadcast lighting, not a surveyed light. The original floodlight rig and camera exposure are retained.
2. Inspect the two outputs separately at full resolution. The selected stages, arguments and exact frame lists are recorded in [jobs.json](../production/settings/jobs.json). The [plan generator](../setup/terrain_plan.py) prints the shard, section, dependency and master options without starting remote work. Choose the stage suffixes shown in the verification record, for example `python3 -B setup/terrain_plan.py --verge 02 --crest 02`.
3. For each entry in `batches`, submit a `full-light` task under the entry's key, with as many lanes as the length of `ranges`. Use the locked sensor sources. Every camera frame uses eight shutter samples, 32 samples per shutter position, eight path bounces and native denoising. The fifteen disjoint ranges cover exactly 341 frames. The separate primary light contributions are reused only after verifying shutter timestamps.
4. Submit the five replacement ranges in `sections.items` through `race-chunk` after their required frames have been committed. Keep the original section 04 retry, all other unaffected section packets and the same sound mix. Run `master-finish` with the plan's `finish` options. The assembler rejects any changed pre-encode camera hash outside the replacement interval and any unchanged camera hash inside it. It then checks the complete edit, timestamps and decoded video.

The spark onset model is unchanged. Burst locations and times are authored inputs to the trajectory calculation; this terrain revision does not infer skid-block impacts.

## Audit a result

```sh
python3 -B production/verify.py
# Optional checks against the exact production files, supplied separately:
python3 -B production/verify.py --film /path/to/master.mp4
python3 -B production/verify.py --physics /path/to/race.npz --links /path/to/race_links.npz
```

The first command checks internal consistency. The optional commands compare the original SHA-256 digests. A new run with changed parameters should have different digests. No test of the original recording establishes the accuracy of a modified reconstruction.
