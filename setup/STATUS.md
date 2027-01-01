# Bahrain | NVIDIA toolchain

This is the standalone, headless path. The original C++ geometry and race clock are inputs. No legacy ray-generation kernel runs in the new renderer.

## Isolated environments

Use Ubuntu 24.04 x86-64, Python 3.12, FFmpeg, uv, a C++17 compiler, and a CUDA development toolkit for the cuBLAS check. Read the [NVIDIA software license](https://www.nvidia.com/en-us/agreements/enterprise-software/nvidia-software-license-agreement/) and [applicable product terms](https://www.nvidia.com/en-us/agreements/enterprise-software/product-specific-terms-for-ai-products/) before use. Install only after authorization. The [OVPhysX install guide](https://nvidia-omniverse.github.io/PhysX/ovphysx/latest/getting_started/install.html), [OVRTX runtime guide](https://nvidia-omniverse.github.io/ovrtx/0.7.0/python_api/getting_started.html) and [Newton installation guide](https://newton-physics.github.io/newton/stable/guide/installation.html) describe the runtime requirements.

```bash
# From the project root, after accepting the applicable licenses:
export BH_NVIDIA_AUTHORIZED=1 BH_ENVS="$PWD/.envs"
export NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED=1
bash setup/install.sh usd sim joint rtx
mkdir -p setup/records
nvcc -std=c++17 -arch=sm_120 setup/camera_math.cu -lcublas -o setup/records/camera_math
setup/records/camera_math
"$BH_ENVS/usd/bin/python" setup/bridge/smoke.py
"$BH_ENVS/sim/bin/python" setup/physx/run.py smoke --out setup/physx/demo.npz
"$BH_ENVS/sim/bin/python" setup/warpfx/smoke.py --device cuda:0 --out setup/records/warp.json
"$BH_ENVS/usd/bin/python" setup/demo.py --cache setup/physx/demo.npz --out setup/records/rig.usdc
"$BH_ENVS/rtx/bin/python" setup/renderer/ovrender.py smoke --out setup/records/pt
```

Do not add the standalone USD package to the renderer process. The four isolated Python environments share files, not native libraries. The CPU vehicle task uses the host-readable wheel channels, separate from the CUDA physics check. The [vehicle interface](https://nvidia-omniverse.github.io/PhysX/ovphysx/latest/read_write/vehicles.html) and the [GPU data interface](https://nvidia-omniverse.github.io/PhysX/ovphysx/latest/simulation_data/gpu_data.html) have distinct readback requirements.

For the full headless test, run `bash setup/check_stack.sh` after installation. The script calls each environment separately and writes a new directory in `checks/`. Set `CUDA_VISIBLE_DEVICES` before launch to select an individual GPU. For the NVIDIA sample scene, use `"$BH_ENVS/rtx/bin/python" setup/renderer/ovrender.py minimal --out checks/minimal`. This additional check needs network access to the [sample scene used by NVIDIA](https://nvidia-omniverse.github.io/ovrtx/0.7.0/examples/python_minimal.html).

## Runtime checks

| Check | Evidence |
| --- | --- |
| Local authoring host | Ubuntu 26.04.1 x86-64, two CPUs, AVX, about 8 GB RAM, Python 3.14.8, GCC 15.2. No local NVIDIA device. Heavy artifacts are stored on the remote volume. |
| Production worker | Ubuntu 24.04.5 x86-64, glibc 2.39, Python 3.12.3, GCC 13.3. NVIDIA RTX PRO 6000 Blackwell Server Edition, 97,887 MiB, driver 620.70.10, compute capability 12.0. Headless Vulkan device enumerated. |
| cuBLAS | PASS. 32 camera transforms with eight homogeneous points each. Maximum absolute difference from double CPU accumulation: 2.996e-7. |
| USD | PASS. Scripted OpenUSD authoring and reopen. Local USD 26.05 and worker USD 25.11 in separate environments. The simple fixture test is not a vehicle dynamics test. |
| Encoder | PASS. H.264 test card, 640 x 360, 50 of 50 pictures decoded at 50 fps. |
| NVIDIA minimal example | PASS. OVStage and OVRTX 0.7 loaded the NVIDIA sample, stepped the camera and read back a non-uniform LdrColor image. This is separate from the path-tracing test. |
| Native denoising | PASS. Two matched on/off comparisons at 8 samples per pixel, four samples per iteration. The standard deviation of horizontal luminance differences divided by the square root of two, in one fixed ground region, fell from 8.463 to 0.224 and from 7.433 to 0.230. The measurements apply to this calibration scene, not a whole race. |
| Motion and encode | PASS. 50 out of 50 frames decoded at native 1920 x 1080, 50 fps, one second. 150 HDR subframes, three per exposure, each sampled at 8 spp. The decoded marker centroid advanced on every frame. The path-tracing validation recorded zero native renderer errors. |
| PhysX vehicle | PASS. The stock vehicle returned four wheel speeds. The separate Z-up four-wheel test exported 1,080 states at 120 Hz with steering, propulsion, load transfer and stopping. Peak speed 19.83 m/s; final speed 0.000018 m/s. The vehicle test deliberately runs on CPU. |
| PhysX sphere | PASS on CPU and CUDA. After disabling automatic host readback for the GPU test, both position and velocity came from cuda:0. Final center height 0.24999997 m for a 0.25 m sphere. |
| Newton | PASS. The [basic joints example](https://github.com/newton-physics/newton/blob/v1.9.0/newton/examples/basic/example_basic_joints.py) ran headlessly with SolverXPBD on cuda:0 for 100 frames with its test assertions enabled. This proves the solver, not a production suspension calibration. |
| PhysX to Newton | PASS. An independent front-right fixture uses Newton forward kinematics on CUDA, driven by 1,080 samples of PhysX compression. The 380 mm arm followed 3.342 mm of travel. Maximum vertical discrepancy 0.000039 mm, lateral deviation 0.529 mm from the hinge arc. The USD layer with the arm, chassis, wheels and spray reopened without unresolved dependencies. This hinge does not load the chassis or replace the production linkage solver. |
| Warp comparison | PASS. 1,024 seeded moving-source particles, 375 ground hits, zero CPU/CUDA impact-tick differences. Maximum position difference 1.91e-6 m. |
| PhysX to Warp to USD | PASS. The cached vehicle drove 12,960 wheel queries, all hitting the test plane. 957 simulated water parcels were exported as separate fan and mist meshes across 450 time samples. Both layers reopened, with 5.039 m of chassis displacement over the inspected 0.4 s interval. |
| Animated USD to OVRTX | PASS. The actual PhysX chassis, four wheels and CUDA spray rendered at frames 100, 101, 102, 110, 119 and 120 at native 1080p, 16 spp per shutter sample. All 18 samples converged across sequential frames and forward time jumps. The coarse spray parcels make individual trajectories visible for diagnostics; they are not the final look. |
| Four workers | PASS. Four distinct RTX PRO 6000 devices, one renderer per card, with 4.328 seconds of common image-loop time. Rendered 53 full-HD frames including three duplicates, 159 converged shutter samples at 16 spp each. All 50 unique frames decoded at 50 fps. No native errors. Join frames 97, 110 and 122 differed by 0.0533, 0.0605 and 0.0536 mean absolute 8-bit channel units; these are not bit-identical renders. This is frame distribution, not one render process with pooled VRAM. |
| Geometry transfer | PASS. The C++ bridge retained UV and normal seams, material bindings, two analytic lights, native and point instancing and relative texture paths in a reopened binary stage. |
| Kit desktop | Not verified. The [USD Composer template](https://docs.omniverse.nvidia.com/composer/latest/how-to-build.html) is not needed for the standalone path. No GUI playback result is inferred from the headless checks. |

## Denoiser data

The managed host provides GPU libraries, but the base image omitted the separate OptiX data file. For the tested 620.70.10 host, `setup/remote.py` adds a private image layer via `setup/optix_weights.sh`. It verifies the SHA-256 of the exact [NVIDIA Ubuntu package](https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64/Packages), unpacks it in a temporary directory, and copies only the data file to the container. It does not install a driver, modify host libraries, or redistribute the weights in this project.

The worker checks the driver version at launch. A different driver requires a matching package, not a renamed or substituted binary. The validation compares two exposures with native denoising on and off, then checks the encoded motion sequence. A successful renderer import alone does not pass this check.

## Reproducing the motion test

The original sparse-frame run rebased the sensor clock on every forward jump and failed to accumulate the second camera time. The corrected path only rebases on initialization or a rewind, explicitly clears image history for a forward jump and requests all 16 samples in one iteration. Adjacent and non-adjacent frames were both rechecked. The renderer rejects unconverged output and denoising errors.

```bash
"$BH_ENVS/rtx/bin/python" setup/renderer/ovrender.py render \
  --stage setup/records/spraydemo01/rig.usdc --out checks/rig \
  --frames 100,101,102,110,119,120 --width 1920 --height 1080 --fps 50 \
  --spp 16 --spi 16 --subframes 3 --shutter .0095 --denoise
```

## Production asset preflight

These results are from a separate full-scene preflight. The [recorded checks](records/race-checks/) are small enough to include without distributing the large production scene in this kit.

- The four full-resolution car models reopened together in a common stage with both tire variants. The dry configuration contains 22,814,670 triangles across the four cars. The 51-pose control exercise checked 4,896 rod samples as well as steering, hub and caliper motion, cockpit controls and the rear flap. These are geometric rig checks, not a dynamic suspension solution.
- The Sakhir stage reopened with 41,989,707 stored triangles, 134,451 placements and 1,819 analytic lights. The 258 weather materials switched from dry to wet and back. Counts describe stored geometry and scene instances, not a photorealism assessment.
- The first four-car PhysX trial failed the tracking and wheel-speed checks. After adding a load-sensitive rear torque split and revising the grip and downforce estimates, the second trial passed. It used 2,719 ticks per car at 120 Hz. Maximum planar error relative to the reconstructed targets was 18.78 mm, not a measurement against real-world telemetry. Maximum crossing-time discrepancy to those targets was 0.110 frame. A 240 Hz braking check differed by at most 3.28 mm in the front reference point.
- Warp CUDA recorded 130,512 road hits for 43,504 loaded wheel samples, three probes per wheel and time. All hits were on asphalt. No persistent gap, penetration or unexplained slip flags were recorded. This is not evidence of curb crossing.

## Scope

These checks validate the standalone tools on controlled scenes. The calibration cube, simple chassis and flat road are not final race assets. These checks do not certify final-scene performance, visual accuracy against the broadcast, a dynamic wet-tire model or the finished film. No driver, licensed model weights, broadcast pixels or broadcast audio are embedded in the test kit.
