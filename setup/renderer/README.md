# Standalone OVRTX adapter

`ovrender.py` owns a single OVRTX renderer attached to one OVStage per invocation. It reads a USD stage without modifying it. No Kit viewport, alternative renderer, network texture, or NVIDIA account is needed for the local probe scene. The separate NVIDIA example does fetch a robot scene from S3.

## Runtime

Use an authorized Linux x86-64 RTX host. The tested runtime is Ubuntu 24.04, Python 3.12.3, NVIDIA RTX PRO 6000 Blackwell Server Edition, driver 620.70.10. This is an empirical result on the worker, not an assertion of certification. [NVIDIA's 0.7 driver matrix](https://nvidia-omniverse.github.io/ovrtx/0.7.0/driver_requirements.html) lists Linux Blackwell data-center drivers 580.95.05 and 595.58.03. [Getting Started in Python](https://nvidia-omniverse.github.io/ovrtx/0.7.0/python_api/getting_started.html) calls for internet access and an unsandboxed validation environment. CUDA visibility alone does not establish Vulkan ray-tracing support.

Obtain permission for the [NVIDIA Software License Agreement](https://www.nvidia.com/en-us/agreements/enterprise-software/nvidia-software-license-agreement/) and [Product Specific Terms for NVIDIA AI Products](https://www.nvidia.com/en-us/agreements/enterprise-software/product-specific-terms-for-ai-products/) before installing or using the software. See [OVRTX on PyPI](https://pypi.org/project/ovrtx/), [its NVIDIA wheel index](https://pypi.nvidia.com/ovrtx/) and [OVStage on PyPI](https://pypi.org/project/ovstage/). The script does not accept terms, install libraries, change drivers or allocate cloud compute.

Run from the project root in an environment separate from the authoring, physics, and solver processes. Do not import another `pxr` build into the OVRTX process. The [loader order](https://nvidia-omniverse.github.io/ovrtx/0.7.0/python_api/getting_started.html) is renderer creation first, then OVStage construction, then attachment.

```sh
nvidia-smi --query-gpu=index,name,driver_version,memory.total,compute_cap --format=csv
vulkaninfo --summary
vulkaninfo 2>/dev/null | grep -E 'VK_KHR_(ray_tracing_pipeline|acceleration_structure|deferred_host_operations|buffer_device_address)'
python3.12 -m venv .venv-rtx
.venv-rtx/bin/python -m pip install -r setup/renderer/requirements.txt
export NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED=1
R=.venv-rtx/bin/python
```

The Linux worker also uses `setup/rtx.txt` plus `setup/roots.txt` with the same runtime pins. Keep the driver and Vulkan ICD supplied by the GPU provider. Cold initialization may compile shaders for several minutes. An optional `--cache /absolute/writable/directory` chooses the [OVRTX cache](https://nvidia-omniverse.github.io/ovrtx/0.7.0/core/renderer_configuration.html).

## Independent setup checks

Run these in separate Python processes. The first follows [NVIDIA's Python minimal example](https://nvidia-omniverse.github.io/ovrtx/0.7.0/examples/python_minimal.html), using its scene, RenderProduct, 1/60 s step, and LdrColor CPU map. Its default rendering mode is not evidence of offline Path Tracing.

```sh
"$R" -u setup/renderer/ovrender.py minimal --out setup/renderer/evidence/minimal
"$R" -u setup/renderer/ovrender.py smoke --out setup/renderer/evidence/checks --spp 8 --spi 4
```

The second invocation creates an editable local stage, checker texture and product layer. It evaluates the fixed camera at timecodes 0 and 25 (0 and 0.5 s). It records CPU readback, red/cyan pixel counts, positive horizontal movement, renderer mode availability and the final frame's `converged` flag. Compare the images, not just the exit code. The mode is restricted to [Path Tracing](https://nvidia-omniverse.github.io/ovrtx/0.7.0/sensors/cameras/render_modes/path_tracing.html); [the API reference](https://nvidia-omniverse.github.io/ovrtx/0.7.0/python_api/index.html) specifies that only this mode can report convergence. Progression is not a substitute for the requested samples-per-pixel limit.

The first run's evidence is in `setup/records/rtxsmoke01/`. The native log identifies the active GPU, CUDA-to-Vulkan mapping, and a 78,324 ms pipeline initialization. Both 640 × 360 images converged with the product set to 8 samples per pixel and 4 samples per iteration. The checker centroid moved from x = 201.74 to 431.21 px. Both faces and the shadow are visible; the frames are noisy. This synthetic test checks texture lookup and animated transforms, not vehicle dynamics, wheel motion, spray, or race-stage throughput.

The initial container lacked the matching OptiX denoiser data. Its log says `Failed to update the denoiser. Skipping denoising.` It produced usable **undenoised** Path Tracing images, not a successful OptiX denoiser test. On a host missing the matching data, pass `--no-denoise`. Check the native log after any change; do not infer denoising success from an enabled USD setting. NVIDIA lists the [OptiX data file](https://download.nvidia.com/XFree86/Linux-x86_64/620.70.06/README/installedcomponents.html) and discusses a [container mount](https://forums.developer.nvidia.com/t/pathtraced-renderer-fails-in-omniverse-container/294493). Texture streaming is deliberately disabled for the small local tests; the regular-resource warning does not mean a failed texture load.

The revised image installs the exact 620.70.10 OptiX data from the verified NVIDIA package. The denoiser on/off test and the full resolution encode are documented in [the setup record](../STATUS.md). A failed native denoise operation now fails the task rather than silently accepting noisy frames.

## Animated stage

Give each pass a separate output directory. The following settings illustrate a preview, not a declaration of the film's final resolution or sample count. The user or orchestration layer selects the final settings after a real scene benchmark.

```sh
"$R" -u setup/renderer/ovrender.py render --stage "$STAGE" --out "$OUT" \
  --camera /World/ShotCam --frames 0:8,305:308,491:494,719:722,959:962,1093 \
  --timeline setup/targets/cameras.csv --fps 50 --width 1280 --height 720 \
  --subframes 3 --spp 16 --spi 16 --bounces 3 --ev 0 --denoise
```

- Frame slices are half-open. `--frames 0:1094` means 0 through 1093. Comma-separated frame lists, gaps, reverse visits, and step sizes are supported. Give each concurrent chunk a different log/output folder. Existing numbered image files are refused unless `--overwrite` is explicit.
- USD uses meters, Z up, and output frame numbers as timecodes at the stage rate. A runtime sample at frame `f` uses `f / fps` seconds, not the source race timestamp. The camera CSV provides only `frame`, `shot`, and full `shutter` seconds. `--shutter` overrides the CSV; without either, the default is half a frame. Set `--subframes 1` for a sharp sample.
- For each shutter instant the adapter updates [USD time in seconds](https://nvidia-omniverse.github.io/ovrtx/0.7.0/scene/loading_usd.html), waits for population, publishes a new ordinal, then steps the renderer. The [simulation clock is separate](https://nvidia-omniverse.github.io/ovrtx/0.7.0/core/ovstage_integration.html). The adapter offsets that nonnegative clock by one frame to accommodate the negative first shutter sample. Use USD animation and static textures; a procedural shader driven by simulation time would see that offset.
- An [unscheduled camera](https://nvidia-omniverse.github.io/ovrtx/0.7.0/sensors/common/multi_rate.html) produces one image per step. The stronger layer sets camera exposure-window endpoints to zero, and the renderer's motion BVH is disabled. Author any desired [photometric exposure values](https://nvidia-omniverse.github.io/ovrtx/0.7.0/sensors/cameras/usd_camera_attributes.html) in the camera itself. Optical motion samples are supplied externally at evenly spaced shutter-bin midpoints.
- PT accumulation is cleared at each independent shutter instant. A cut or a jump resets renderer history. Progressive steps stay at the same ordinal with zero additional time until convergence. The `--spp` limit is per shutter instant, not per completed film frame.
- [HdrColor](https://nvidia-omniverse.github.io/ovrtx/0.7.0/sensors/cameras/outputs.html) RGB is copied before unmapping, accumulated in float32 scene-linear light and averaged. Fixed exposure in stops, a filmic shoulder, the sRGB transfer, and 8-bit quantization follow averaging. There is no exposure adaptation or averaging of tone-mapped images.
- Outputs are `000000.png`, etc., or `--format jpg --quality 95` for 4:4:4 JPEG. `--format raw` reserves stdout for packed RGB24 and redirects diagnostics to stderr. The Python entry point `render_frames(stage, out=..., frames=..., sink=callback)` invokes `callback(index, rgb_uint8)` on one ordered output thread instead of writing images. Only one preceding frame may be pending. The renderer never retains the full sequence.
- Capture `render-product.usda`, `render.jsonl`, `render-summary.json`, and `render-ovrtx.log`. The summary distinguishes first-frame time from median later render time; wall-clock loop duration also includes delivery. The product layer uses relative scene paths; preserve the directory relationship when moving it.

## CPU checks

Run `python -B setup/renderer/test_ovrender.py` in the USD authoring environment with NumPy and Pillow. The tests check stage composition, texture resolution, the actual frame schedule and cuts, map-copy lifetime, linear averaging, and ordered image/sink delivery. They do not initialize OVRTX or certify the GPU.
