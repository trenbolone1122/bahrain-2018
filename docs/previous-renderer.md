# Bahrain 2018 | The triple overtake

A C++17, CUDA and OptiX reconstruction of the run down the pit straight into Turn 1. The renderer builds the circuit, cars, cockpit, driver and stands from source. It renders the trackside shots and the onboard replay on a shared race clock. The race film has no live-action plates or broadcast audio.

The motion is a reconstruction, not a recording of continuous race telemetry. Camera observations, race timing and qualifying reference data informed the fit. The fitted curves, camera parameters, shifts, steering and pedal estimates are part of the source. The wet replay keeps the reconstructed car paths; it is not a wet-tyre physics prediction.

| Output | Pictures at 50 Hz | Contents |
| --- | ---: | --- |
| `out/race.mp4` | 1,594 / 31.88 s | Dry race, replay wipe and onboard. Ends on the race, without an end card. |
| `out/water.mp4` | 320 / 6.40 s | Matched dry and wet exposures, moving divider and camera-glass droplets. |
| `out/breakdown.mp4` | 1,438 / 28.76 s | Freeze at source frame 522, animated steering rig, live-action insert, cockpit comparison and weather pass. |
| `out/breakdown-cg.mp4` | 1,438 / 28.76 s | Same timing, but uses the dry render instead of the live-action insert. |
| `out/comparison.mp4` | 1,553 / 31.06 s | Full-size original and rendered views side by side, stopping before the original end wipe. |

## Build on Linux

Use a 64-bit Linux system, Bash, GCC with C++17 support, Python 3.10+, FFmpeg with libx264, ffprobe, curl and ImageMagick (the `convert` command). Install the NVIDIA CUDA toolkit including `nvcc`, NVIDIA OptiX headers, and an Intel Open Image Denoise distribution with its headers and shared libraries. The build was checked with CUDA 13.0, OptiX 9.1 headers and OIDN 2.5.1. SDKs and driver binaries are not vendored.

The GPU passes need an NVIDIA RTX GPU and a compatible driver exposing `libcuda.so.1` and `libnvoptix.so.1`. Use a high-memory GPU for the full scene. In a container, expose graphics as well as compute driver capabilities. The CPU rig and compositors do not require CUDA.

```bash
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r requirements.txt
python3 film.py check

# Adjust these absolute paths to your installations.
export NVCC=/usr/local/cuda/bin/nvcc
export OPTIX_INCLUDE=/opt/optix/include
export OIDN_INCLUDE=/opt/oidn/include
export APEX_OIDN_DIR=/opt/oidn/lib
export JOBS=4
bash build.sh all
```

`all` runs `assets`, `dry`, `wet`, `post` and `rig`. Each is also a separate target. The build stages the two scene variants under `build/` before compilation, so changing a header under `apex/` or `rain/overlay/` requires rebuilding the affected target. Use `CUDA_INCLUDE` if the CUDA headers are not alongside the toolkit. Set `APEX_OIDN_DEVICE=cpu` for CPU denoising instead of the default CUDA device.

The asset target bakes the body and grass, expands the supplied glove atlas, then downloads and quilts a [CC0 asphalt scan](../apex/surfaces/README.md). To run offline, pre-place the scan as `apex/build/road/asphalt_pit_lane_diff_4k.png` or supply the baked `apex/assets/road.ppm`. The asphalt scan is not a survey of this circuit. The road shader and the geometry add the lane markings, wear and track-specific surface details.

## Render

Start with one full-quality frame. A successful dry pass writes the frame to `out/dry/00522.ppm`. Outputs are native 1920 by 1080 at 512 samples per pixel.

```bash
python3 film.py render dry --frame 522
python3 film.py render dry --resume
python3 film.py finish race

python3 film.py render wet
python3 film.py finish water
python3 film.py rig
python3 film.py finish breakdown --cg-only
```

Allow at least 25 GB of free storage for uncompressed plates, intermediate RGB streams, the texture bake and final movies. The local runner trades storage for simplicity. It does not require a cloud volume, API key or job scheduler. `--resume` skips complete PPMs by header and size, not scene identity. Start a new output directory when changing scene code, assets or render settings.

For four GPUs, replace each single-device render command with four independent workers. Run one variant at a time, wait for all four workers, then run the corresponding finish command.

```bash
variant=dry  # or wet
pids=()
for lane in 0 1 2 3; do
    CUDA_VISIBLE_DEVICES=$lane python3 film.py render "$variant" --lane "$lane" --resume &
    pids+=("$!")
done
for pid in "${pids[@]}"; do wait "$pid" || exit 1; done
```

The dry renderer outputs 1,591 plates. Frames 1094 through 1096 are intentionally absent: the replay wipe covers those three frames completely and `merge.cpp` produces them. The wet schedule has 200 dry and 280 wet exposures with a 160-frame overlap. The shot's time ramp changes the actual scene time and shutter, not the playback rate of a finished clip.

## Live-action options

No broadcast video is included. For the original edit, supply a local copy you are entitled to use as `reference/clip.mp4`. Use the 2018 Bahrain triple-overtake clip, 1920 by 1080 at constant 50 fps, with picture zero aligned to the first race frame. The original source cut was 2,046 frames. The breakdown takes zero-based frames 522 through 719 inclusive; the comparison uses 0 through 1552. Neither command uses the clip's audio.

```bash
# After the dry, water and rig passes:
python3 film.py finish breakdown
# After finishing the race; requires FFmpeg drawtext and DejaVu Sans Mono:
python3 analysis/compare_full.py
```

## Source map

- `apex/optix_main.cpp`, `optix_device.cu`, `shading.cuh`: host pipeline, ray programs, materials and lighting. `bh_director.cpp` assembles a shot and supplies the per-frame settings.
- `apex/bh_motion.cpp`, `bh_camera.h`, `bh_camera_data.h`: fitted paths, replay clock, camera solve and timing. `bh_track.cpp`, `bh_surface.cpp`, `bh_pit.cpp`, `bh_people.cpp` and the other scene modules construct the environment.
- `apex/body.cpp`, `aero.cpp`, `wheels.cpp`, `cockpit.cpp`, `pilot.cpp`, `pilot_rig.h`, `rival.cpp`: car geometry, wheel display, hands, cuffs, liveries and rival cars.
- `rain/overlay/`: the production wet variant. It replaces only the files with matching names and adds the wet surface, mist and spray. `rain/cover.h` operates on the wet camera image before the split.
- `analysis/rigproof/mesh.cpp`, `inline/film_mesh.cpp`, `making/film_mesh.cpp`: CPU inspection of the car builders and steering controls. The two programs produce the moving close-up and the split-screen inset. `inline/edit.cpp` combines them with the rendered pictures.
- `film.py`, `queue_plan.py`, `rain/wet_plan.py`: local execution, camera exposures and four-way work assignment. Render schedules are text rows: frame, width, samples, replay flag, shutter seconds, exposure.

## Sound and artwork

The three supplied stereo WAVs are the finished mixes. To resynthesize them, run `bash sound.sh`. The engine, shifts, spatial mix and wet textures are driven by the same reconstructed car tracks as the picture. Outputs go to `build/audio/mixes/` without overwriting the supplied mixes. To try a new mix, change the paths in `film.py`'s `AUDIO` dictionary. See [audio credits](../AUDIO_CREDITS.md) and [wet sound notes](../rain/AUDIO_NOTES.md) for the recording licenses and processing.

The pre-rasterized typography and glove artwork are supplied. To edit the titles, put the Montserrat TTF weights used by the scripts in `fonts/` and run `python3 graphics.py`, `python3 rain/hud.py` and `python3 inline/graphics.py` from the root. For a custom glove bake, `apex/pilot_art.py` also uses the URW Base 35 and Liberation fonts listed at the top of the file. The default build expands `art/gloves.png` instead. The post target rebuilds the wheel controls from the fitted paths. Compare them with the supplied values:

```bash
bash build.sh post
cmp build/wheel.dat inline/wheel.dat
```

This is an independent reconstruction. Team, sponsor and event marks remain the property of their respective owners. No rights to broadcast footage or third-party marks are granted here.
