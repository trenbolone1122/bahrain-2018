# Reversible pavement finish

`road_finish.py` authors one stronger Sakhir track layer and material maps. The input remains the control. The authoring checks establish composition and bindings, not how the new look renders in OVRTX.

## Build and select

Use an unused output directory on the same asset volume. The input can also be a kerb wrapper with the same looks over the corrected track.

```sh
/env/usd/bin/python -B replay/r01/track/road_finish.py \
  --track /work/replay/r01/track/boards01/SakhirBoards.usda \
  --out /work/replay/r01/track/road01 \
  --contrast 1 --dry-rough .916 --wet-rough .66 --coat .15
```

Alternatively, in the shot builder, once before the two weather roots:

```python
from replay.r01.track import road_finish
folder = job / "road"
road_audit = road_finish.build(board, folder)
board = folder / road_finish.ENTRY
```

Keep the existing explicit reference replacement:

```python
stage.GetPrimAtPath("/World/Track").GetReferences().SetReferences(
    [Sdf.Reference(relative(board, job), "/World/Track")])
```

The corrected asset is `SakhirRoad.usda`. It sublayers the chosen source via a relative path. Its `/World/Track` has the same dry default and existing `weather` variants. Keep the existing shot weather selectors. To switch off, use the original board or kerb entry as that sole reference. Do not layer two tracks or open the material maps in isolation. A repeated invocation requires a new directory, and an already corrected input is rejected.

## Parameters

- `--contrast` (0-1.5, default 1): bounded sRGB modulation of the original 4096² road texels. Periodic tent differences of the existing luminance at radii 6, 22 and 72 texels recover bands between individual stones and the larger asphalt tone patches. No random field, sharpening pass or camera-dependent signal. Zero binds the source albedo directly; dry roughness is still textured.
- `--dry-rough` (.83-.96, default .916): dry asphalt roughness centre. Raw `DryBinder.outputs:r` adds .037 times the same aggregate signal and limits the result to .77-.99. Effective dry IOR is 1.22. The sampler inherits the original aggregate coordinates (`st`, or `st2` on untextured joints and pit patches). The 4K `Sakhir_aggregate.png` remains in place; tangent XY normal gains are 1.32 dry and 1.15 wet for asphalt only.
- `--wet-rough` (.55-.78, default .66): wet asphalt and road paint substrate reference roughness. At the reference film, coat roughness follows this minus .10. Both retain spatial variation in the source map.
- `--coat` (0-1, default .15): multiplier of the prior local wet coat weight, not an absolute coating level. A pilot texel (.405, .42, .29) becomes (.66, .063, .56) before 8-bit encoding. To keep the previous coat strength while testing only the rougher lobes, use 1.

Material dictionaries are under `/World/Track/{Circuit,Pavement,Pits}/Looks`. In wet mode `Film.outputs:r,g,b` still drive `Surface.inputs:roughness,clearcoat,clearcoatRoughness`. The sampler is rebound to the remapped raw RGB `RoadWet.png` on `st1`, retaining the pilot's 8192×2458 resolution and clamping. A disconnected scalar default would not fix these channels. The green RUNOFF mat remains on Pile, roughness .86 dry and .79 wet, zero coat. The micrometre contact atlas, spray, traffic, cars, lights, ads, camera and exposure are outside the edits.

## Inspection

Run `python -B replay/r01/track/road_smoke.py` with the standalone USD interpreter. The tiny fixture checks both albedo modes by external reference, weather switches, animated card samples, source immutability and resolution preservation. The actual builder also writes `road.json` with material counts, measured map ranges, parameters and switch results.

Baseline fixed-patch measurements below are ungraded fullcheck01 JPEG luma (Pillow L, 1920×1080; crop maxima exclusive), not linear HDR or measured illuminance. In each comparison keep camera, exposure, light power, sampling, shutter and denoiser fixed. Treat these as diagnostic regions, not inputs to the shader.

| Frame | x range | y range | Dry median | Wet median | Wet pixels ≥235 |
| --- | --- | --- | ---: | ---: | ---: |
| 333 | 550:893 | 144:228 | 70 | 245 | 69.18% |
| 410 | 700:1080 | 25:320 | 109 | 226 | 30.56% |
| 720 | 1575:1910 | 455:690 | 136 | 249 | 80.89% |
| 844 | 1410:1872 | 379:550 | 140 | 253 | 100.00% |

The bright area extends from the grey apron across the racing plane, behind the cars as well as in front. It stops on the separately shaded green material. The matched shots share the three broad fills and their dry controls do not show this white strip. This identifies the wet specular response as a useful isolation test, not proof that one particular light is responsible.

## Optional Turn 3-4 climb

`exit_finish.py` wraps the chosen road/kerb entry once, before selecting weather. In `replay/r01/finish_stage.py`, enable `"climb": true`. The control is `"climb_material": {"sand_gain": 1.0, "white_gain": 1.0, "wear": 0.0}`; the roadwear01 physical test uses `{"sand_gain": 1.12, "white_gain": 1.045, "wear": 1.0}`. Illumination is separate. In a standalone build:

```python
from replay.r01.track import exit_finish
folder = job / "climb"
detail = exit_finish.build(board, folder, sand_gain=1.12, white_gain=1.045, wear=1.)
board = folder / exit_finish.ENTRY
```

Use the existing single `/World/Track` reference. The wrapper `SakhirClimb.usda` uses relative paths to `ClimbGeometry.usdc`, the previous track and `ClimbSand.png`. Keep them together with the source tree. Revert by pointing to the previous track again, not by stacking two copies. The weather variants, animated pit/edition cards and contact atlas are inherited, not regenerated.

- In `climb.py`, the B-spline control rows, Hermite hill and tilted left axis are the restriction of `apex/bh_track.h` to this corridor. Vertices stay in metres in the original frame; positive lateral offsets are to the driver's left. The finish spans stations 1010-1360. It does not move the crest or any car.
- The overlay samples the three-paver and rubber patterns in station space. Each mesh batch binds an existing textured asphalt material. Its world XY/8 albedo and aggregate, dry binder and wet film remain on their original charts. Running-surface heights are 1.44 mm for binder and 1.58 mm for sealed joins, below moving wet strips. Narrow transition strips cover the old paint at 3.45 mm and the corrected white paint sits at 3.93 mm.
- Two edge lines taper back to their old positions at each end. The fitted widths are 0.24 m on the +d side, formerly 0.13 m, and 0.22 m on the −d side. Centre shifts are roughly 0.09-0.16 m outward along the visible straight. Relative lateral positions were fit from the same footage; this is not independent validation.
- The two rough mineral shoulders extend 12 m beyond the old edge, with a separate full-resolution warm diffuse map derived from the original grain, 0.952 roughness and no liquid clearcoat. `sand_gain` scales the linear sand pigment over 0.65-1.18 and `white_gain` scales the paint over 0.70-1.045. Neither control alters exposure.
- Two diffuse bands near `s + 1.85*d = 1111.5` and `1124.5` approximate the visible crossing darkening. Their cause is uncertain; they are not assertions about real construction joints, new shadow casters or steps in the collision surface. The longitudinal seams, broad wear, individual deposits and small mineral variation are static in world space. No TV pixels enter any asset.
- `--wear` ranges from 0 to 1. Zero leaves the original one-piece lines. Above zero, each 0.5 m segment has two eroded lips and two core strips with distinct original paint references. A 23-step palette changes pigment and dry roughness while preserving the connected wet film. At full strength the edge offsets vary by up to 15 mm, taper to zero at both ends and never uncover a gap between paving, paint and sand.
- The same wear control widens the tyre deposits and both oblique bands. The first turns towards station 1115.5 on the +d shoulder. Three wider areas of accumulated dirt extend across the boundary near stations 1184, 1227 and 1272 with a lateral shift. The −d shoulder is more weathered. In `climb.py`, tune `crossings` and `broad` for the shared footprints, `asphalt`, `sand` and `pigment` for the three responses and `worn_edge` for the outline. No increase to grain, image filtering or aggregate normal amplitude is involved. Maximum linear reflectance for the white paint is 0.99484. The sand map is capped at sRGB byte 242 so that even the strongest 1.12 binding stays below 0.995 linear.

Run `python -B replay/r01/track/exit_smoke.py` with the standalone USD interpreter. It checks the shared edge samples in `setup/targets/road.npz`, builds the full mesh in memory (364,000 triangles for control, 372,400 for wear), and reopens a small synthetic multi-tone section via an outer Track reference. It verifies dry/wet/dry, board samples, upward winding, lifts, one cross-material transect, pigment bounds and source immutability. A real build returns `climb.json` with selected shader range, geometry counts and verification state. These are geometry and binding checks, not proof of rendered contrast.

For image QA compare clear source frames such as 985 and 1045 at the same lens, weather, fill, shutter, denoiser and response. In the former frame check the unobstructed road x485:855 y840:970, shoulder x1710:1835 y812:889, and line width and contrast on rows 821-880. Use a local Python with NumPy, OpenCV, Pillow and the original `setup/targets`:

```sh
python -B replay/r01/track/exit_probe.py --frame 985 --wear 1 \
  --config replay/r01/response-relit.json /path/to/returned/pilot
```

The input directory must contain the JPG, successful `receipt.json` and completed `render.jsonl`. Use the actual pilot wear level; it selects the model for the diagnostic, not an image effect. The tool reports both ungraded JPEG and response-adjusted 8-bit luma, not HDR light levels. Crossing arrays read background, first trough, between, second trough, background; broad bands read background, trough, background. The asphalt spread and tone correlation use a fixed station range, shortened at frames after 1020 to avoid the approaching cars. Compare the same frame across variants. The footprint calibration uses these same images, not a withheld validation set.

## Frame 60 lamp check

`lamp_probe.cpp` builds the original heads one bank at a time. The tool uses a 5×5 stencil of each aperture and tests it against the bank's real support, housing and visor triangles. It ignores hidden proxy quads. It does not trace the entire environment or assess lens scatter.

```sh
g++ -O2 -std=c++17 -ffp-contract=off -pipe -Iapex \
  replay/r01/track/lamp_probe.cpp apex/scene.cpp -o lamp_probe
./lamp_probe 126.293999 -11.566 9.99800014
```

At the solved frame 60 eye, 40 of the 72 Q1-Q4 faces point partly toward the camera, and only 21 of 72 have any visible sample after local obstruction. Q1 and Q2 show just 3/18 and 4/18. S1-S6 show 46/78. The fullcheck01 dry Q bank crop x443:577, y92:245 has 103 pixels above luma 225 versus 2,208 in frame 60 of the reference. The native recording also has a much wider optical glow. This is a combination of sparse projected faces and different glare, not an absent floodlight bank. Do not compensate by raising all 1,075 source intensities or enabling hidden emitter proxies.
