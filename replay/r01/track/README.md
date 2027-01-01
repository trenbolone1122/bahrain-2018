# Sakhir static set

The entry is `Sakhir.usda` with default prim `/World`. Reference **/World/Track** from it. The set is a direct CPU capture of the existing full-detail builders, not a render of the old scene or a replacement background. Its only animated-source elements, the three-part people and electronic display, are fixed at source race time 8.9 seconds. They do not advance with the cars.

For the calibrated replay, [BOARDS.md](BOARDS.md) describes the optional stronger entry that includes look01, both timed ads and the corrected stationary Turn 1 housing. Its reference path, weather variants and units are the same as the static base.

[ROAD.md](ROAD.md) covers an optional dry and wet pavement correction above that entry, with no light, camera, geometry or depth changes. Reference the corrected entry instead of its input, not in addition to it.

## Compose

With an assembly saved next to the `track` directory, use a relative reference. Do not flatten the model dictionaries or instance arrays.

```python
from pxr import UsdGeom
track = UsdGeom.Xform.Define(stage, "/World/Track").GetPrim()
track.GetReferences().AddReference("./track/Sakhir.usda", "/World/Track")
track.GetVariantSet("weather").SetVariantSelection("wet" if wet else "dry")
```

The source frame is right-handed metres, Z up, +X along the straight and +Y to the driver's left. The timing line is at the origin. There is **no separate track offset** relative to the chassis, the camera solve or the contact mesh. A deliberate origin change belongs on the common parent of all of those actors. The layer's nominal rate is 50 fps.

The dry selection is the default. The wet selection overrides only surface looks and publishes `sakhir:waterDepthUm` and `sakhir:maskBoundsXY`. Select the tires and spray separately in the containing replay. Do not add another sky or floodlight bank.

## Reproduce from source

Run from the project root. Use g++ with C++17 and the standalone USD environment pinned by `setup/roots.txt` and `setup/usd.txt`; do not import standalone pxr in the OVRTX process. Use an empty scratch location and a new output directory on a host with sufficient memory and storage.

```sh
export PYTHON=/env/usd/bin/python
export BRIDGE_TEXTURE_ROOT="$(realpath ../bahrain/editions/lock01/apex/assets)"
export TRACK_WORK=/work/model/track
export TRACK_OUT=/work/replay/r01/track
export OPENBLAS_NUM_THREADS=1 PXR_WORK_THREAD_LIMIT=8

# Optional: synthetic round-trip test in a temporary folder.
"$PYTHON" -B replay/r01/track/smoke.py

# One-time CPU capture, then USD authoring and a fresh-process verification.
JOBS=12 bash replay/r01/track/build.sh capture
bash replay/r01/track/build.sh usd

# Verification can be repeated without the C++ archive.
bash replay/r01/track/build.sh verify
```

Only the original 4096² `road.ppm` and `verge_grass.ppm` are required from the texture folder. The USD package uses relative PNG/EXR dependencies under `textures/` and relative references to `layers/*.usdc`. Retain `survey/` and `manifest.json` for verification. The archive under `TRACK_WORK/geometry` is a rebuild input, not a runtime dependency. Use the `usd` command without `capture` to reuse it.

## Geometry and provenance

`capture.cpp` follows the static calls in `apex/bh_director.cpp`. It links the C++ scene builders and motion lookup only. The source header carrying the instance structures is used for its data types; there is no renderer implementation, OptiX kernel, CUDA work or SDK dependency in the capture.

The bridge groups identical materials, indexes complete position/normal/UV tuples and **disables palette reduction**. Circuit, Pavement, Pits, Barriers, StandLamps, Signage, Environment, Floodlights and Display are authored directly. Grandstands, Foliage and Spectators preserve their model dictionaries. Rigid and axis-scaled copies use PointInstancer with half- and full-precision quaternion arrays. Sloping lawn patches and raked grandstand bays retain their full affine matrices as instanceable internal references.

The captured scene contains 41,989,707 fixed-plus-dictionary triangles in 259 source models, with 19,133 grandstand, 63,151 foliage and 52,167 people placements. The people placements are three per person: 17,389 spectators and pit personnel. The fixed-plus-dictionary count includes 3,638 hidden emitter proxy faces. The placed-triangle estimate in the USD manifest sums the visible copies, excluding those proxies. Do not use that expanded figure as the amount of stored geometry.

The mapped data is © OpenStreetMap contributors, available under the [Open Database License (ODbL)](https://www.openstreetmap.org/copyright). See `apex/bh_track.h`, `apex/bh_track.cpp` and `apex/bh_env.cpp` for source attribution, tolerances and the parts inferred from footage.

## Illumination

The source bank comprises 1,075 heads across 62 masts and 18 pit-roof arms. The pits add 329 rectangles and the stands add 415, for 1,819 analytic rectangles plus a sky. Positions and source directions originate in `apex/bh_light.cpp`, with no automatic light repositioning. The source used a mixture of fitted and map-derived mast locations; equipment, beam directions and photometry are estimates rather than a surveyed lighting schedule.

- Rectangles emit down local negative Z along the unit cross product of their original half-axes. The peak source RGB component is intensity and the normalized RGB is color. Normalization is off; matching emissive quads are hidden to avoid doubling. Standalone emissive signs and windows remain.
- Floodlight focus 8 and focus tint 0.065/1.465 approximate the source's angular falloff. This is not a calibrated IES profile. The night EXR uses the original scene-linear horizon (0.0023, 0.0045, 0.0078) and zenith (0.0006, 0.0011, 0.0023) with a cubic interpolation in vertical direction.
- `survey/headings.tsv` gives each head's XYZ, direction, yaw, down angle, ground intercept, size and RGB. `survey/photometry.tsv` samples unoccluded relative incident light at 265 road stations, from −320 through 1,000 metres at 5-metre steps. This is a check of the input bank, **not lux, an OVRTX frame or evidence of calibrated exposure**.

## Surface and water

Asphalt tints, rubber tone steps, kerb/marking geometry, grass and the 8 m repeating aggregate map remain separate. An aggregate normal map is derived from the source albedo with periodic differences. This approximates the original procedural microrelief in a portable preview material without changing the mesh or contact surface.

The NumPy function `water.depth_mm(x, y)` uses original unshifted world XY in metres. It is an authored stationary condition, not measured rainfall or a prediction of wet grip. It includes paired partial drainage grooves, localized shallow pools and shelter inside the pits. It is the same analytic input for the tire-contact water emitters.

- `Sakhir_depth_um.png` stores micrometres in a 16-bit grayscale atlas. `Sakhir_film.png` stores linear R: substrate roughness, G: clearcoat amount and B: clearcoat roughness. The film sampler uses raw data, not sRGB.
- The atlas is 8,192 × 2,458 over XY (−448, −352) to (832, 32) metres. Row zero faces north. The `st1` primvar projects world XY into the atlas with a lower-left UV origin. Sampling clamps outside the replay area.
- Example analytic depths in mm: 0.102 at (120, 2.09) in a groove, 0.313 alongside at (120, 2.91), 1.238 at (682, −69.5) in a hollow and zero at (351, −27) under shelter. These are authored examples, not measurements.

## Acceptance checks

`smoke.py` creates a tiny synthetic archive, reopens its twelve layers and verifies a wet reference from another file without changing the original dry selection. It exercises a genuine shear, large rotations, a shaped lamp, material bindings and depth control channels. It is not a visual comparison.

`author.py verify` opens the generated asset from its destination, checks section and placement counts, the proxy visibility, wet UVs and relative texture resolution, every floodlight against its survey, and 1,081 atlas samples against the analytic field. It switches dry → wet → dry in the session layer only, then writes `verify.json`. A successful structural check does not prove GPU memory fit, runtime shader interpretation, exposure, visible wet reflections or camera agreement. Those require the assembled OVRTX previews.

The full CPU capture and USD 25.11 conversion both completed. The receipts and per-section results are in `setup/records/trackcapture01/` and `setup/records/trackusd01/`. The following figures were recorded after reopening the latter asset on the project volume.

| Check | Full-size result |
| --- | --- |
| Shared geometry | 3,541 meshes; 75,673 point placements; 58,778 native placements |
| Geometry if expanded | 10,709,592,672 triangles; the delivered layers keep instancing |
| Lamp survey | All 1,075 matched; maximum position difference 0.0000000651 m, maximum unit-axis vector difference 0.000000140 |
| Source-only unoccluded relative irradiance at 265 stations | Min 1.010, median 3.916, max 5.710 |
| Weather overrides | All 258 looks switched dry → wet → dry |
| Depth | Range 0 to 1.25 mm; maximum sampled error below 0.000500 mm after quantization |
