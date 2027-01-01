# Sakhir pilot look

This optional layer leaves the verified `Sakhir.usda`, referenced geometry, contact atlas and shot files untouched. It is a calibration candidate, not evidence that the rendered light levels match the broadcast.

## Build or switch off

Run at the project root with the standalone USD interpreter. Use an unused output directory and a shot folder with no existing dry or wet roots.

```sh
PXR_WORK_THREAD_LIMIT=8 OPENBLAS_NUM_THREADS=1 /env/usd/bin/python -B replay/r01/track/look.py \
  --track /work/replay/r01/track/Sakhir.usda \
  --out /work/replay/r01/track/look01 \
  --pilots /work/jobs/fullpilot01 --shot-dir "$BH_JOB"
```

The two new `dry.usdc` and `wet.usdc` files sublayer the sparse pilots. They replace the single direct track reference with `look01/SakhirPilot.usda`, which in turn sublayers the original asset. Render the original sparse pilots instead for the uncorrected control. Keep the same camera, frame, samples and exposure in a look-only comparison.

Omit both pilot flags for the track package alone. Reference `/World/Track` from `look01/SakhirPilot.usda` rather than `Sakhir.usda`, then select `weather` as before. Reverse that path change to bypass the entire correction. Do not append a second track or flatten the scene. Keep the original package and relative directory layout; the look folder is a delta, not a standalone export.

## What changes

- Only emitting Display and Signage materials get `--led-scale` (default 0.0009765625, or 1/1024) applied to scene-linear RGB. The pilot's dry HDR luminance p99.9 was 563.5 at frame 844 and 848.1 at 985. The scale is a first trial based on those levels, not a measured unit conversion. There is no camera or exposure override.
- The original floodlight positions, dimensions, colors, orientations and visor geometry stay fixed. Focus changes from 8 to 3. A bounded gain per mast and roof arm balances relative irradiance over the surveyed centre and paths 4.5 m either side. `--beam-target` defaults to 1.60 times the old estimated centre median. This model uses horizontal, unoccluded receivers; the before/after figures in `look.json` are not rendered brightness or calibrated lux. The sky, stand lights and pits are untouched. Any additional fill from `setup/match_layer.py` is independent.
- The wet RUNOFF mat explicitly blocks all three film connections. It has zero clearcoat, roughness 0.79 wet / 0.86 dry, a short-pile normal derived from the original verge texture, and a restrained dielectric response. Grass and blades retain their source textures and geometry. Keep the companion `FoliageLook.usda` beside the look entry. It authors tint on the library materials inside the layer stack used by native instance references, not on proxies.
- Asphalt and paint still read the original aggregate normal through their original UVs. A new raw RGB film response derives from the immutable micrometre atlas. Its substrate roughness, coat weight and coat roughness vary with depth and modest metre-scale binder patches in the existing world-XY chart. It neither moves the surface nor changes water available to the tire simulation. No camera-space texture, grain, haze or color grade is added.

The author checks the selected look dictionaries and corrected lights, reopens the weather variants and validates film channel connections and mat disconnection. The optional shot checks use a track population mask. Verify the complete camera, rig animation and visual result in the parent assembly and renderer separately.

## Remaining image checks

Inspect dry 333 for transverse brightness bands and 526 for dark car panels. In wet 333 and 526, check reflected lamp peaks against visible gritty pavement; in 640, verify the green mat is not another mirrored racing surface. Resolve the colors and lettering of the LED artwork in both 844 and 985, including its reflected light.

The camera review also flagged approximate 1920 × 1080 framing residuals in the first pilot. At 985 the main gantry aligns, but the background LED text starts near x=870 instead of 1730, the distant bend reaches x=540 instead of 990, and the crest sits near y=720 instead of 700. At 844 the left kerb reads as an S-bend rather than a diagonal, and the reference post near x=1880 is missing. These are reported reference comparisons, not surveyed coordinates. This correction deliberately does not reposition the track, camera, boards, kerbs or posts.
