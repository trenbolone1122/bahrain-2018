# Road albedo

`assets/road.ppm`: 4096 x 4096, binary P6, 8-bit sRGB, 50.3 MB. Dry asphalt, seamless on both axes.

## Use

- One 0-1 UV tile covers exactly 5.000 x 5.000 m (1.22 mm per texel). The surface has no direction, so planar world UVs (x / 5, y / 5) and track-aligned UVs both work.
- Decode sRGB to linear, then multiply by `Mat.color`. The map holds absolute albedo with a mean linear luminance of 0.090, so the base colour is `V{1,1,1}`. `V(1)` is red.
- Use neutral multipliers of 0.55-1.0 for the racing line, patches and patina.
- The map holds albedo only. Roughness, bump, paint, seams, cracks, rubber and large-scale tone come from the shader and track geometry.
- It needs footprint or mip filtering at grazing angles. Build mips in linear light.

## Origin

Derived from the scan "Asphalt Pit Lane" by Dimitrios Savva, Poly Haven, CC0:
https://polyhaven.com/a/asphalt_pit_lane (licence: https://polyhaven.com/license)

This is a real pit-lane surface, but not a scan of the Bahrain circuit. The grey grade and the 0.090 albedo are authored choices, not measurements of that track.

## Method

`road_synth.cpp` (C++17, no libraries) does the following:

1. Resamples the 2 m scan to 1.22 mm per texel in linear light.
2. Evens out hand-sized blotches and rejects regions with recognisable gouges.
3. Quilts 64 patches, each at a random angle, on a torus. Minimum-error cuts prefer dark bitumen over stones.
4. Neutralises the brown cast, keeps part of the stone colour variation and sets the mean albedo.

Rebuild from `apex/` with `sh surfaces/build_road.sh [seed]`. The scan is downloaded to `build/road` and checked by MD5.
