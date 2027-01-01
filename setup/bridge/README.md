# Scene-to-USD bridge

This directory translates the existing C++ `Scene` geometry into editable OpenUSD. It does not render images, run a simulation, or select a lower level of detail. The C++ and USD environments need not share an ABI.

## Verification

**PASS - CPU authoring and USDC reopen.** The check ran on x86-64 with g++ 15.2.0, Python 3.14.8, NumPy 2.5.5 and usd-core 26.5. The exact local command from the project root was:

```sh
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=/tmp/bh-usd-26 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PXR_WORK_THREAD_LIMIT=1 python3 -B setup/bridge/smoke.py
```

The temporary Python path above was specific to the check. On another host, activate a compatible standalone NumPy + usd-core environment and run `python -B setup/bridge/smoke.py`. The script builds the fixture with `CXX` (default `g++`) in a temporary directory, exits nonzero on failure and removes its generated files on exit.

```json
{"bridge": "PASS", "cube_faces": 12, "cube_vertices": 24, "dry_scene": {"emitter_proxy_triangles": 4, "lights": 2, "materials": 5, "meshes": 5, "quantized_materials": 0, "triangles": 22, "vertices": 44}, "native_instances": 2, "numpy": "2.5.5", "palette_chunks": 4, "point_instances": 2, "relative_textures": true, "reopened": true, "usd": [0, 26, 5]}
```

- The textured cube has eight distinct positions and 24 vertices, preserving its hard edges and UV seams. All fixture points, normals, UVs, indices and triangle counts matched the binary after reopen. Subdivision was disabled.
- The test decoded the generated PNGs from 8- and 16-bit P6 sources and checked pixel values, row order and CRCs. It also checked relative texture resolution, material bindings, carbon normal connections, shared dry/wet looks and the custom mesh hook.
- Two identical light materials shared one hidden fixture mesh; two analytic rectangles remained. The test checked the first rectangle's dimensions, negative-Z emission direction, peak intensity, colour and normalization.
- A separate palette stress fixture forced four mesh chunks of 5, 5, 5 and 1 triangles. Its quantized bins preserved mean colour. Two reference instances shared a prototype with affine shear preserved, and two point placements exercised quaternion ordering.

This is a small CPU interchange test only. It does not establish full car or track memory use, real-time playback, texture appearance in OVRTX, path-tracing mode, CUDA execution or physical accuracy.

## Use in production

1. Build the source geometry with a C++17 compiler on a little-endian host with IEEE binary32 floats. Include `-Iapex -Isetup/bridge`, link `apex/scene.cpp` and the relevant model sources, then call `bridge::write(scene, filepath)` from `bridge.h`. Create the output directory first. Use one file per independently editable module or reusable prototype.
2. Open a file-backed USD stage in the standalone authoring environment. Add `setup/bridge` to `PYTHONPATH`; the binary reader needs only NumPy, and authoring additionally needs the `pxr` modules from usd-core. Do not inject this environment into the renderer's Python process.
3. Call `import_scene(stage, path, filepath, texture_dir, wet=False)` from `bridge.py`. Use an absolute USD prim path, e.g. `/World/Track/Paving`. The function returns counts and leaves saving, stage metadata and timing to the caller. Use metres, right-handed Z up, vehicle +X forward and +Y left. Save the active edit layer and keep its relative asset layout intact.

`texture_dir` is a PNG output directory, interpreted from the process working directory when relative. For `assets/name.ppm`, the importer checks `BRIDGE_TEXTURE_ROOT` first if set, then the project's `apex` directory and the output directory. Each root accepts either `assets/name.ppm` or `name.ppm`. Missing maps are errors. The PNG encoder uses NumPy and the Python standard library, preserves top-down PPM row order and does not flip the source UVs. File references are relative to the layer being authored.

Meshes live at `<path>/Geometry/<FINISH>_####`; every triangle retains its original position, winding, UV and nonzero normal. Zero normals use the geometric fallback. Direct bindings target `UsdPreviewSurface` shaders under `<path>/Looks/<FINISH>_<key>/Surface`. Optional `looks_path` shares materials across imports. Keep bindings within the root you reference, especially for reusable subassemblies. Optional `mesh_hook(mesh, material, chunk)` runs after each binding; it can add projected coordinates or other primvars without duplicating geometry. For analysis, `read_header(filepath)` returns the palette and lights, and `iter_meshes(filepath)` streams NumPy positions, normals, UVs and local triangle indices.

Carbon uses a tiled 2-over/2-under approximation with 2 mm tows, an 8 mm repeat and an independent `weaveST` primvar. Metric UVs use the source layup; other carbon uses per-face dominant-plane projection. Glass uses scalar opacity rather than spectral transmission. `wet=True` changes uniform roughness and clearcoat only; it is not a depth mask, tire selector or spray simulation.

Analytic lights at `<path>/Lights/Rect_####` use the source half-vectors, peak RGB radiance as intensity, normalized colour and `normalize=false`. Their local negative Z points along the source U cross V. The source's matching `Light.mat` quads remain hidden, not deleted, so they do not self-shadow or double the energy. Standalone emissive materials remain visible.

## Scaling and reuse

The writer groups exact materials, then indexes complete float32 position/normal/UV tuples within chunks of at most 262,144 faces. The stable grouping pass uses four bytes per face when multiple materials exist, in addition to the source Scene, material tables and one working block. Only unusually large untextured, nonemissive palettes above 4,096 distinct eligible shades per finish use face-weighted bins. Asphalt, road paint and painted bodywork bypass this reduction. Pass `bridge::Options{262144, 0}` as a third argument to disable it entirely.

The reader streams blocks rather than making Python vertex objects. USD retains authored arrays in memory, so save large modules to individual USDC layers, release the stages, then compose them by relative reference. Use `add_instance` for native references with arbitrary affine matrices (USD row-vector convention), or `add_instances` for point instancing with WXYZ quaternions. Put native prototypes under a hidden parent, not an invisible prototype root. Place point prototypes beneath the instancer itself.
