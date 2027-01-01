# S4 candidate check: evaluation split

The original `../cameras.csv` is authoritative until an explicit production decision. No original camera, track, vehicle transform, rig or simulation result may be changed here. Keep one 50 Hz time map, all 1,094 frame IDs, unchanged cuts including the missing race time at 306, all shutter durations and the existing camera mount. Test smooth pan/tilt and, only if helpful, restrained optical zoom.

Reserve these source frames for a **single check after freezing candidate controls**: 754, 772, 793, 811, 827, 847, 856, 874, 883, 897, 906, 916, 924, 935, 946, 957. These do not appear in `../withheld.csv` or the original S4 motion axle/edge click tables. Do not select or adjust control values against them. This is independent of the new correction fit, not independent of the historical broadcast-derived solve.

Use earlier `../withheld.csv` for diagnostics, not a new untouched test. Measure in native 1,920 × 1,080 pixels. Include car points, same-frame same-feature gap vectors, paint-boundary distances and wheelbase scale checks where visible. Report median, worst and regressions; preserve camera clock, motion continuity and source rows outside S4. No render jobs or production application.

## Frozen before reading the additional frames

Candidate CSV bytes are fixed by SHA-256, including the original rows. The selected projection cache is `physfit02/projection.npz` with digest `d9f15c742ca14154bd25b501010a24aade60d166cef590b287a4ee8437e5cda2`.

- Base: `d2182a3644f3bf4a2f771862029b920d8a8169f3bcd29a05bc0c03d590b46c71`.
- Point, pan/tilt only: `cb1ed5a3a7a59320995af2f07c40bf7f8cc0e4ed0544eb577e1e23c5901ff28a`.
- Zoom, pan/tilt and a smooth optical gain pulse, primary candidate: `27bae6e5479f0def1013922a6658cdf32fd970bba718d4ef346cc23b13cea432`.

Click the source images before consulting any projections of these frames. Use approximate front-axle road midpoints in the head-on section, visible outside right wheel faces in side/rear views, and points on the track-side white edges. Exclude indistinguishable centres; no correction of the reading after inspecting residuals. Report position and pair-vector Euclidean norms in pixels and the absolute percentage error in each visible front/rear centre separation, not a physical wheelbase error.
