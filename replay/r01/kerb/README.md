# Bahrain T1 exit: optional stationary shoulder

This widens the outside red/white kerb and green runoff where the S3 approach and S4 exit see the same road. It improves the outer stripe in both views, but **does not match the lower S4 white edge**. The author has no camera, frame, vehicle or image inputs. Only the separate local tests read the clip and motion.

## Apply or remove

From the project root, with NumPy and USD on the Python path:

```sh
p=replay/r01/kerb
src=/work/replay/r01/track/boards01/SakhirBoards.usda
dst=/work/replay/r01/kerb01
python -B "$p/author.py" --source "$src" --out "$dst"
python -B "$p/author.py" --source "$src" --out "$dst" --verify
```

Use a new output location. The source may instead be the preceding `SakhirRoad.usda` road-finish wrapper. Use `$dst/SakhirKerb.usda` as the **single** track reference at `/World/Track`, before any climb wrapper. To revert, use the previous reference instead. In `finish_stage.py` the opt-in setting is `"kerb": true`. Nothing is baked into the original track or physics meshes.

`KerbEdits.usdc` overrides points, normals, bounds and world UVs on the affected Pavement meshes. Source topology, swatches, shader paths, weather variants, racing surface, opposite edge, actual turf, grey panels, horizon, motion and collision data remain in place. The supporting asphalt addition copies the exact Circuit seam, normals and existing material bindings. The outer lip remains 120 mm past the relocated paint. No helper planes, logos, image overlays or shot changes.

## Geometry and physical checks

Station and offsets are metres in the native road frame, positive toward driver's left. Offsets below are measured from the original outer white line. The profile is frozen in `shape.py`, SHA-256 `d0a598944514cce8368bba0628f243584e36862bff399c0eb73963d5f7641061`.

- The outer 45% of the 0.57 m kerb starts widening at s753.5. Through s764.5 the inner 313.5 mm stays fixed, including all 120 checked inner mesh vertices. The band reaches 1.17 m at s766.5, then blends from s791 into the original 1.45 m T2 section by s804.29. It retains the block order and the six native grade-relative heights: 4, 12, 34, 50, 46 and −30 mm.
- White and inner block translation uses a cubic spline with zero offset, slope and second derivative at s764.5 and s812.5. Peak displacement is 0.9166 m near s797.25. Extension slopes are −0.1163 to +0.0476 m/m. The green is the existing flat RUNOFF sheet, not the TURF island. Its outside reaches 4.54 m and returns to stock by s805; its buried inner edge returns by s807.
- A fresh native bridge crop yielded 5,419 Pavement and 3,311 Circuit triangles. Reopening dry → wet → dry found 192 changed white, 1,670 kerb and 832 runoff triangles, plus 190 support triangles in 21 meshes. Non-inverted winding, normals, material paths, topology, UVs and unedited buffer values are checked. A second reference through `/World/Track` composed in both modes. The fixture uses real geometry and UVs but synthetic material shells, not a shading test.
- Across 6,001 transverse samples at 10 mm intervals, the new white width is 129.954-130.044 mm. Inner kerb lift above paint remains 0.975-1.011 mm. Independently tessellated lips differ laterally by −1.60 to +0.82 mm, with asphalt below. Grade-relative vertex height drift is under 0.12 μm. The mat still runs ≥119.96 mm under the kerb and stays ≥77.33 mm clear of the white sheet. Conservative XY bounds to cropped TURF and grey-panel geometry are 0.245 m and 4.109 m.
- `sweep.py` checks the complete before/after convex envelopes of all 2,884 affected faces, including partially moved faces and added support, against all four wheels of all 14 cars. The tyre cylinder covers both weather sets (342 mm radius, 190/232 mm front/rear half-width). Broad-phase rejections are bounded at 0.5 m or more. Surviving intervals must have a separating-axis gap above 10 mm after reserves.
- For the four foreground cars, 2,719 chassis samples at 120 Hz are available locally. The reach bound uses the 40:60 combination of upper/lower wishbone pivot centres. By the triangle inequality, the weighted sum of arm radii plus hub distance from the same combination of outboard joints encloses every rigid upright pose, independent of steer and jounce. It also encloses the full PhysX travel line. With a further 10 mm for joint and interpolation error the minimum bound is **76.0 mm** (#44 FL, s755.258). A separate estimate with 30 Hz compression and a 40 mm reserve gives 74.6 mm. Neither is a direct read of the full Newton cache.
- For ten traffic cars, native `bh::pose` hubs and axes at all 2,719 ticks plus ten shutter boundaries include inactive spans. Parent and upright rotation arcs are bounded separately. After 50 mm for the full tangent correction and interpolation error, the minimum is **23.36 mm** (#20 RL, s812.333). Pushing the taper into the next strip risks the actual tyre path.

## Fixed-camera A/B

All values are 1,920 × 1,080 centre-frame projections of reopened native → wider geometry, not rendered pixel matches. The pinned `zoom` and `raised` lenses are each unchanged within their own pair. The S4 white score is nearest-segment distance, using real post-taper 130 mm paint rather than the old validator's 220 mm approximation. Outer S4 measurements are absolute horizontal errors on unclipped red tips and adjacent visible green limits. S3 uses absolute vertical scan errors.

| Observation | N | Zoom median, px | Raised median, px |
|---|---:|---:|---:|
| Fresh S4 outside red tips | 71 | 169.41 → 91.34 | 165.88 → 64.26 |
| Fresh S4 green limits | 54 | 186.21 → 77.82 | 157.11 → 34.94 |
| Fresh S4 white edge | 39 | 59.70 → 50.63 | 41.57 → 38.97 |
| All reserved/withheld S4 white | 71 | 58.86 → 49.91 | 41.57 → 35.87 |
| S3 outer red/white edge | 35 | 12.46 → 5.08 | same as zoom |
| S3 whole painted band width | 35 | 12.85 → 3.84 | same as zoom |
| S3 green limit | 35 | 13.98 → 5.35 | same as zoom |
| S3 inner white edge | 35 | 1.50 → 2.80 | same as zoom |

All 71 fresh red tips improve. The 39 fresh white RMS errors fall 67.12 → 56.26 px with zoom (7 better, 32 unchanged, 0 worse) and 63.02 → 49.16 with raised (9 better, 28 unchanged, 2 worse). These observations are correlated, not independent trials. S3 white worsens on 19/35 scans; the worst error increases 3.75 → 13.25 px. At f719, x120 the white/stripe/green boundaries are 434/456/489 in the source, 437/447/478 native, 444/463/497 wider.

At calibration frame 820, the raised lens gives the following scan intersections. Approximate reference x at y674 is interpolated between clicks; remaining source rows use the original training clicks. The lower white residual remains large, so the red/white tip should not be mistaken for the white road edge.

| y | Source white x | Raised white x | Raised outer stripe x |
|---:|---:|---:|---:|
| 511 | 1508 | 1470 → 1503 | 1544 → 1642 |
| 578 | 1592 | 1464 → 1548 | 1546 → 1703 |
| 636 | 1675 | 1440 → 1558 | 1531 → 1744 |
| 674 | ≈1732 | 1440 → 1556 | 1584 → 1775 |
| 703 | 1776 | 1473 → 1546 | 1726 → 1781 |

Across f590-1045 the affected-face hulls can enter the open/centre/close frusta only at f692-719 and f720-874 (zoom) or f720-873 (raised). No S5 overlap was found. This does not test occlusion, reflections, motion blur or the final render.

S3 checks cover f702/707/711/715/719. The fresh S4 paint split is `setup/targets/candidates/raised-reserved.csv`; none of its 15 frames were used for calibration. The first eight have visible red-tip crops. The earlier `reserved.csv` and `../withheld.csv` are separate from that fresh split. Training-frame checks at f800/820/838 are reported separately. No images are written.

## Reproduce on CPU

Run from the project root with USD, NumPy, PIL, SciPy and OpenCV available, plus the existing `replay/r01/traffic/build/pose` executable. Omit `--clip` to skip image-derived scans. The fixture and tests use private scratch only.

```sh
export PYTHONDONTWRITEBYTECODE=1 PXR_WORK_THREAD_LIMIT=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
p=replay/r01/kerb
d=$(mktemp -d /dev/shm/bh-look-qa/kerb/check.XXXXXX)
TMPDIR="$d" g++ -std=c++17 -pipe -O2 -ffp-contract=off -pthread -g0 \
  -Iapex -Isetup/bridge "$p/crop.cpp" apex/scene.cpp apex/bh_track.cpp \
  apex/bh_surface.cpp -o "$d/crop"
"$d/crop" "$d"
python -B "$p/fixture.py" "$d"
python -B "$p/author.py" --source "$d/Native.usda" --out "$d/wider"
python -B "$p/author.py" --source "$d/Native.usda" --out "$d/wider" --verify
python -B "$p/sweep.py" --source "$d/Native.usda" --out "$d/wider"
python -B "$p/compare.py" --source "$d/Native.usda" --out "$d/wider" \
  --clip ../bahrain/reference/clip.mp4
```

For a direct full-cache comparison where the production data already exist, use the preceding source and matching edit directory. This optional run was not performed here.

```sh
python -B "$p/sweep.py" --source "$src" --out "$dst" \
  --race /work/jobs/physfit02/race.npz --links /work/jobs/linksrace01/race_links.npz \
  --pose /work/replay/r01/traffic/build/pose
```
