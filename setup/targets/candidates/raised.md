# S4 fixed station: raised camera vs fullcheck01

Keep this as a comparison, not a production replacement. On the unchanged track the new camera improves all 139 vertical title readings, 33 of 50 fresh car landmarks and 26 of 30 gap vectors. It misses the paint-preservation goal: the median rises from 20.5 to 27.0 px. Early car placement, wheelbase scale and the view through the fence also get worse. If testing a corrected kerb, compare both cameras against identical geometry and simulation. No new render was made for this study.

## What changes

The subject and clock come from the supplied copy of the [Formula 1 broadcast extract](https://www.youtube.com/watch?v=tjBUOiirSQc). The [official clip page](https://www.formula1.com/en/video/race-hamiltons-triple-overtake-at-turn-1.6060953035001) identifies the manoeuvre. The station, lens, track and car coordinates are fitted estimates, not measured camera data or telemetry.

- `raised.py` builds all 1,094 rows from the unmodified `../cameras.csv`. Only f720-959, inclusive, change. The fixed eye is (636.973987, −131.264001, 5.426000) m, an offset of (+0.45, +0.65, +0.32) m from both original and zoom, 2.993 m above the local ground. No origin shift.
- The baseline is the frozen `zoom` camera used for the existing dry fullcheck01-1 images. The proposed camera compensates for parallax at a smooth guide distance, then varies pan, tilt and lens with cubic controls every 15 frames. Orientation follows each shutter sample; intrinsics use the centre as in the USD writer. Roll, focus, aperture ratio, shutter, race time, picture clock, cut positions, cars and scene are not retimed or refitted.
- The same stationary Edition face in `replay/r01/track/boards.py` is used throughout: (761.10, 51.46, 4.62) m, tangent −23.21°, 24.74 × 1.88 m. No change to artwork size, animation, phase, geometry or S5. Applying `boards.pose` numerically to the source art anchors agrees with the analytical points to better than 1e−10 m.

| Relative to | Pan range, ° | Tilt range, ° | Focal change | Peak gain frame |
|---|---:|---:|---:|---:|
| Original | −0.66343 to +0.67530 | −0.95043 to −0.17365 | −0.0380% to +12.4899% | 882 |
| Zoom | −1.05556 to +0.18116 | −0.75926 to −0.30721 | −0.4513% to +5.0000% | 959 |

Relative to zoom, the largest change of the correction per frame is 0.0272° pan, 0.0114° tilt and 0.1928 percentage points of focal gain. Absolute peak pan speed is 70.46°/s. The fit uses training clicks only: 76 car points, 92 paint crossings, 36 sign points and 25 wheelbase pairs. Calibration is reproducible with `fit_raised.py` at the selected station; the rounded controls in `raised.py` define the candidate.

## Title and artwork

At native 1,920 × 1,080, coordinates run right and down from the top left. The table separates source observations, existing dry JPEG measurements and geometric projections of the left edge of the first letter at mid-height. The largest zoom projection error relative to these JPEGs is 2.24 px. This checks the projection convention, not the visibility of the new camera.

| Frame | Source | Dry zoom JPEG | Zoom projection | Raised projection |
|---:|---:|---:|---:|---:|
| 720 | 721,279 | 676,346.5 | 676.6,347.2 | 698.1,312.4 |
| 787 | 571,292 | 612,347.5 | 612.8,347.8 | 598.4,309.2 |
| 844 | 399,193 | 382,242.5 | 383.8,243.3 | 391.5,195.5 |
| 846 | 367,200 | 337,249 | 339.1,249.8 | 345.3,200.7 |
| 985 | 1733,325 | 1734,326 | 1733.9,326.7 | 1733.9,326.7 |
| 1045 | 1534,275 | 1536,274.5 | 1535.9,275.2 | 1535.9,275.2 |

The colour/shape test from `edition_check.py` finds a single title group on every source frame f720-858 and f960-1070. S4 vertical errors change from all too low (+46.9 to +76.4 px) to a mix (−10.8 to +34.4 px). The worst raised 2D error is at f858, near the left border: horizontal error −100.0 px. Only the first letter is tracked continuously. Excluding 14 manual frames is a sensitivity check, not a new holdout: the earlier board study had already scanned this title.

| Title-start test | N | Zoom median / p90 / max, px | Raised median / p90 / max, px | Improved |
|---|---:|---:|---:|---:|
| S4 absolute vertical | 139 | 60.7 / 75.1 / 76.4 | 22.1 / 30.4 / 34.4 | 139 |
| S4 absolute horizontal | 139 | 41.9 / 59.0 / 77.4 | 29.8 / 56.2 / 100.0 | 110 |
| S4 distance | 139 | 75.2 / 94.8 / 96.7 | 40.9 / 63.4 / 100.6 | 136 |
| S4 distance, excluding manual frames | 125 | 75.8 / 94.8 / 96.7 | 40.9 / 63.1 / 100.6 | 122 |
| S5 distance | 111 | 2.1 / 2.7 / 4.1 | 2.1 / 2.7 / 4.1 | unchanged |

All 17 previously read S4 sign points at f742, 818 and 846 improve: median 71.4 → 37.5 px, max 112.0 → 77.9. These include tyre centres and housing ends, not just text. At f818 the full-board point RMS is still 69.2 px; at f844 it is 11.4 px but the title projects 360 px wide vs 343 observed. A good first-letter location does not imply faithful scale. In S5 the original also has partial gantry overlap on the wheels. This camera cannot change S5 occlusion or car height.

## Fresh car and paint test

The split, baseline and freeze hashes are in `raised-protocol.md`. The 113 readings in `raised-reserved.csv` are on 15 frames separate from all car/paint fitting and earlier comparison sets. They were measured after freezing the candidate. Nearby frames are correlated and the historical calibration used this same clip. The physics positions are from physfit02, paint from the unmodified `road.npz`, not any new kerb work.

The car metric is point distance for front contact midpoints or visible outer hub centres. Pairs measure the error of the relative 2D vector between matching features on two cars; scale is the absolute fractional error of the projected right-side hub separation. Paint uses the shortest distance to either specified white boundary, not a corresponding station or a raster overlap. The unit is pixels except the final row in percent.

| Metric | N | Original median / p90 / max | Zoom median / p90 / max | Raised median / p90 / max | Better than zoom |
|---|---:|---:|---:|---:|---:|
| Cars | 50 | 77.0 / 156.5 / 212.7 | 42.0 / 89.2 / 134.9 | 33.9 / 80.5 / 153.4 | 33 |
| Pairs | 30 | 91.8 / 166.7 / 233.9 | 69.8 / 158.9 / 166.4 | 50.6 / 126.1 / 153.3 | 26 |
| Paint | 63 | 29.2 / 104.7 / 189.3 | 20.5 / 91.6 / 142.0 | 27.0 / 91.5 / 135.5 | 33 |
| edgeL | 39 | 38.9 / 115.8 / 189.3 | 60.1 / 118.3 / 142.0 | 42.1 / 117.2 / 135.5 | 25 |
| edgeR | 24 | 5.4 / 28.5 / 41.5 | 11.2 / 22.6 / 27.2 | 13.5 / 29.5 / 31.9 | 8 |
| Wheelbase % | 16 | 13.0 / 17.5 / 19.3 | 12.1 / 18.7 / 22.2 | 14.9 / 22.2 / 24.5 | 4 |

- Before f842, the 16 fresh car readings worsen in median from 13.0 to 28.9 px; the 34 later ones improve from 56.4 to 46.9 px. Worst fresh car point: #14 at f732, 134.9 → 153.4 px. All 16 late pair vectors improve, but this is partly a zoom trade against wheelbase scale.
- A separate opening stress check is worse. At f720, #14's front contact midpoint reads about (533,463) in the clip and (733,454) in the existing dry JPEG. Projection errors grow from 202 to 227 px for #14, 99 to 128 for #31 and 25 to 55 for #44. These approximate readings are not part of the fresh scores. Shifting all three cars left by 200 px would move #44 and the title too far left.
- Worst paint point: f823 edgeL (1550,573), 142.0 → 135.5 px. Largest regression: f863 edgeL (340,456), 71.7 → 129.9 px. The fullcheck01-1 f787 and f844 kerb bends back towards screen left where the source sweeps right. The station change does not repair this shape.
- The earlier 55 reserved car readings improve in median from 37.8 to 31.5 px; 41 paint readings worsen from 29.2 to 32.5 px. Combined with the fresh split, 105 car points improve 40.6 → 31.6 px and 104 paint points worsen 23.9 → 29.3 px. Fourteen approximate yellow T2 word centres improve in median 145.6 → 110.6 px but worsen in maximum 212.7 → 215.3 px.
- The reused #31/#14 clearance cue remains early: f860.31 → 860.29 vs f868 observed. The other four S4 silhouette cue discrepancies remain within 0.6 frames. These use approximate projected outlines, not final mesh intersections or a new timing solve.

## Sightlines and export checks

All 2,880 S4 corner rays (open/centre/close × 4 × 240) cross the nominal T2 inner barrier line at Y −133.740 to −129.153 m, within the local opening −143 to −121. The smallest clearance above the continuing 0.98 m rail is 1.716 m. The distant fence between station and sign is a separate issue.

The CPU triangle test uses the track team's 960 × 80 binary grid and omits the old cabinet's 530 triangles. From zoom to raised, obstruction changes from 26.37% to 26.97% for the whole face, 29.08% to 34.20% in the rectangular title region and 21.84% to 24.72% in the wheel region. Barriers alone cover 22.00% → 27.23% of the title region; signage alone covers none in S4. These are blocked sample fractions, not missing letter pixels. They exclude moving cars, foliage, instanced copies and all shading, materials, focus, exposure and sampling effects. The raised camera has not been tested in dry or wet rendered pictures.

The USD round trip checked 3,282 samples plus eight cut guards with 50 fps and frame-index time codes. Maximum errors: origin 4.58e−13 m, basis 7.85e−16, lens 0.002721 px at 1080p. The original SHA-256 remains `d2182a3644f3bf4a2f771862029b920d8a8169f3bcd29a05bc0c03d590b46c71`; the alternate in-memory CSV is `54695540b0fcc2645a5efc65ea16be1f662934dd6c7ae4475b45ac74f6c4d184`.

## Reproduction

From the project root, NumPy builds the camera and runs projection checks. `raised.build(candidate.source())` returns ordinary row dictionaries. Optional flags use USD Python bindings, the supplied clip with FFmpeg/OpenCV, and an existing dry JPEG directory with Pillow. The numerical refit needs SciPy; the probe needs the original sources and C++17. No job submission or image generation is involved.

```sh
d=setup/targets/candidates
python3 -B "$d/raised.py"
python3 -B "$d/raised_check.py" --timing --details
python3 -B "$d/raised_check.py" --usd --clip ../bahrain/reference/clip.mp4 \
    --rendered /dev/shm/bh-look-qa/records/fullcheck01-1
OPENBLAS_NUM_THREADS=1 python3 -B "$d/fit_raised.py"
(
    set -eu
    probe=$(mktemp "$d/.raised-probe.XXXXXXXX")
    trap 'rm -f "$probe"' EXIT
    g++ -std=c++17 -O1 -ffp-contract=off -ffunction-sections -pipe \
        -Iapex -Isetup/bridge "$d/raised_probe.cpp" apex/scene.cpp \
        apex/bh_barrier.cpp apex/bh_light.cpp apex/bh_env.cpp \
        -Wl,--gc-sections -o "$probe"
    "$probe"
)
```
