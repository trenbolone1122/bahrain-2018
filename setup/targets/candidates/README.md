# Turn 2 camera experiment - offline only

The primary `zoom` candidate cuts the f894 rear-wheel miss from **207.5 to 58.9 px** on the selected four-car simulation. It also improves framing on 43 of 55 newly reserved car measurements, but hurts some background and scale checks. Keep the production camera unchanged; this is a subject-framing alternative, not a better calibration of every object in the scene.

## What changed

Both alternatives use the original fixed mount, picture and race clocks, shutter lengths, focus, centre-frame roll and exposure. The only variable quantities are viewing direction and, for `zoom`, the focal length with its corresponding vertical FOV and nominal lens radius. S4 spans 720-959. Only rows 740-959 differ (740 close only at the start); all other rows are byte-identical. Neither option changes physics, vehicle or road geometry, cut indices 306/492/720/960, or the 0.130 s race-time step across the first cut.

`candidate.py` contains cubic B-spline controls at 10-frame intervals. A shift of (u,v) tilts the original forward axis by adding (−u × screen right + v × camera up) divided by the new focal length in pixels, then normalizes it. This is a camera rotation, not an image translation or a post-process. Positive u and v move the centre of the original picture to the right and down approximately. Lens gain is referenced vertically to y=685. Aim controls are evaluated at the open, centre and close keys; one focal value and up hint are used across each shutter, as in the original writer.

| Correction at frame centres | Point only | Zoom |
|---|---:|---:|
| Horizontal shift range, px | −0.267…121.457 | −0.267…124.593 |
| Vertical shift range, px | −12.943…26.896 | −14.790…26.896 |
| Pan change in world XY, degrees | 0…1.59573 | 0…1.54226 |
| Tilt change, degrees | −0.09689…0.21798 | −0.19414…0.21798 |
| Largest optical-axis change, f896 | 1.59573° | 1.54821° |
| Peak focal gain | 0 | +7.9579% at f883 |
| Max absolute shift step, u/v, px per frame | 4.459 / 1.436 | 4.963 / 1.498 |
| Max absolute second difference, u/v, px per frame² | 0.538 / 0.147 | 0.540 / 0.170 |

The optical gain differs from 1 only on f811-929. It changes by at most 0.363 percentage points per frame, narrowing horizontal FOV by at most 1.703°. The peak S4 pan rate rises from 68.97°/s to 69.99°/s. At f844 the `zoom` inputs are +55.50/+0.65 px, +4.961% focal; at f894 they are +124.05/−12.80 px, +6.681% focal (4360.5 → 4651.8 px); at f954 they are +14.65/+26.13 px, unchanged lens.

## Measured reprojection errors

All columns use the same `physfit02/projection.npz` interpolated at the original picture centres. Values are **median / 90th percentile / maximum**, in pixels except the last row. The legacy readings include diagnostics known when choosing the controls. The new set was read once from [the supplied Formula 1 footage](https://www.youtube.com/watch?v=tjBUOiirSQc) after both camera variants were frozen; see [the official move](https://www.formula1.com/en/video/race-hamiltons-triple-overtake-at-turn-1.6060953035001). These are independent of the new adjustments, not of the prior broadcast-derived camera/vehicle solve. They are not rendered pixel comparisons.

| Sample | Count | Production | Point only | Zoom |
|---|---:|---:|---:|---:|
| Legacy, all car points | 54 | 25.9 / 87.4 / 207.5 | 21.5 / 80.2 / 99.4 | 19.6 / 65.0 / 99.4 |
| Legacy, S4 car points | 12 | 78.6 / 116.0 / 207.5 | 53.0 / 87.3 / 99.4 | 44.0 / 85.2 / 99.4 |
| Reserved, S4 car points | 55 | 76.1 / 137.9 / 203.3 | 48.1 / 91.1 / 133.0 | 37.8 / 81.6 / 99.4 |
| Reserved, f847 onward car points | 41 | 67.9 / 142.5 / 203.3 | 62.3 / 92.2 / 133.0 | 51.3 / 86.1 / 99.4 |
| Reserved, S4 same-feature gap vectors | 32 | 85.7 / 157.1 / 225.2 | 85.7 / 157.0 / 225.1 | 67.8 / 148.1 / 158.3 |
| Reserved, S4 paint | 41 | 34.0 / 141.8 / 212.5 | 28.8 / 107.1 / 127.3 | 29.2 / 107.1 / 133.6 |
| Reserved, projected wheelbase absolute error (%) | 19 | 12.5 / 19.1 / 22.5 | 12.9 / 19.2 / 22.6 | 13.4 / 20.0 / 22.6 |

The f894 target was #27's visible right-rear wheel face at (1527,709) ±6 px. Projected centres are (1319.6,702.9) originally, (1441.0,700.6) for `point`, and (1468.6,701.8) for `zoom`. The largest remaining legacy car error is #27 rear at f954; on the new split it is #27 rear at f946. The f844 #14/#27 axle errors drop from 18.5/97.0 to 16.8/27.1 px. At f883 the largest regression is #14 rear, 5.0 → 58.6 px, while #27 rear improves from 203.3 to 74.2 px.

The split contains 96 hand-read landmarks on 16 untouched frames, with rough reading tolerances in `reserved.csv`. Front contacts are estimated midpoints; side and rear views use outboard hub centres. Occluded centres were omitted before projection. A local luminance transition near each selected white edge helped locate the paint. The unchanged validator finds the nearest projected road-edge segment, not a matching distance along that edge. Pair errors are norms of the 2D gap-vector residual, not race gaps. Wheelbase compares 2D front/rear hub separation within each car to that observed. Counts are correlated, not independent statistical trials.

## Limits and dry-pilot review

- The side views are a compromise. From f847 onward the left paint median worsens 32.9 → 58.7 px, and 17/26 paint errors increase. At f856 the right edge worsens by 28.7 px at x=450. In the separate training sample, paint median also increases 50.8 → 63.0 px. At f874 the new rear-centre gap still misses by 158.3 px.
- As a separate stress test, `boards.csv` approximates 14 sponsor-word centres from the nominal T2 rail paths, arc lengths in `apex/bh_sign.cpp` and a 0.59 m centre height above local ground. Word indices start at zero. The original artwork itself used this pan, is blurred, and the coordinates omit small sheet offsets; **not** a surveyed or independent reference. Median error rises 88.5 → 145.6 px, 12/14 worse. The f897 second word would move off the right edge. Neither candidate is an overall scenery fix.
- Five reused S4 overlap cues shift less than 0.002 frame each. The simplified #31/#14 clearance is still f860.31, 7.69 frames earlier than the read f868.00. A common pan cannot correct their relative trajectories. The f985 #27 nose remains 97.7 px off while #44 is within about 12 px of its reading.
- Inspection of existing 1920×1080 `lightpilot01-0` JPGs at f333/526/640/844/985 found no obvious camera ingestion slip. At f844 the rendered #14 and #27 right wheel centres are within a few pixels of the baseline projection. The left kerb shape and clipped sponsor display differ from the clip. At f985 the overhead sponsor centres and P ZERO left edge align closely; a global shift to fix #27 would harm #44 and the gantry. Background billboard placement, the visible crest and foreground illumination need separate attention. These observations are of original pilot frames, not of a new candidate render.

## Reproduce locally

Run from the project root. NumPy suffices except for `--usd`, which requires the USD Python bindings. The default checks write nothing. Temporary files for the USD test stay below this directory. A standalone candidate CSV is optional and only written under a new filename here. No scene or production camera is replaced.

```sh
python3 -B setup/targets/candidates/assess.py --details --timing
python3 -B setup/targets/candidates/assess.py --usd
python3 -B setup/targets/candidates/candidate.py --variant zoom
# Optional separate CSV: add --output s4-zoom.csv to the previous command.
```

Both USD round trips passed all 3,282 shutter samples and eight cut guards. The maximum origin discrepancy was 4.58e−13 m, axis discrepancy 7.85e−16 and lens error 0.002721 px. The Python interface is `candidate.build(candidate.source(), "zoom")` (or `"point"`), then `candidate.as_bytes(rows)`. Hashes are in `protocol.md`. The projection cache and original source files are never copied here.

`training.csv` collects the original S4 axle and paint clicks plus approximate non-reserved wheel clicks used to select the controls. Controls were chosen by hand, not by optimizing all landmarks or claiming lens metadata. The primary goal was to reduce the common car-framing error without changing world-space motion, then to quantify what that costs.
