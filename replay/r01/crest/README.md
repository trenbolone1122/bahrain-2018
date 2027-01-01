# S5, the climb in front of the cars

The grade break is present in both the authored road and the contact mesh. At frame 985 the foreground reads flat mostly because the paint, sand and asphalt are too dark, but the apparent bank and the height of the blue foreground car also differ from the footage. Keep the grade for this pass. A separate raised road would break the contact solution. This folder contains a read-only test, not a layer for composition.

## What the camera can see

Coordinates are metres in the original, unshifted world. Station s increases in the direction of racing, and positive d is the driver's left, screen right in this view. In `apex/bh_track.h`, the HILL grade with respect to −Y eases from +3.23% at Y = −298 to +1.93% at Y = −322. The road keeps climbing. The visible crest is a tangent to this convex change in slope, not a local summit.

For the S5 eye (603.714, −875.942, 25.534), maximizing (Z − eyeZ)/(Y − eyeY) along this section at 0.125 m sample spacing gives the following results. Across this part of the road Z depends on Y alone, so one tangent Y applies across the screen. Z values for paint include its original 3 mm thickness.

| Feature | Station | World X, Y, Z | f985 column, row | f1045 column, row |
|---|---:|---|---|---|
| Road tangent, centre | 1039.63 | 690.278, −300.828, 7.904 | 794, 719 | 631, 652 |
| Original white centre, screen left | 1040.61 | 683.680, −300.844, 7.908 | 252, 722 | 110, 656 |
| Original white centre, screen right | 1038.64 | 696.902, −300.816, 7.907 | 1336, 714 | 1153, 648 |
| First sustained white, source left | - | - | 239, 722 | 84, 662 |
| First sustained white, source right | - | - | 1334, 696 | 1159, 630 |

The tangent cuts off the bottom 93, 150, 185 and 137 mm at the fitted front-axle ground points of cars 44, 14, 31 and 27 respectively at f985. This is a line-of-sight limit, not a direct measurement of visible tire area. The four-car collision mesh agrees with this road to within 0.003 mm at 2,277 main-lane vertices beyond Y = −255, through its end at s1200. The rendered road extends farther: at the bottom-centre region its centreline reaches s1278 at f985, s1307 at f1045 and s1321 at f1093. Do not crop the visual overlay at the collision mesh's end.

## Measured differences

The test decodes 134 consecutive 1920 × 1080 frames at 50 Hz, f960-1093. It scores f960-1070; the last 23 frames include the broadcast wipe. Across all 111 unobscured frames, the median first sustained white row minus original prediction is +1.6 px screen left and −18.9 px screen right. The 10th-90th percentiles are −0.2 to +4.5 px and −20.2 to −17.9 px respectively. Blur, compression, approaching cars and the broadening of the stripe near tangency make the first continuous white a proxy, not a precise surveyed horizon.

At fixed screen rows more than 12 px below each original crest, the neutral-white detector compares stripe centres and widths to the source. The original actual widths are 0.22 m screen left and 0.13 m screen right via `apex/bh_surface.cpp`, not the nominal symmetric validation proxy. The proposed `track/climb.py` profile keeps 0.22 m left, uses 0.24 m right, and shifts the centres out by roughly 0.09-0.16 m. The projection test uses 3.93 mm for this overlay as in `track/exit_finish.py`. These are fit residuals on calibration frames, not independent or rendered validation.

| Eligible source rows | Count | Median absolute centre X error, original → overlay | 90th percentile | Median absolute apparent width error |
|---|---:|---:|---:|---:|
| Screen left | 10,982 | 13.10 → 1.22 px | 18.00 → 3.16 px | 2.27 → 2.27 px |
| Screen right | 42,809 | 12.04 → 1.35 px | 20.10 → 4.01 px | 16.79 → 4.32 px |

For f985 alone the centre errors are 14.55 → 1.10 and 11.07 → 1.47 px respectively. This does not fix the right-hand endpoint's vertical error. The road-fixed details include two apparent dark bands crossing the shoulders. On the original grade, back-projecting dark minima near rows 783 and 798 at column 830 of f985 and rows 715 and 731 at column 630 of f1045 places them near s1112 and s1125 at d = 0. Their slope is about −1.8 m in station per metre of d across the lane. Their physical cause is uncertain; they are not evidence of a step in the pavement.

The following 8-bit display luma values are from native images, before any new overlay or finishing pass. Values are medians for the road and shoulders and the 98th percentile inside a small screen-right paint window. The regions and coefficients are in `sample_luma`. This is an appearance comparison, not a measurement of illumination or material reflectance.

| Frame | Image | Asphalt | Sand right | Sand left | White right |
|---|---|---:|---:|---:|---:|
| 985 | Broadcast | 115 | 185 | 149 | 225 |
| 985 | fullcheck01 dry | 58 | 74 | 49 | 94 |
| 985 | surfacecheck01 dry | 40 | 75 | 48 | 96 |
| 1045 | Broadcast | 115 | 186 | 148 | 231 |
| 1045 | fullcheck01 dry | 58 | 76 | 55 | 93 |
| 1045 | surfacecheck01 dry | 41 | 77 | 53 | 94 |

## Why no separate elevation patch

An extra 1.8% crossfall rising toward screen right about the screen-left white edge would lift the far side by about 0.24 m. This is a sensitivity test, not a recovered bank angle. With the existing `physfit02/projection.npz` axle positions at s1028-1056 and nominal front half-track 0.814 m, the road would rise by 183-221 mm at car 44's front tire proxies, 152-185 mm at car 14, 199-236 mm at car 31 and 169-202 mm at car 27. These are geometric displacements, not simulated penetrations. The reduced cache has no individual wheel transforms. Any such change needs a joint grade, bank and trajectory refit, regenerated collision and contact data, vehicle and traffic solves, and a new confirmation of wheel contact and spray against the same surface.

The leading blue car, 10, is already on the near side by f985. Its fitted front contact projects to row 724.9 at s1059, compared with raw dry silhouette bases 724-725 and a broadcast estimate of 697. At f1045 the corresponding values are 751.9 at s1143, 752 and 698. At f1070 the fitted contact is at 777.4 at s1181 versus a source base near 710. The base is a median lower dark contour near the projected car, not a measured axle. A crest behind the car cannot shift this near-side car. Grade, camera, path and shape can trade off in this single view; the row offsets do not establish a unique height correction.

## Reproduce

Run from the project root with a C++17 compiler, Python, NumPy and FFmpeg. The temporary CPU sampler reads the C++ fit, uses the original picture clock, and is removed on exit. Optional `--dry /path/to/lane` arguments add pre-existing native JPEGs named `000985.jpg` and `001045.jpg` and require Pillow. No USD authoring, rendering, device access, network request or cache write is involved.

```sh
OPENBLAS_NUM_THREADS=1 python3 -B replay/r01/crest/check.py \
  --clip ../bahrain/reference/clip.mp4 \
  --laps ../bahrain/data/tele_reference_laps.csv \
  --cache setup/records/physfit02/projection.npz \
  --climb replay/r01/track/climb.py
```

The [original Formula 1 clip](https://www.youtube.com/watch?v=tjBUOiirSQc) is the supplied local broadcast copy, SHA-256 `05b2245a7a96882042c54d95d857d08ed4e3c09c7e12cc167abe00eb85098946`. The [official Formula 1 video page](https://www.formula1.com/en/video/race-hamiltons-triple-overtake-at-turn-1.6060953035001) identifies the manoeuvre. The model uses solved picture cameras, not a surveyed location. The original track author's crest estimate from car 10's timings carries roughly ±25 m station uncertainty, far larger than the numerical precision above.

The supplied [2018 FP2 and qualifying archive](https://github.com/TracingInsights/2018) extract has SHA-256 `040f6e0aa65293fde06ed47f67271fe0d2364cd3b9ba66820c9a6dc949a078c1`. In 4,984 raw position samples from 16 laps, median within-lap rise per feed X is 4.00% over X130-190 and 1.88% over X315-535, keeping 720 < feed Y < 850 to exclude the return leg. These are feed-coordinate trends only: they support continued ascent at a reduced slope, not the exact station, shape or bank of this grade break. They are not [race-session telemetry](https://f1archive.org/api/v1/sessions/2018/bahrain/race).
