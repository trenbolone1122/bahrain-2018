# The pit screen and Color Edition display

Keep the pit display where it is and correct its program. For Turn 1 use a single stationary cabinet at **(761.10, 51.46, 4.62) m**, upright, 24.74 × 1.88 m, right tangent at −23.21° from +X. Its new pose solves the large S5 lateral miss. With the existing S4 zoom lens the title is still 47-76 pixels low; it is not an exact 3D reconstruction.

Measurements use the supplied 1,920 × 1,080 copy of [Formula 1's race clip](https://www.youtube.com/watch?v=tjBUOiirSQc), zero-based indices at 50 fps. The [official event video](https://www.formula1.com/en/video/race-hamiltons-triple-overtake-at-turn-1.6060953035001) identifies the manoeuvre, not the display coordinates. No source pixels are drawn into the reconstruction.

## Why one display

The three wheel drawings and title have the same ordering and proportions. The title-only resets at f846 and f1000 are exactly 154 frames apart. The later onboard view at f1400-1420 shows a single bright title along that rail. These support one screen; synchronized displays cannot be excluded. Two identical signs on the mapped rail are not a useful explanation: the projected title starts on that rail at X≈739.55 in f720 and X≈755.82 in f985. They differ by 16.27 m, less than the width of one existing 22.25 m cabinet. Two such installations would overlap and should show duplicate artwork.

The discrepant 3D rays mean the mapped rail, existing lens solves and observed sign cannot all be exact. The median intersection in plan at the left of the title is (761.60, 50.10), but the two rays there give median heights of 6.19 m from S4 and 4.66 m from S5. The blue wheel yields 6.13 versus 4.33 m. The proposed location is a **visual fit behind the rail**, not a claim that the physical 2018 sign stood 35 m behind it.

The horizontal solve uses 26 unweighted X readings on f720/787/844/985/1045 for centre X/Y, yaw and width. It gives (761.0977, 51.4643), −23.2077°, 24.7421 m with height and Z held fixed. Height is a compromise between S4 tyre/title scale and S5 visible height. Z prioritizes the uncut S5 lettering below the overhead Pirelli gantry. At f985 the predicted top of the first letter is y≈308, near the lower gantry edge; simply raising the display would hide the title. Keep the same transformation across shots.

The original cabinet centre was (738.91852, 16.85857, 4.775) with tangent yaw −2.34694°. The deltas are (+22.18148, +34.60143, −0.155) m and −20.86306° with scales 1.11191 along the face and 1.18987 up. Do not scale depth. Move only its own casing, supports and dynamic artwork. The two top corners are (749.73115, 56.33505, 5.56) and (772.46885, 46.58495, 5.56); bottom Z is 3.68 and ground is 3.00. The support feet need extending. The world origin, camera timing, road and gantry stay fixed.

## Reference check

These numbers compare **projections**, not new rendered pictures. The lens is the frozen zoom revision of S4 with all other cameras unchanged. On the original cabinet, the predicted title ends were within 2.82 px horizontally of the existing paritytest01-1 JPGs. Source landmarks are wheel centres, lettering ends and cabinet ends at mid-height, omitting occluded or clipped points. Expect a few pixels of uncertainty, more at blurred housing ends. The table shows RMS of point distances and mean signed change from reference (right and down positive), in native pixels.

| Frame | Use | Points | Rail RMS | Proposed RMS | Mean error U,V | New title start | Source title start |
|---:|---|---:|---:|---:|---:|---:|---:|
| 720 | fit | 7 | 66.3 | 76.4 | −37.7, +66.1 | 677,347 | 721,279 |
| 742 | check | 7 | 59.8 | 68.6 | −34.2, +59.2 | 584,333 | 624,272 |
| 787 | fit | 7 | 107.9 | 72.4 | +47.8, +54.0 | 613,348 | 571,292 |
| 818 | check | 7 | 145.4 | 99.6 | +68.3, +71.8 | 745,227 | 685,152 |
| 844 | fit | 6 | 55.7 | 50.7 | −11.2, +48.2 | 384,243 | 399,193 |
| 846 | check | 3 | 49.4 | 54.0 | −16.9, +50.7 | 339,250 | 367,200 |
| 960 | check | 3 | 857.4 | 14.0 | −0.1, −10.6 | 1739,321 | 1738,320 |
| 985 | fit | 3 | 852.2 | 13.3 | +0.3, −9.9 | 1734,327 | 1733,325 |
| 1000 | check | 1 | 852.4 | 1.9 | +0.8, +1.7 | 1697,326 | 1696,324 |
| 1045 | fit | 3 | 820.6 | 14.1 | −0.1, −10.9 | 1536,275 | 1534,275 |
| 1060 | check | 3 | 812.2 | 13.3 | −0.6, −9.8 | 1510,263 | 1508,262 |

The six check frames were measured after selecting the pose. S4 check-point median worsens from 60.8 to 71.4 px while the worst falls from 176.2 to 112.0. S5 check-point median drops from 849.4 to 10.9 px and the worst from 865.6 to 20.6. The first letter matches better than the wheel centres in S5. Inter-frame observations are correlated.

The continuous title test finds the bright blue-white word group in the original clip by colour and shape, not by nearest projection. It measures left X and the mid-height of ink in the first 20 pixels. f858 is the last frame before the first letter reaches the left border; f1070 is the final pre-wipe frame. It found exactly one qualifying group on each of 250 frames:

| Lens and sample | Frames | Old vs new median | Old vs new worst | Better |
|---|---:|---:|---:|---:|
| Zoom S4, 720-858 | 139 | 67.0 → 75.2 | 139.7 → 96.7 | 81 |
| Original S4, 720-858 | 139 | 63.1 → 78.8 | 84.2 → 104.5 | 0 |
| Either S5, 960-1070 | 111 | 843.2 → 2.1 | 866.8 → 4.1 | 111 |

Excluding all manual frames, zoom S4 gives 68.2 → 75.6 px and S5 843.0 → 2.1 px. Do not treat the title-start metric as the error of the entire sign. At f844 the proposed title width is about 360 px vs 343 px observed.

## Placement, visibility and program

Applied the actual `replay/r01/track/boards.py` pose to an in-memory USD transform. The transformed control points differ from the analytical placement by at most 0.00000015 m, or 0.0000061 px over the 11 check and fit frames. The CPU `board_probe.cpp` source-triangle test at this pose found 29.1% S4 and 30.0% S5 obstruction of the rectangular title region, and 21.8% / 55.7% of the wheel region. The gantry alone blocks 0% of title samples and 31.0% of S5 wheel samples. Other obstruction includes wire fences. This test uses a binary 960 × 80 grid with signage, barriers, environment and floodlights, not actual rays through shaded letters; it excludes foliage, instanced copies and cars. Check the corrected render for wire interference and brightness.

The f60 pit face in paritytest01-0 shows DHL rather than the reference Pirelli. Its yellow extent is about x519-593, y358-385 compared with x520-592, y358-383. The existing 8.5 × 2.85 m face at (−106, −23.4, 4.27) projects within 3 px at the corners. Keep it in place; use Pirelli through f74, white f75-204 and DHL from f205 per `apex/bh_sign.cpp`. For Edition, f720 and f1045 show dark outlines, f787/844/985 coloured bursts, and f846/1000 title only. Use the existing race-time drawing logic (including the five-frame late loop), not a frozen snapshot.

Run from the project root. The default uses only NumPy. The optional scan needs the supplied clip, FFmpeg and OpenCV and writes no images. Camera and source hashes are checked.

```sh
python3 -B setup/targets/candidates/edition_check.py --details
python3 -B setup/targets/candidates/edition_check.py --scan ../bahrain/reference/clip.mp4
python3 -B setup/targets/candidates/edition_check.py --original --scan ../bahrain/reference/clip.mp4
# If built per the header in replay/r01/track/board_probe.cpp:
./probe 761.10 51.46 4.62 -23.21 24.74 1.88
```
