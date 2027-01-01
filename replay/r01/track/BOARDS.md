# Stationary Turn 1 display correction

Use `--track /work/replay/r01/track/boards01/SakhirBoards.usda` in the replay composer. Reference `/World/Track` with `weather=dry` or `weather=wet`; the wrapper retains the original metre scale, Z up, 50 fps and world origin. For the diagnostic four-car shots, `source=boards01` selects `/work/jobs/boards01/return/probe.json` with the same preview frame list and ordering as paritystage01. The two new shot roots sublayer those earlier matched shots and replace their one track reference.

## Layer order and rollback

From strongest to weakest, the track chain is:

1. `track/boards01/SakhirBoards.usda` with `./BoardEdits.usdc`: apply the fixed physical pose to the Turn 1 cabinet, supports and all its timed artwork. The pit panel is stationary in its original position.
2. `display/SakhirDisplay.usda` with `./Panels.usdc`: use the source C++ LED drawings at the broadcast clock, with the frozen snapshot hidden. Use this entry to remove just the Turn 1 pose correction.
3. `track/look01/SakhirPilot.usda`: keep the pilot lighting, LED intensity and wet material response but restore the frozen displays. For a matched shot with no display corrections use `source=paritystage01`.
4. `track/Sakhir.usda`: the original captured set.

Switch the reference to one entry. Do not stack multiple references; each entry already resolves its dependencies with relative paths. Do not copy the 921-byte matched roots or the new 40,947-byte board layer in isolation.

## What moved

`apex/bh_sign.cpp::editionFace()` originally places the face at (738.9185181, 16.85857391, 4.775000095) after the ground lift. The replacement face centre is (761.10, 51.46, 4.62), its right tangent points −23.21° from +X, and its dimensions are 24.74 × 1.88 m. This is one upright, fitted compromise for two lenses, not a measured survey. There is no shot-dependent movement, projection texture, changing camera, extra light or screen-space edit.

The source Signage batches mix unrelated objects by material. The author requires exactly 484 galvanized support triangles, 44 painted housing triangles and two dark face triangles within the source cabinet envelope. It leaves the non-cabinet point, normal, UV and material buffers in the original batches. Only the shared topology is reduced; the separate two-triangle face is hidden. The 530 selected triangles receive the same material bindings and vertex attributes under `/World/Track/Signage/ColorEdition`. Since the posts now stand away from the old rail, their lower bevel rings are extended into the level Turn 1 ground. `/World/Track/Display/Edition` receives the identical affine pose. The front-to-back depth axis is unscaled, retaining the separation of the lit drawings.

## Verification and reproduction

The evidence in `setup/records/boards01/` was retrieved from one CPU-only USD 25.11 run. The fresh-process check compared the remaining 1,183,249 Signage triangles with their source, verified both weather selections and all 3,282 lens samples per shot, and checked 13,128 drawing states across open/centre/close, both screens and both weather selections. The reports describe USD composition and projection, not a GPU image.

From the project root on a machine with the volume mounted, these are read-only checks. For a new pose, omit `--verify-only` on the first command, supply fresh output and shot directories, and add `--center 761.10 51.46 4.62 --yaw -23.21 --size 24.74 1.88` or the new values. Do not rerun the one-off managed launcher.

```sh
PY=/env/usd/bin/python
SET=/work/replay/r01
PILOTS=/work/jobs/paritystage01
"$PY" -B replay/r01/track/boards.py --verify-only \
  --track "$SET/display/SakhirDisplay.usda" --out "$SET/track/boards01" \
  --pilots "$PILOTS" --shot-dir /work/jobs/boards01
"$PY" -B replay/r01/display/author.py --verify-only \
  --out "$SET/display" --entry "$SET/track/boards01/SakhirBoards.usda" \
  --cameras "$PILOTS/lenses.csv"
```

The small local test rebuilds just the real LED drawings and a sample of the cabinet with four control triangles. The helper visits the source Signage, Barriers, Environment and Floodlights builders separately in memory, not the renderer. It writes no full-scene archive.

```sh
D=$(mktemp -d)
g++ -std=c++17 -O1 -ffp-contract=off -ffunction-sections -pipe \
  -Iapex -Isetup/bridge replay/r01/track/board_probe.cpp apex/scene.cpp \
  apex/bh_barrier.cpp apex/bh_light.cpp apex/bh_env.cpp -Wl,--gc-sections -o "$D/probe"
"$D/probe" 761.10 51.46 4.62 -23.21 24.74 1.88 "$D"
"$PY" -B replay/r01/track/board_smoke.py "$D/Signage.bhs"
```

## Remaining image checks

At frame 60 the original parity pilot shows yellow DHL instead of the reference Pirelli, not a missing pit rectangle. The physical drawing now selects Pirelli, then the white state at frame 75, then DHL at 205. In the 1920 × 1080 pilot and reference the rectangle's edges already agree within a few pixels; moving the pit housing would not fix the wrong ad.

The fresh USD projections in `verify.json` are before occlusion. At 985 the corrected title begins at x=1733.87 (reference about 1733, earlier pilot about 873). At 844 the title extends x=383.74-743.73, y=230.06-256.45; its centre remains about 50 pixels low against the reference. This discrepancy should be reviewed with the rest of the S4 view, not corrected by animating a fixed cabinet. Compare 720, 787, 844, 960, 985 and 1045 in OVRTX before accepting the on-screen result.

The local 960 × 80 face-space visibility probe clips projected source triangles to the volume between each camera eye and the face. It found no gantry blockage in the sampled title window, but thin wires and posts intersected roughly 29-30% of that window. The S5 gantry cut across part of the tyre region. This binary coverage check does not include all instances, cars, material opacity, filtering, ray visibility or exposure; it is not a prediction of the final pixel values.
