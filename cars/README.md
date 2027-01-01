# Four editable car assets

Open `cars/<asset_id>/car.usd` in OpenUSD or reference its default prim, `/Car`, from a shot. Keep that directory intact: the small text layer owns the controls and the tire selector, while three adjacent crates and `textures/` hold the heavy geometry and shading. Neither the standalone car nor the studio requires the C++ builders or a running solver to play back.

The table reports rendered triangle counts in each composed variant, not the sum of both tire sets. Each entry also has a `source.json` identifying its builder and editable design settings.

| Asset ID | Dry marking | Dry triangles | Wet triangles | Distinguishing geometry and paint |
|---|---|---:|---:|---|
| `W09_44` | Soft / yellow | 5,043,027 | 4,997,963 | Narrow nose, cape, raised upper pickups, mapped silver/teal skin, raised red number |
| `MCL33_14` | Soft / yellow | 5,952,945 | 5,907,881 | Solid early nose, slotted pylon extensions, low twin-element T-wing, papaya and blue |
| `VJM11_31` | Supersoft / red | 5,716,916 | 5,671,852 | Paired nose channels, sidepod vanes, an inboard mirror arm and two support fins per mirror, pink and white |
| `RS18_27` | Supersoft / red | 6,101,782 | 6,056,718 | Divided intake, yellow and black taper, main outlet angled up 5° above two lower wastegates |

The `wet` variant is an imagined intermediate setup, not a full wet. It replaces the slick crown, raised model lettering and molded size markings, and uses green sidewall ink. The chevrons, continuous channels and shoulder transitions are geometry, not a normal-map illusion.

## Build from the project root

Use a C++17 compiler, GNU Make and the USD Python environment from `setup/`. The model capture used GCC 13.3, usd-core 25.11, NumPy 2.2.6, Pillow 11.3.0 and SciPy 1.15.3. Set `PYTHON` to the interpreter available on your machine; below is the path on the build worker.

```bash
export PYTHON=/env/usd/bin/python
export OPENBLAS_NUM_THREADS=1 PXR_WORK_THREAD_LIMIT=8
CARS_JOBS=4 bash cars/build.sh
"$PYTHON" cars/model_check.py cars/{W09_44,MCL33_14,VJM11_31,RS18_27}
"$PYTHON" -u cars/verify.py --directory cars
"$PYTHON" cars/review/check.py --directory cars
```

The full build writes the static crates, editable `car.usd` and three studio stages for each entry. An ID at the end of the build command limits it to that car. Use a working copy with ample space for indexed intermediate meshes and the private artwork cache in `build/cars/`. The build reads `apex/`, `art/gloves.png` and `setup/bridge/`; it does not invoke the former renderer or replace its movie, frames or assets. Add `--rebake` after editing the paint generator.

The managed geometry archive is rooted at `/work/model/cars` on volume `bahrain-ovrtx-work`; the entry paths below that root are the same as the portable paths below `cars/`. For an existing model archive, the following commands avoid rebuilding the static models. For a new split build, run `bash cars/build.sh --model-only` first and set `base=cars`.

```bash
base=/work/model/cars
"$PYTHON" cars/build.py --rig-only --no-studio --directory "$base"
"$PYTHON" cars/build.py --studio-only --directory "$base"
"$PYTHON" -u cars/verify.py --directory "$base"
"$PYTHON" cars/review/check.py --directory "$base"
```

The portable dependency set for one car is `car.usd`, `model.usdc`, `dry.usdc`, `wet.usdc` and `textures/`. Also retain `geometry.json` for the named component inventory and sleeve anchors, `layers-check.json` for static validation, and the source tree for rebuilding. The model references `/Car`; the selected tire crate supplies `/Tires/FL`, `FR`, `RL` and `RR` below the matching spin groups. Materials live inside the referenced scopes.

## Assemble and drive

In `manifest.json`, filenames are relative to the directory containing the manifest, not the project root. Prim paths such as `Corners/FL/Upright` are relative to the **referenced car root**. A USD reference path itself is relative to the layer authoring that reference. The following example writes a short preview in the project root; a shot in another folder needs a corresponding relative path.

```python
from pxr import Usd, UsdGeom
from cars.rig import CarRig, studio_drive
from cars.spec import read_manifest

asset = "W09_44"
info = read_manifest()[asset]
stage = Usd.Stage.CreateNew("inspection.usda")
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
stage.SetFramesPerSecond(50)
stage.SetTimeCodesPerSecond(50)
stage.SetStartTimeCode(0)
stage.SetEndTimeCode(50)
root = UsdGeom.Xform.Define(stage, "/World/Entry44")
root.GetPrim().GetReferences().AddReference("./cars/" + info["usd"])
rig = CarRig(stage, root.GetPath(), asset).tires("wet")
studio_drive(rig)
stage.GetRootLayer().Save()
```

Keep each reference non-instanceable. Author chassis translation and orientation on the enclosing transform, not on each wheel. The local frame is right-handed in meters, +X forward, +Y left, +Z up. Its origin is the ground below the rear axle midpoint. The legacy front-axle coordinates were shifted once during conversion. The physics body frame lies at `[1.70, 0, 0.290]` from this origin in car axes. From a physics body position subtract the rotated offset once; if you already have `asset_pos`, use it directly.

For a solver-driven shot, bind once, select the tires once, then replace the preview call above with the following operation per sample. The reader `setup.newton_link.api.LinkageCache` consumes cached arrays without importing a solver. A time code is a stage frame coordinate, while the lookup time is in solver seconds; account for the shot's time origin.

```python
rig.drive(timecode, spin, wheel_steer, compression,
          cockpit=column_angle, drs=open_fraction,
          links=cache.sample(seconds, car=asset))
```

- Supply four-element arrays in `FL, FR, RL, RR` order. Spin is continuous, unwrapped radians about local +Y. Steering is left-positive in radians. Compression is positive upward in meters. The cockpit angle is in radians and DRS maps 0-1 to 0 through −0.385 rad about +Y.
- A Newton sample supplies the final upright pose and rods in the car frame. Quaternion arrays use XYZW order. Do not add steering, jounce or camber a second time. Omitting `links` uses an inspection-only geometric closure, not a dynamics simulation.
- The upright carries a statically cambered axle. Caliper, duct and upright extension stay with the axle; only the rim, tire, hub and brake disc descend from `Spin`. The extension is geometry inside the non-spinning brake-duct assembly, not an independently animated hinge.
- Each corner has six rigid members: four wishbone legs, front pushrod or rear pullrod, and front track rod or rear toe link. Their transforms originate at the inboard pivots. Only leads, telescoping shafts, sleeve fabric and the DRS actuator adjust length. Gloved hands move with the steering assembly. The neutral cockpit insert has an opaque, reflective visor.
- `Proxies/Chassis` is the hidden collision guide. The four `WheelQuery` cylinders are hidden, non-colliding guides, not extra rigid tires. The rig does not feed forces back to the vehicle solver.

## Studio and validation

Each entry has `studio.usda` for dry paint, `studio_wet.usda` for the same pose with intermediates, and `studio_gray.usda` for neutral shape review. The car is at `/Studio/Car`. Frames 0-50 at 50 fps exercise steering, compression, spin, cockpit and DRS under a moving strip. The flap is fully open at 25 and closed at 0 and 50. Use fixed cameras under `/Studio/Cameras/` for motion. Use `/Studio/Cameras/Review` at the following integer frames for static inspection:

| Frames | Camera names, in order |
|---|---|
| 50-54 | `Front`, `Rear`, `Corner`, `Wheel`, `DRS` |
| 55-60 | `OrthoFront`, `OrthoRear`, `OrthoLeft`, `OrthoRight`, `OrthoTop`, `OrthoBottom` |

The CPU model capture (`carmodel01`) reopened the 12 crates and checked face counts, indices, finite points, normals, UVs, direct materials and relative images. The control build (`carrig01`) and combined reopen (`carverify01`) generated `cars/rig_test.usdc` and `cars/verification.json` in the built archive. The latter includes the actual per-entry mesh totals and the following measurements:

- Four referenced cars, both tire selections, 51 preview times per car and 4,896 rigid link samples. Maximum tip-to-upright discrepancy was 1.91 × 10⁻¹¹ m in this geometric fixture; the stationary and spinning subgroups had zero relative transform drift. This is not a Newton solver residual.
- At rest the lowest transformed tire vertices lay 0.00722-0.24671 mm above the ground; conservative rotated bounding boxes are not contact points. Wet central tread channels measured 4.3052-4.3142 mm from block to channel. Each visor's material opacity was 1.

A separate integration test used the actual returned W09 control layer, the PhysX and Newton demo caches and empty static component trees reconstructed from the inventory. This isolates coordinate conversion without downloading the meshes. Both tire selections passed at all 1,080 timestamps (25,920 rod samples per selection). Peak hub disagreement was below 0.00010 mm, and the largest tip-to-upright gap was 0.08995 mm. The local OpenUSD 26.5 results are in `demo-links-dry.json` and `demo-links-wet.json`. This check is neither a four-car race solve nor an image test.

```bash
for tire in dry wet; do
    "$PYTHON" cars/check_links.py --control-only --tires "$tire" \
        --links setup/records/linksdemo01/demo_links.npz \
        --physics setup/records/physdemo01/demo.npz
done
```

The control-only mode needs the corresponding small captures in `setup/records/carmodel01` and `setup/records/carrig01`. With full models present, replace `--control-only` with `--directory cars` and pass compatible four-corner linkage and physics caches. Use `--step N` to sample every Nth solver time and the final sample.

## What is estimated

See `SOURCES.md` for the evidence and uncertainties behind the designs. All four use a shared donor wheelbase of 3.725 m, front/rear tracks of 1.628/1.544 m, and common estimated suspension, body reference, rake and overhang conventions to preserve the shot and mechanical interfaces. These are not chassis-specific factory measurements. Team-specific features are procedural reconstructions, not scans. The precise wing revisions, unseen details and small marks have lower confidence than the visible color layouts and principal shapes.

The nominal tread widths are 305/405 mm, estimated inflated sections 372/456 mm, and nominal unloaded diameters 670 mm for slicks or 675 mm for intermediates. The shared front/rear loaded support radii are 327.410/326.835 mm, with mirrored 3.4°/1.8° static camber. A rounded rotationally symmetric support envelope prevents a baked flat patch revolving around the hub. This does not simulate elastic tire deformation or determine wet grip.

For source edits, `model.cpp` groups and configures body, wing, cockpit, insert and artwork from the original builders. `corners.cpp` splits the corner geometry and builds the alternate tread. `spec.py` reads the nominal hard points in `apex/wheels.cpp` and each `source.json`; after a deliberate specification change regenerate with `"$PYTHON" cars/spec.py` and rebuild dependent stages and caches together. The incremental builder rejects a mismatched manifest.
