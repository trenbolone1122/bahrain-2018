# Car review stages

These are inspection stages, not replay or solver inputs. They reference the unchanged `/Car` at `/Studio/Car` using `./car.usd`; the authored motion is the geometric exercise in `cars/rig.py`. Keep the three studio files with each car's relative dependencies.

| Layer | Contents |
| --- | --- |
| `studio.usda` | Dry tires, moving 6.5 m strip and four fixed banks, neutral cyclorama, 11 fixed views and a cut camera. |
| `studio_wet.usda` | Stronger tire variant selection over the dry stage. Identical lighting, paint and control samples; this isolates the intermediate tires, not a wet track. |
| `studio_gray.usda` | Dry geometry, neutral rough dielectric override stronger than descendant bindings, cyclorama removed and a lower softbox for underside inspection. |

Run from the project root. Use the separate authoring and OVRTX environments described in `setup/STATUS.md`. For a prepared archive, the first command below regenerates just the studio layers; omit it if they already exist. The check is read-only with `--directory` and uses the per-car bounds in `verification.json` when present. Without that flag, it exercises the actual rig API on a temporary control fixture, not the full meshes.

```sh
C=/work/model/cars
U=/env/usd/bin/python
R=/env/rtx/bin/python
"$U" -B cars/build.py --studio-only --directory "$C"
"$U" -B cars/review/check.py --directory "$C"
```

## Capture

All cameras live under `/Studio/Cameras/`. The fixed views keep their poses throughout. At 50 fps, frames 0-49 exercise the rig with two wheel turns and a strip-light cycle. Frame 25 is fully open DRS. From 50 the rig and strip are back at rest. Sample the `Review` camera only on whole frames, with zero shutter and no race timeline. Its 50-60 cut order is below. The front-left and rear-right views are constructed inspections, not recovered historical photograph calibrations.

| Frames | Camera names |
| --- | --- |
| 50, 51 | Front, Rear |
| 52, 53, 54 | Corner, Wheel, DRS |
| 55, 56 | OrthoFront, OrthoRear |
| 57, 58 | OrthoLeft, OrthoRight |
| 59, 60 | OrthoTop, OrthoBottom |

Run only on an authorized, provisioned host. Set `OUT` to a new output directory. Stage scale is metres and all the orthographic views span 6.40 m horizontally. The meter-stage perspective filmback is 0.36 by 0.2025 in [USD camera units](https://nvidia-omniverse.github.io/ovrtx/0.7.0/sensors/cameras/usd_camera_attributes.html); [rectangular softboxes](https://nvidia-omniverse.github.io/ovrtx/0.7.0/lights/rect_light.html) use exposure-normalized intensities. No view-specific lookup table, grading, autoexposure or lens blur is introduced. Check silver, white and reflected strip highlights on an actual render before certifying the lighting.

```sh
: "${OUT:?Set OUT to a new output directory}"
capture() {
    "$R" -u setup/renderer/ovrender.py render --stage "$C/$id/$1.usda" \
      --camera "/Studio/Cameras/$2" --frames "$3" --out "$OUT/$id/$4" \
      --width 1280 --height 720 --fps 50 --shutter 0 --subframes 1 \
      --spp 16 --spi 16 --denoise --ev 0
}
for id in W09_44 MCL33_14 VJM11_31 RS18_27; do
    capture studio Review 50:55 dry
    capture studio_wet Review 53 wet
    capture studio_gray Review 55:61 gray
    capture studio Front 0:50 rig
done
"$U" -B cars/review/sheet.py "$OUT" --out "$OUT/sheets"
```

For a closer rig check use `capture studio Corner 0:50 corner` or `capture studio DRS 0:50 flap` with the desired `id`. If a runtime does not update projection on a cut, use the corresponding fixed camera at that numbered frame with a fresh output path. Keep denoising enabled only on a host that passed the OptiX test. Preserve each render's product, logs and raw review frames.

The sheet command uses Pillow and expects the six neutral OVRTX frames per car, not dry thumbnails. It keeps the frame edges, uses a common scale and rejects mismatched image dimensions. The default tile width is 640 pixels; `--width 1280` preserves every pixel of 1280-wide inputs. Use `--asset W09_44` for a single sheet or `--pattern 'studio01-{index}/gray-{frame:06d}'` for numbered job directories; `index` is zero-based in manifest order. Image extensions are inferred.
