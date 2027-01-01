# Dry cut | Measurement notes

This is a reconstruction, not an official recording or continuous race telemetry. The [input observations](../../setup/targets/withheld.csv) contain manually marked image landmarks. The [camera clock](../../setup/targets/cameras.csv) and [chassis targets](../../setup/targets/chassis.csv) constrain the result. Reference video is not bundled or used as a plate in the final race image.

## Time and position

The simulation spans 2,719 samples at 120 Hz, including pre-roll. The film has 1,061 trackside frames and 439 onboard frames. The replay revisits the same action. Use [edit.csv](../../production/records/edit.csv) to translate output numbers to scene and race time. Do not read frame 1061 as an additional physics tick.

Against the full production vehicle cache, 54 marked car landmarks had median projected error of 25.9 pixels and a maximum of 207.6 pixels at 1920 x 1080. The largest was the right-rear wheel of car 27 at frame 894. These are projected model points. A separate visual check of that frame confirmed the offset. The controller's smaller residuals describe its own target fit, not agreement with the real car positions. The lightweight projection fixture omits detailed wheel pose channels, so its result differs slightly.

## Boundaries

The four dynamic vehicles were solved on CPU. The suspension constraint solve and independent tyre checks ran on CUDA. All dry support probes hit asphalt; no kerb traversal is inferred. Traffic paths, estimated control targets, spark emission windows and the smoke puff sources are authored inputs. Gearing and the steering animation do not imply individually animated downshift finger movements.

The [frame index](../../production/records/frame-index.csv) links output numbers to their linear and camera hashes. The 92 reused images came from the original HDR arrays. The separate primary emitter pass covers 1,120 exposures, including occluded lamps; 861 had visible source pixels. Its contribution is added before lens processing. The final media checks are in [verification.json](../../production/records/verification.json). Wet-weather test data is independent of this edit.
