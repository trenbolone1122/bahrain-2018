# Dry incident layer

## Smoke modes after the OVRTX review

Keep the original dry `incidents.usdc` reference for sparks. Do not run the
original smoke cards alone for production: `fullcheck01` showed a hard black
stack at 590 and 640. In the projection-only fixture below, up to 80 card
faces overlap at 640. About 90% of pixels under 16 or more cards were
near-black (8-bit luma ≤10) in that OVRTX frame. Multiple card intersections
are implicated; the render does not isolate the exact transparency failure.

- `off`: put `SmokeOff.usda` first in the dry sublayer stack. This 367-byte
  switch deactivates only `Lockup31FL`, `Looks/Smoke` and `SmokeLite` under
  `/World/Incidents`. It works with or without the replacement. Both
  `Skids` and `Traffic` remain in the original layer.
- `thin`: put `SmokeLite.usdc` first instead. It suppresses the original
  cards and shader itself. It does not depend on the mask, a texture file
  or external geometry. Do not also layer `SmokeOff.usda` unless turning
  every smoke representation off.
- `baseline`: no overlay. Keep this mode for diagnostic comparisons only.
  Never apply a smoke overlay in the wet scene.

Generate the new layer once per fresh output path using NumPy and USD:

```sh
python -B replay/r01/incidents/smoke_lite.py /work/replay/r01/incidents/incidents.usdc \
  --out /path/to/fresh/job/SmokeLite.usdc
```

`smoke_lite.build(source, out)` reads the original 130 puff trajectories
and integrated cross sections from the animated quadrilateral corners.
Their motion already includes the #14 wake. Sparse opaque, rough diffuse
triangles sample each 3D Gaussian; transparent gaps are actual empty space.
Three deterministic template meshes have age-relative time samples shared
by internal references. Positions and scales vary per puff. A conservative
42% nominal area factor and a smooth tail-off between ages 36 and 94 frames
reduce the lingering haze. This is an approximate scattering model, not a
volume solver. It authors no opacity, emission, lighting or camera changes.
The latest puff is gone by 695. Reopen checks verify timings, bindings,
spark branches and the stronger smoke-off switch.

For local CPU-only QA, with the original Apex sources, projection cache,
camera records, g++, NumPy, Pillow, OpenCV and USD available:

```sh
TMPDIR="$PWD/replay/r01/incidents" python -B replay/r01/incidents/test_smoke_lite.py \
  --records /dev/shm/bh-look-qa/records/fullcheck01-0
```

Omit `--records` if the OVRTX comparison JPEGs are unavailable. This test
uses the measured body poses and estimated FL support and velocity to make
an in-memory fixture, not the authoritative race cache. It compares spark
points before and after composition and projects both smoke models through
the shot camera. It does not render, predict the final pixel brightness,
write images or submit a job. Check actual OVRTX frames 526, 590 and 640
before accepting the thin variant. Use `off` if it shows noise or flicker.

## Original incident source

Reference the identity Xform `/World/Incidents` from `incidents.usdc` at the
same path in the dry root only. Keep `incidents.smoke.png` beside it. Do
not put it in the shared motion layer or either wet reference. Axes and
units are the assembled scene's original world metres, +Z up, 0-1093 at
50 frames and time codes per second. There are no camera, lighting, sky,
exposure, track or vehicle edits.

The production files are in `/work/replay/r01/incidents/` on the shared
`bahrain-ovrtx-work` volume. Add these options to the existing
`replay/r01/compose.py` invocation:

```sh
--traffic /work/replay/r01/traffic/Traffic.usda \
--incidents /work/replay/r01/incidents/incidents.usdc
```

This particular build includes #10 and #20. If the background traffic is
omitted, suppress `/World/Incidents/Traffic` in the dry root, or regenerate
without `--with-traffic`. The independent `Skids` and `Lockup31FL` children
are for the focal cars. Omit the entire incident reference to roll back.

## What the layer represents

- `capture.cpp` calls the actual `apex/bh_sparks.cpp` live burst table,
  `eachSpark` and `Spark::path` with the measured 120 Hz PhysX front axle,
  velocity and yaw for #31, #27 and #44. The table has no #14 burst.
  Optional #10/#20 use the same `bh::pose` and `bh::active` as the traffic
  builder. The original onboard-only front-end splashes are excluded.
- `cloud.cpp` calls `apex/bh_smoke.cpp`'s native `cloud(t)`. The source
  identifies #31 front left, starts heating at live frame 574.6, reaches
  the full emission rate at 577.5 and stops at 601. #14 passes through
  and advects the existing cloud; it is not a smoke source. The smoke
  origin uses the measured #31 FL hub XY on the original graded ground,
  not the previous wheel query or a second track-width offset.
- The cue attribution and timing are an authored reconstruction. The
  input video shows the pale wisp on the pink car at frame 580 and the
  orange car entering the cloud around 593-614. Nothing here makes the
  PhysX wheel stop, applies a new force or claims simulated slip proves
  a lock. The reference images are not used as textures.
- The native shutter-integrated streaks and old film smoke pass are
  intentionally not used. A fixed deterministic subset of trajectories
  becomes tiny emissive octahedra. Two collapsed samples separate recycled
  mesh slots. True exposure edges and centres, plus dedicated cut guards,
  let OVRTX provide the only motion blur. No light prim is authored.
- The original diagnostic smoke is a world-space scattering approximation.
  Three soft, unlit-by-emission opacity footprints per puff approximate
  its evolving optical depth and size. Their normals are fixed in world
  space; the cars and track can occlude them. The residual cloud disappears
  exactly at the cut into the exit shot, before the f720 shutter opens.

## Reproduce and audit

Run from the project root with g++17 and the standalone USD environment in
`setup/roots.txt` and `setup/usd.txt`. Use a fresh destination. The only
dependency from the water work is the generic fixed-mesh slot allocator
in `setup/warpfx/mesh.py`; generation needs neither Warp nor the spray cache.

```sh
python -B replay/r01/incidents/author.py --physics /work/jobs/physfit02/race.npz \
  --with-traffic --probe --out /tmp/check_incidents/probe.usdc
python -B replay/r01/incidents/author.py --physics /work/jobs/physfit02/race.npz \
  --with-traffic --out /tmp/new_incidents/incidents.usdc
python -B replay/r01/incidents/author.py --verify-only \
  --out /work/replay/r01/incidents/incidents.usdc
```

The committed CPU take `incidents01` passed a three-exposure probe, a
full save/reopen and a separate reopen of the volume copy in USD 25.11.
The receipts are `/work/jobs/incidents01/result.json` and adjacent
`incidents.json` in the incident asset folder, mirrored under
`setup/records/incidents01/`. The layer contains 43 meshes, 22,730 sampled
chip trajectories and 130 puffs. These are geometry counts, not proof
of pixel appearance. For an OVRTX review, compare the wide flashes at
251 and 267, the #20 peak at 410, three focal plumes at 498, smoke at 590
and 625, and the empty shutter at 720. Do not resubmit the completed job.
