# Optional background field

This layer restores ten numbered background cars from the supplied reconstruction
source. They follow the **kinematic** race paths in `apex/bh_motion.cpp`. They are
not a second PhysX simulation, Newton solve, additional Warp spray emitters, or a
source of measured telemetry. The four principal cars remain separate.

## Compose

Keep the folder intact. Use `--traffic replay/r01/traffic/Traffic.usda` with
`replay/r01/compose.py`, or add a relative reference to `/World/Traffic` in that
file at the same prim path in the shot. The layer's default prim is `/World`;
referencing the whole default prim at `/World/Traffic` would add an extra level.
The parent is an identity Xform, in metres, Z up, 50 fps and 50 time codes/s,
frames 0-1093. Do not rebase the field or apply a second chassis offset.

Select `weather=dry` (default) or `weather=wet` on `/World/Traffic`. The former
uses yellow Soft tires for 9, 18, 35 and 11, red Supersoft for the others; the
latter references green intermediates with cut channels. Both choices use the
same motion. Lighting comes from the shot, not from this layer. Geometry, local
materials and relative texture paths live inside the `Car_<number>` branches.
The bodywork is the full numbered rival build with neutral helmet shells and
opaque visors. No shot footage, low-detail substitutes, driver portraits,
stand-in lights or pre-rendered car images are used.

## Source and timing

- `emit.cpp` calls the existing body and corner partitioners. `model.usdc`
  contains the common fixed and moving assemblies; `dry.usdc` and `wet.usdc`
  contain mutually exclusive tire sets. `motion.usdc` supplies the transforms
  and source visibility gate. `Traffic.usda` collects the relative references.
- `pose.cpp` evaluates `bh::pose`, `bh::onRoad`, `bh::active` and the original
  `WHEELS::Corner` convention. For a sprung front-frame transform `[R|p]`, the
  rear-ground asset origin is `p - R @ [3.725, 0, 0]` in metres, applied once.
  The projected front axle used for effects is distinct from this sprung origin.
- Each upright contains the steering and signed camber. The rim, disc, hub and
  tire receive continuous double-precision Y rotation in degrees. Calipers and
  ducts follow the upright without spin. Support uses the actual meshed radial
  profiles for both tire choices and the local source-road tangent at each hub.
  This is not a collision-query measurement. The six links and services per
  corner fit their changing endpoint pairs with an axial scale and a rotation,
  not a second suspension force. The source background DRS stays closed.
- `compose.Clock` maps the 120 Hz race clock to exposed shot spans, shutter
  edges and both sides of cuts at 306, 492, 720 and 960. Visibility is held
  across each exposure according to the original active gate at frame center.
  The physical four-car cache is opened read-only for its IDs, time and digest.

## Effects data

Load `traffic.npz` using `numpy.load(path, allow_pickle=False)`. Its `time` axis
contains 2,719 samples at 120 Hz from −4 to +18.65 race seconds, including pre-roll.
Column order is the `car` vector: 10, 20, 28, 55, 9, 18, 8, 2, 35, 11. Index by
number rather than assuming the principal-car order.

| Channel | Shape | Units and meaning |
| --- | --- | --- |
| `front` | N × 10 × 3 | Ground-projected front axle XYZ, m |
| `matrix` | N × 10 × 3 × 4 | Sprung front frame, column-vector local-to-world |
| `active` | N × 10 | Boolean source visibility gate, not a frustum cull |
| `yaw`, `speed` | N × 10 | Heading in rad, planar speed in m/s |
| `steer`, `road_steer` | N × 10, N × 10 × 2 | Column and front wheel angles in rad |
| `spin` | N × 10 × 4 | Unwrapped rad, FL FR RL RR |

## Rebuild and check

From the project root with the standalone USD environment active, use a new
output directory with sufficient scratch space. Do not put the build output
over this source directory or replace a committed field.

```sh
make -j8 -f replay/r01/traffic/Makefile
python -B replay/r01/traffic/author.py build --physics "$RACE_NPZ" --out "$NEW_FIELD"
python -B replay/r01/traffic/author.py verify --physics "$RACE_NPZ" --out "$NEW_FIELD"
```

The first full car must reopen in both weather states before conversion
continues. The separate verification process then reopens the complete root,
compares all native effects samples to the C++ source, and checks composed
geometry, material bindings, visibility, frame centers, axle transforms, spin,
link endpoints and tire selection. `manifest.json` records source digests and
per-car counts; `verify.json` records the aggregate checks. These are USD and
motion checks, not a rendered-image match.

## Recorded CPU conversion

The single `traffic01` call completed the build, commit and independent reopen
in 201.04 s on 8 vCPUs with 32,768 MiB requested memory. The toolchain was
GCC 13.3.0, OpenUSD 25.11, NumPy 2.2.6 and SciPy 1.15.3. The volume is
`bahrain-ovrtx-work`; its mounted entry point is
`/work/replay/r01/traffic/Traffic.usda`, with `result.json` in the same directory.
The local receipt is `traffic01.json` in the run directory.

| Reopened variant | Triangles | Meshes | Distinct bound material paths |
| --- | ---: | ---: | ---: |
| Dry | 58,413,278 | 4,598 | 1,937 |
| Wet | 57,962,638 | 4,358 | 1,737 |

Totals describe the ten-car composition before per-frame visibility and
occlusion. All 2,637 exposed motion keys per car were checked against the
compiled pose stream. Maximum sprung front-anchor discrepancy was 6.87 nm
at keys and 0.651 mm at the 1,094 frame centers. The largest difference
between the two tire support envelopes at a shared hub was 0.2455 mm. These
are internal numerical comparisons, not accuracy against the broadcast or a
measurement of the tire-to-mesh gap. No GPU rendering was part of this call.

- Principal cache, unchanged SHA-256: `b042619bc462776bc6583934c7edb4cd128731f8b7f0f931b94bed2a543475ab`
- Background effects cache SHA-256: `a5e433f3fc4a6900d493a02474b271459d79385e03a33f7d8bb8cd0025cf3337`
