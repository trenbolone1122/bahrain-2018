#!/usr/bin/env bash
# Run in a clean directory on the licensed Linux RTX host. Do not use sudo.
set -euo pipefail
cd "$(dirname "$0")/.."
export BH_ENVS=${BH_ENVS:-"$PWD/.envs"}
export NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED=1
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=4 PYTHONDONTWRITEBYTECODE=1
export BH_JOB="$PWD/checks/${1:-$(date -u +%Y%m%dT%H%M%SZ)}"
export BH_OUT="$BH_JOB/validation"
if test -e "$BH_JOB"; then echo "Choose a new check name: $BH_JOB" >&2; exit 2; fi
mkdir -p "$BH_OUT"
U="$BH_ENVS/usd/bin/python"
S="$BH_ENVS/sim/bin/python"
R="$BH_ENVS/rtx/bin/python"
N="$BH_ENVS/joint/bin/python"
for exe in "$U" "$S" "$R" "$N"; do test -x "$exe" || { echo "Missing $exe" >&2; exit 3; }; done
test -s /usr/share/nvidia/nvoptix.bin || { echo "Mount driver-matched OptiX data in this container first." >&2; exit 4; }
nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv
vulkaninfo --summary
nvcc -std=c++17 -arch=sm_120 setup/camera_math.cu -lcublas -o "$BH_JOB/check_cublas"
"$BH_JOB/check_cublas"
"$U" setup/bridge/smoke.py
"$U" setup/renderer/test_ovrender.py
"$S" setup/physx/run.py smoke --out "$BH_JOB/demo.npz"
"$S" setup/physx/run.py sphere --device cuda --out "$BH_JOB/sphere_cuda.npz"
"$S" setup/warpfx/smoke.py --device cuda:0 --out "$BH_OUT/warp.json"
"$N" -m newton.examples.basic.example_basic_joints --solver xpbd --viewer null --device cuda:0 --num-frames 100 --test
"$N" setup/bench_link.py --source "$BH_JOB/demo.npz" --out "$BH_JOB/bench.npz" --device cuda:0
"$S" setup/warpfx/spray.py "$BH_JOB/demo.npz" --demo --device cuda:0 --out "$BH_JOB/fx"
"$U" setup/warpfx/mesh.py "$BH_JOB/fx/droplets.npz" --out "$BH_JOB/fx/spray.usdc"
"$U" setup/demo.py --cache "$BH_JOB/demo.npz" --spray "$BH_JOB/fx/spray.usdc" \
    --linkage "$BH_JOB/bench.npz" --out "$BH_JOB/rig.usdc" --start 1.7 --stop 2.68
"$R" setup/validate_pt.py
"$R" setup/renderer/ovrender.py render --stage "$BH_JOB/rig.usdc" --out "$BH_JOB/rig" \
    --frames 100,101,102,110,119,120 --width 1920 --height 1080 --fps 50 \
    --spp 16 --spi 16 --shutter .0095 --subframes 3 --denoise --cache /tmp/bh-shaders
echo "Check outputs: $BH_JOB"
