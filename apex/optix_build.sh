#!/usr/bin/env bash
# Builds the renderer core: build/optix_device.optixir and build/optix_main.o. No GPU is needed to build.
#   bash optix_build.sh            full build
#   APEX_SER=1 bash optix_build.sh enable shader execution reordering (RTX 40 class and newer)
# Overrides: NVCC, CUDA_INCLUDE, OPTIX_INCLUDE, OIDN_INCLUDE, CXX, OUT
set -euo pipefail
cd "$(dirname "$0")"

OUT=${OUT:-build}
CXX=${CXX:-g++}
OPTIX_INCLUDE=${OPTIX_INCLUDE:-../optix-dev/include}
OIDN_INCLUDE=${OIDN_INCLUDE:-../oidn/include}
if [[ -z "${NVCC:-}" ]]; then
    for candidate in /usr/local/cuda/bin/nvcc "$(command -v nvcc || true)"; do
        [[ -x "$candidate" ]] && NVCC=$candidate && break
    done
fi
[[ -x "${NVCC:-}" ]] || { echo "nvcc not found; set NVCC=/path/to/nvcc" >&2; exit 1; }
CUDA_INCLUDE=${CUDA_INCLUDE:-$(dirname "$(dirname "$NVCC")")/include}
[[ -f "$OPTIX_INCLUDE/optix.h" ]] || { echo "optix.h not found in $OPTIX_INCLUDE; set OPTIX_INCLUDE" >&2; exit 1; }
[[ -f "$OIDN_INCLUDE/OpenImageDenoise/oidn.h" ]] || { echo "oidn.h not found in $OIDN_INCLUDE; set OIDN_INCLUDE" >&2; exit 1; }
mkdir -p "$OUT"

# glibc 2.42 declares rsqrt/rsqrtf, which clash with CUDA's own declarations. Rename glibc's while math.h is read.
SHIM=()
if printf '#include <features.h>\n#if __GLIBC_PREREQ(2,42)\nyes\n#endif\n' | "$CXX" -E -P -x c++ - | grep -q yes; then
    mkdir -p "$OUT/optix_shim"
    {
        echo '#pragma once'
        echo '#define rsqrt glibc_rsqrt_'
        for suffix in '' f l f32 f64 f128 f32x f64x; do echo "#define __DECL_SIMD_glibc_rsqrt_$suffix"; done
        echo '#include_next <math.h>'
        echo '#undef rsqrt'
    } > "$OUT/optix_shim/math.h"
    SHIM=(-I"$OUT/optix_shim")
fi

"$NVCC" -optix-ir -std=c++17 -O3 --use_fast_math -m64 -Wno-deprecated-declarations --allow-unsupported-compiler \
    -DAPEX_SER="${APEX_SER:-0}" "${SHIM[@]}" -I"$OPTIX_INCLUDE" -I. \
    optix_device.cu -o "$OUT/optix_device.optixir"
"$CXX" -std=c++17 -O3 -Wall -Wextra -I"$OPTIX_INCLUDE" -I"$OIDN_INCLUDE" -isystem "$CUDA_INCLUDE" -I. \
    -c optix_main.cpp -o "$OUT/optix_main.o"
ls -la "$OUT/optix_device.optixir" "$OUT/optix_main.o"
