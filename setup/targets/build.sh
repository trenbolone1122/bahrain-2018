#!/usr/bin/env bash
# From any working directory: bash setup/targets/build.sh [--hz 240] [--out DIR]
set -eu
here="$(cd "$(dirname "$0")" && pwd)"
apex="$here/../../apex"
work="$(mktemp -d "$here/.targets.XXXXXXXX")"
trap 'rm -rf -- "$work"' EXIT
"${CXX:-c++}" -std=c++17 -O2 -pipe -ffp-contract=off -I"$apex" "$here/export.cpp" \
    "$apex/bh_motion.cpp" "$apex/bh_camera.cpp" "$apex/bh_surface.cpp" \
    "$apex/bh_track.cpp" "$apex/scene.cpp" -o "$work/export"
"${PYTHON:-python3}" -B "$here/prepare.py" "$work/export" "$@"
