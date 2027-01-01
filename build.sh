#!/usr/bin/env bash
# Build from the repository root. The two renderer variants must not share object files.
set -euo pipefail
cd "$(dirname "$0")"
if [[ ${1:-} == ovrtx-water ]]; then
    shift
    exec "${PYTHON:-python3}" -B production/water/run.py "$@"
fi
root=$PWD
export CXX=${CXX:-g++}
jobs=${JOBS:-2}
mkdir -p build/bin apex/assets
flags=(-std=c++17 -O3 -ffp-contract=off -pthread)
renderer() (
    variant=$1
    src="$root/build/$variant"
    mkdir -p "$src/build" "$src/wrist_lab"
    cp apex/*.{cpp,h,cuh,cu,sh} "$src/"
    cp apex/wrist_lab/*.h "$src/wrist_lab/"
    if [[ $variant == wet ]]; then cp rain/overlay/* "$src/"; fi
    ln -sfn ../../apex/assets "$src/assets"
    export OPTIX_INCLUDE="${OPTIX_INCLUDE:-$root/optix-dev/include}"
    export OIDN_INCLUDE="${OIDN_INCLUDE:-$root/oidn/include}"
    cd "$src"
    OUT=build bash optix_build.sh
    units=(scene.cpp body.cpp aero.cpp cockpit.cpp wheels.cpp pilot.cpp rival.cpp bh_*.cpp)
    printf '%s\n' "${units[@]}" | xargs -P "$jobs" -n1 bash -ec \
        '"$CXX" -std=c++17 -O3 -ffp-contract=off -pthread -I. -c "$0" -o "build/${0%.cpp}.o"'
    obj=("${units[@]/#/build/}")
    "$CXX" "${obj[@]/%.cpp/.o}" build/optix_main.o -pthread -ldl -o build/bahrain
)
post() {
    "$CXX" "${flags[@]}" merge.cpp -o build/bin/merge
    "$CXX" "${flags[@]}" -DRAIN_GLASS rain/wet_line.cpp -o build/bin/wipe
    "$CXX" "${flags[@]}" inline/edit.cpp -o build/bin/edit
    "$CXX" "${flags[@]}" analysis/wheel.cpp apex/bh_motion.cpp -o build/bin/wheel
    build/bin/wheel > build/wheel.dat
}
rig() (
    mkdir -p build/rig
    units=(apex/{scene,body,aero,wheels,cockpit,bh_motion,bh_camera}.cpp)
    printf '%s\n' "${units[@]}" | xargs -P "$jobs" -n1 bash -ec \
        '"$CXX" -std=c++17 -O3 -march=native -ffp-contract=off -ffunction-sections -fdata-sections -Iapex -c "$0" -o "build/rig/$(basename "$0" .cpp).o"'
    for pass in making inline; do
        "$CXX" "${flags[@]}" -march=native -ffunction-sections -fdata-sections -Iapex -Ianalysis/rigproof \
            "$pass/film_mesh.cpp" build/rig/*.o -Wl,--gc-sections -o "build/bin/$pass"
    done
)
assets() (
    cd apex
    mkdir -p build
    "$CXX" "${flags[@]}" -I. ../analysis/bh_body_bake.cpp -o build/bake
    build/bake
    "$CXX" "${flags[@]}" -march=native greenery_maps.cpp -o build/green
    build/green assets grass
    python3 -c 'from PIL import Image; Image.open("../art/gloves.png").convert("RGB").save("assets/pilot_gloves.ppm")'
    if [[ ! -s assets/road.ppm ]]; then bash surfaces/build_road.sh; fi
    for map in bh_cover_v1 bh_monocoque_v1 body_airbox_v3 pilot_gloves road verge_grass; do
        test -s "assets/$map.ppm" || { echo "Missing $map" >&2; exit 1; }
    done
)
case "${1:-all}" in
    dry|wet) renderer "$1";;
    assets|post|rig) "$1";;
    all) assets; renderer dry; renderer wet; post; rig;;
    *) echo "Usage: bash build.sh ovrtx-water [plan|check|run JOB|collect JOB] | [assets|dry|wet|post|rig|all]" >&2; exit 2;;
esac
