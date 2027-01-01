#!/usr/bin/env bash
# CPU-only conversion of an existing set. No renderer, setup or network calls.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
project=$(cd "$here/../../.." && pwd)
work=${TRACK_WORK:-"$here/.build"}
out=${TRACK_OUT:-"$here"}
python=${PYTHON:-python3}
export PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=${OPENBLAS_NUM_THREADS:-1}
export TRACK_CXX=${CXX:-g++}
export TRACK_APEX="$project/apex" TRACK_BRIDGE="$project/setup/bridge" TRACK_OBJECTS="$work/obj"
compile() {
    mkdir -p "$TRACK_OBJECTS"
    local src=("$here/capture.cpp" "$TRACK_APEX"/{scene,bh_track,bh_surface,bh_pit,bh_barrier,bh_stands,bh_sign,bh_env,bh_light,bh_people,bh_motion}.cpp)
    printf '%s\0' "${src[@]}" | xargs -0 -n1 -P "${JOBS:-4}" bash -ec '
        "$TRACK_CXX" -std=c++17 -O2 -pipe -ffp-contract=off -pthread \
            -I"$TRACK_APEX" -I"$TRACK_BRIDGE" -c "$0" \
            -o "$TRACK_OBJECTS/$(basename "$0" .cpp).o"'
    local obj=()
    for f in "${src[@]}"; do obj+=("$TRACK_OBJECTS/$(basename "$f" .cpp).o"); done
    "$TRACK_CXX" -std=c++17 -pthread "${obj[@]}" -o "$work/capture"
}
capture() {
    "$work/capture" "$work/geometry"
}
usd() {
    "$python" -B "$here/author.py" build --archive "$work/geometry" --output "$out"
}
verify() {
    "$python" -B "$here/author.py" verify --output "$out"
}
case "${1:-all}" in
    compile) compile;;
    capture) compile; capture;;
    usd) usd; verify;;
    verify) verify;;
    all) compile; capture; usd; verify;;
    *) echo "Usage: bash replay/r01/track/build.sh [compile|capture|usd|verify|all]" >&2; exit 2;;
esac
