#!/bin/sh
# Rebuilds assets/road.ppm from the CC0 scan. Run from apex/. Needs curl, ImageMagick and g++.
set -eu
tmp=${ROAD_TMP:-build/road}
scan=asphalt_pit_lane_diff_4k.png
mkdir -p "$tmp" assets
[ -f "$tmp/$scan" ] || curl -fsS -A "apex-film/1.0 (OptiX road texture)" -o "$tmp/$scan" \
  "https://dl.polyhaven.org/file/ph-assets/Textures/png/4k/asphalt_pit_lane/$scan"
echo "765d58868195163203c2e9056bc39360  $tmp/$scan" | md5sum -c -
convert "$tmp/$scan" -depth 16 "$tmp/scan16.ppm"
g++ -O3 -march=native -std=c++17 -Wall -Wextra surfaces/road_synth.cpp -o "$tmp/road_synth"
"$tmp/road_synth" "$tmp/scan16.ppm" assets/road.ppm "$@"
rm -f "$tmp/scan16.ppm"
