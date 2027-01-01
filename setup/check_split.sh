#!/usr/bin/env bash
# Example for four isolated workers sharing the same mounted filesystem.
# Invoke one lane per machine with exactly one visible RTX PRO 6000 per worker.
set -euo pipefail
cd "$(dirname "$0")/.."
export BH_ENVS=${BH_ENVS:-"$PWD/.envs"}
export NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED=1
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
dest=${1:?Provide a new output directory shared across the four workers.}
lane=${2:?Use worker index 0, 1, 2 or 3; join runs after all four processes exit.}
mkdir -p "$dest"
case "$lane" in
  0|1|2|3)
    "$BH_ENVS/rtx/bin/python" setup/renderer/shard.py render \
      --stage setup/rig_check/rig.usdc --out "$dest/worker-$lane" --return-dir "$dest/frames-$lane" \
      --lane "$lane" --count 4 --start 85 --end 134 --spp 16 ;;
  join)
    "$BH_ENVS/usd/bin/python" setup/renderer/shard.py join \
      --prefix "$dest/frames" --out "$dest/joined" --count 4 --start 85 --end 134
    ffmpeg -nostdin -hide_banner -loglevel error -xerror -framerate 50 -start_number 85 \
      -i "$dest/joined/%06d.jpg" -frames:v 50 -vf 'scale=out_color_matrix=bt709:out_range=tv,format=yuv420p' \
      -c:v libx264 -crf 12 -preset fast -color_primaries bt709 -colorspace bt709 -color_trc bt709 \
      -movflags +faststart "$dest/bench-motion.mp4"
    ffmpeg -nostdin -v error -xerror -i "$dest/bench-motion.mp4" -f null -
    ffprobe -v error -count_frames -select_streams v -show_entries stream=width,height,avg_frame_rate,nb_read_frames \
      -of json "$dest/bench-motion.mp4" ;;
  *) echo "Use a worker number (0-3) or join" >&2; exit 2 ;;
esac
