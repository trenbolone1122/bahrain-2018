#!/usr/bin/env bash
# Optional full soundtrack rebuild. Keep the three supplied WAVs intact.
set -euo pipefail
cd "$(dirname "$0")"
export BH_T0=-1.6 OPENBLAS_NUM_THREADS=1 MALLOC_ARENA_MAX=2
cxx=${CXX:-g++}
a=build/audio
mkdir -p build/bin "$a"/{src,wet,stems,mixes}
for file in 141526 477658 519577 556039; do
    ln -sfn "$PWD/apex/sound/assets/$file.mp3" "$a/src/$file.mp3"
done
for file in 462862 563021; do
    ln -sfn "$PWD/apex/sound/assets/$file.mp3" "$a/wet/$file.mp3"
done
"$cxx" -std=c++17 -O2 -DWITH_LENS analysis/bh_audio_state.cpp apex/{bh_motion,bh_camera}.cpp -o build/bin/state
"$cxx" -std=c++17 -O2 analysis/bh_audio_{engine,sampled,v6}.cpp \
    apex/sound/{engine,chassis,acoustics,resonance,telemetry}.cpp -o build/bin/engine
build/bin/state "$a/state"
python3 analysis/bh_audio_timeline.py
python3 analysis/bh_audio_texture.py
if [[ "${1:-}" == controls ]]; then exit 0; fi
for car in 44 31 27 14 10 20 440; do
    start=$BH_T0; mode=far; seed=$((car*100+1))
    if [[ "$car" == 440 ]]; then start=20.9; mode=full; seed=4401; fi
    build/bin/engine "$a/ctl_$car.f32" "$a/shift_$car.txt" "$start" "$seed" \
        apex/sound/assets "$a/stems/$car.i16" "$mode"
done
python3 analysis/bh_audio_mix.py "$a/mixes/bahrain.wav"
python3 analysis/bh_audio_soft.py
python3 rain/bts_audio.py three
python3 making/camera_mix.py
python3 inline/freeze_audio.py
