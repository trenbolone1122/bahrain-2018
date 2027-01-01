#!/usr/bin/env bash
# From bahrain-2018: PYTHON=/path/to/usd/python bash cars/build.sh [ID ...]
# --model-only writes the expensive static geometry. --rig-only reuses it.
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONDONTWRITEBYTECODE=1
export OPENBLAS_NUM_THREADS=1
export PXR_WORK_THREAD_LIMIT="${PXR_WORK_THREAD_LIMIT:-8}"
export PYTHON="${PYTHON:-python3}"
unset WHEEL_Z
case " $* " in
    *" --rig-only "*|*" --studio-only "*|*" --help "*) ;;
    *) make -j"${CARS_JOBS:-4}" -f cars/Makefile ;;
esac
"$PYTHON" -u cars/build.py "$@"
