#!/usr/bin/env bash
# Use a separate process, not just a different import order, for each native runtime.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
base=${BH_ENVS:-"$PWD/.envs"}
export NVIDIA_OMNIVERSE_PRODUCT_TELEMETRY_DISABLED=1
for profile in "$@"; do
    case "$profile" in
        rtx|sim|joint) test "${BH_NVIDIA_AUTHORIZED:-0}" = 1 || { echo 'Review and accept the NVIDIA software terms before installing.' >&2; exit 1; };;
        usd) ;;
        *) exit 2;;
    esac
    uv venv --python "${BH_PYTHON:-python3.12}" "$base/$profile"
    UV_HTTP_TIMEOUT=300 uv pip install --no-cache --python "$base/$profile/bin/python" -r "$here/$profile.txt"
    uv pip freeze --python "$base/$profile/bin/python" > "$base/$profile/versions.txt"
done
