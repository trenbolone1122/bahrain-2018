#!/usr/bin/env bash
# Build-time data only. Do not install a driver or ship the binary in the project.
set -euo pipefail
test "${BH_NVIDIA_AUTHORIZED:-0}" = 1
pkg=libnvidia-gl_620.70.10-1ubuntu1_amd64.deb
digest=e3c5e501e413a4f960c79be433b13e1e8172a0210b40668e173f81c50b5e6400
url="https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64/$pkg"
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
cd "$tmp"
curl -fsSL --retry 2 --max-time 300 "$url" -o "$pkg"
echo "$digest  $pkg" | sha256sum -c -
dpkg-deb -x "$pkg" extract
data=extract/usr/share/nvidia/nvoptix.bin
if [[ ! -s "$data" ]]; then
    find extract -iname '*optix*'
    exit 1
fi
install -D -m 0444 "$data" /usr/share/nvidia/nvoptix.bin
sha256sum /usr/share/nvidia/nvoptix.bin
