#!/usr/bin/env bash
# Build the official RGB-D tracker for the FoundationPose worker.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
root=${TRACKING_RUNTIME_DIR:-"${SHARED_ROOT:-$(dirname "$PWD")}/.cache/quadrupedsim/tracking"}
revision=f02106186a1e756450226b3b793e309506817c58
python="$root/foundationpose/bin/python"
if [[ ! -x "$python" ]]; then
    echo "Run setup_tracking.sh foundationpose first." >&2
    exit 1
fi
if [[ ! -d "$root/M3T" ]]; then
    stage=$(mktemp -d "$root/.m3t-XXXXXXXX")
    trap 'rm -r -- "$stage"' EXIT
    curl -fsSL --retry 4 "https://codeload.github.com/DLR-RM/3DObjectTracking/tar.gz/$revision" -o "$stage/source.tar.gz"
    tar -xzf "$stage/source.tar.gz" --strip-components=1 -C "$stage" "3DObjectTracking-$revision/M3T"
    echo "$revision" > "$stage/M3T/.revision"
    mv "$stage/M3T" "$root/"
fi
if [[ $(cat "$root/M3T/.revision" 2>/dev/null || true) != "$revision" ]]; then
    echo "Unexpected M3T source version. Use a fresh TRACKING_RUNTIME_DIR." >&2
    exit 1
fi
unset PYTHONPATH
cmake -S "$here/m3t" -B "$root/m3t-build" -DCMAKE_BUILD_TYPE=Release \
    -DM3T_SOURCE="$root/M3T" -DPYTHON_EXECUTABLE="$python" -Dpybind11_DIR="$("$python" -m pybind11 --cmakedir)"
cmake --build "$root/m3t-build" -j "${MAX_JOBS:-4}"
