#!/usr/bin/env bash
# Run the pinned upstream offline tool separately from the CPU-only ROS planner.
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh" --local
original=false
if [[ ${1:-} == --original ]]; then
    original=true
    shift
fi
if [[ $# -lt 2 || $2 != *.pickle ]]; then
    echo "Usage: scripts/d1_max_slam/build_pct_map.sh [--original] INPUT.pcd OUTPUT.pickle [upstream options]" >&2
    exit 2
fi
input="$1"
output="$2"
shift 2
if [[ -e "$output" ]]; then
    echo "Output already exists: $output. Select a new file." >&2
    exit 1
fi
workspace="$D1_SLAM_WS/pct_planner"
builder="$workspace/limx/tomography/scripts/build_tomogram_offline.py"
if [[ $original == true ]]; then
    builder="$(dirname -- "${BASH_SOURCE[0]}")/build_pct_original.py"
    if [[ ! -f $workspace/byangw/tomography/scripts/tomogram.py ]]; then
        echo "Run setup_pct_planner.sh --original --with-tomography first." >&2
        exit 1
    fi
fi
if [[ ! -f "$builder" ]]; then
    echo "Run scripts/d1_max_slam/setup_pct_planner.sh --with-tomography first." >&2
    exit 1
fi
export PYTHONPATH="$workspace/cuda:$workspace/pcd:${PYTHONPATH:-}"
if [[ -d $workspace/cuda/nvidia/cuda_runtime ]]; then
    export CUDA_PATH="$workspace/cuda/nvidia/cuda_runtime"
    export LD_LIBRARY_PATH="$CUDA_PATH/lib:$workspace/cuda/nvidia/cuda_nvrtc/lib:${LD_LIBRARY_PATH:-}"
fi
mkdir -p "$(dirname -- "$output")"
exec python "$builder" "$@" --pcd "$input" --output "$output"
