#!/usr/bin/env bash
set -euo pipefail

# Keep ROS Python 3.10 modules out of the model's Python 3.12 process.
unset PYTHONPATH

workspace=${SHARED_ROOT:-$(dirname "$PWD")}
runtime=${SAM3_RUNTIME_DIR:-"$workspace/.cache/quadrupedsim/sam3"}
model=${SAM3_CHECKPOINT_DIR:-"$workspace/.cache/checkpoints/sam3"}
if [ ! -x "$runtime/runtime/bin/python" ] || [ ! -s "$model/sam3.pt" ] ||
    ! "$runtime/runtime/bin/python" -c 'from importlib.util import find_spec; raise SystemExit(find_spec("sam3") is None)'; then
    printf 'Run bash scripts/visual_grasping/setup_sam3.sh first.\n' >&2
    exit 1
fi
if [ -n "${SAM3_DRIVER_LIBS:-}" ]; then
    export LD_LIBRARY_PATH="$SAM3_DRIVER_LIBS${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
exec "$runtime/runtime/bin/python" "$(dirname "$0")/serve_sam3.py" \
    --checkpoint "$model/sam3.pt" --port "${SAM3_PORT:-5557}" --device "${SAM3_DEVICE:-cuda}"
