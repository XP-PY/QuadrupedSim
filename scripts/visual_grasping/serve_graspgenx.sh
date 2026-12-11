#!/usr/bin/env bash
set -euo pipefail

workspace=${SHARED_ROOT:-$(dirname "$PWD")}
runtime=${GRASPGENX_RUNTIME_DIR:-"$workspace/.cache/quadrupedsim/graspgenx"}
export GRASPGENX_CHECKPOINT_DIR=${GRASPGENX_CHECKPOINT_DIR:-${QUADRUPEDSIM_MODEL_DIR:-"$workspace/.cache/checkpoints/quadrupedsim"}/graspgenx}
export GRASPGENX_GRIPPER_CFG_DIR="$runtime/local-gripper"
if [ ! -x "$runtime/runtime/bin/python" ] || [ ! -d "$GRASPGENX_CHECKPOINT_DIR/release" ]; then
    printf 'Run bash scripts/visual_grasping/setup_graspgenx.sh first.\n' >&2
    exit 1
fi
mkdir -p "$GRASPGENX_GRIPPER_CFG_DIR/assets"
# The current gripper's sweep parameters are sent by the client on each request.
if [ -n "${GRASPGENX_DRIVER_LIBS:-}" ]; then
    export LD_LIBRARY_PATH="$GRASPGENX_DRIVER_LIBS${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
export PYTHONPATH="$runtime/pinned-source"
exec "$runtime/runtime/bin/python" "$runtime/pinned-source/client-server/graspgenx_server.py" \
    --config "$GRASPGENX_CHECKPOINT_DIR/release" --assets_dir "$GRASPGENX_GRIPPER_CFG_DIR/assets" \
    --host 127.0.0.1 --port "${GRASPGENX_PORT:-5556}"
