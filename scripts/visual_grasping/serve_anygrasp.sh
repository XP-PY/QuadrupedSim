#!/usr/bin/env bash
set -euo pipefail

# Keep ROS extensions out of the SDK interpreter.
unset PYTHONPATH
workspace=${SHARED_ROOT:-$(dirname "$PWD")}
runtime=${ANYGRASP_RUNTIME_DIR:-"$workspace/.cache/quadrupedsim/anygrasp"}
sdk=${ANYGRASP_SDK_DIR:-"$runtime/sdk"}
python=${ANYGRASP_PYTHON:-"$runtime/runtime/bin/python"}
model=${ANYGRASP_CHECKPOINT_DIR:-${QUADRUPEDSIM_MODEL_DIR:-"$workspace/.cache/checkpoints/quadrupedsim"}/anygrasp}
if [[ ! -x $python || ! -d "$sdk/grasp_detection" ]]; then
    echo 'Prepare the licensed AnyGrasp SDK or set ANYGRASP_PYTHON and ANYGRASP_SDK_DIR.' >&2
    exit 1
fi
driver_libs=${ANYGRASP_DRIVER_LIBS:-${GRASPGENX_DRIVER_LIBS:-}}
if [[ -n $driver_libs ]]; then
    export LD_LIBRARY_PATH="$driver_libs${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
exec "$python" "$(dirname "$0")/serve_anygrasp.py" \
    --sdk "$sdk" --checkpoint "$model/checkpoint_detection.tar" --port "${ANYGRASP_PORT:-8117}" \
    --width "${ANYGRASP_MAX_WIDTH_M:-0.074}" --height "${ANYGRASP_FINGER_SPAN_M:-0.025}"
