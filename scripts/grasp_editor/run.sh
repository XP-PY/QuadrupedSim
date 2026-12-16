#!/usr/bin/env bash
# Expose the editor only on loopback. Use SSH port forwarding across hosts.
set -euo pipefail
cd "$(dirname -- "${BASH_SOURCE[0]}")/../.."
runtime=${GRASP_EDITOR_RUNTIME:-"${SHARED_ROOT:-$(dirname "$PWD")}/.cache/quadrupedsim/grasp_editor"}
visual_root="$PWD/src/visual_grasping"
if [[ ! -x "$runtime/venv/bin/python" || ! -f "$visual_root/grasp_editor/web/dist/index.html" ]]; then
    echo "Run bash scripts/grasp_editor/setup.sh first." >&2
    exit 1
fi
if [[ ! -f sim/scenes/visual_grasping/nova5_tabletop/multi_object.xml ]]; then
    echo "Build the multi_object scene with scripts/nova5_tabletop/build_scene.py first." >&2
    exit 1
fi
export PYTHONPATH="$visual_root"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
exec "$runtime/venv/bin/python" -m uvicorn grasp_editor.server:app \
    --host 127.0.0.1 --port "${GRASP_EDITOR_PORT:-8020}"
