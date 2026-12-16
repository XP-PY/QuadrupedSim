#!/usr/bin/env bash
# Build a standalone editor without modifying the ROS or GPU environments.
set -euo pipefail
cd "$(dirname -- "${BASH_SOURCE[0]}")/../.."
runtime=${GRASP_EDITOR_RUNTIME:-"${SHARED_ROOT:-$(dirname "$PWD")}/.cache/quadrupedsim/grasp_editor"}
editor=src/visual_grasping/grasp_editor
export PATH="$runtime/node/bin:$PATH"
if ! command -v npm >/dev/null || ! node -e 'process.exit(Number(process.versions.node.split(".")[0]) < 20 ? 1 : 0)'; then
    echo "Install Node.js 20 or 22 with npm before building Grasp Editor." >&2
    exit 1
fi
python=${PYTHON:-python3}
if command -v uv >/dev/null; then
    if [[ ! -x "$runtime/venv/bin/python" ]]; then
        uv venv --python "$python" "$runtime/venv"
    fi
    uv pip install --python "$runtime/venv/bin/python" -r "$editor/requirements.txt"
else
    "$python" -m venv "$runtime/venv"
    "$runtime/venv/bin/python" -m pip install -r "$editor/requirements.txt"
fi
cd "$editor/web"
npm ci --no-fund --no-audit
npm run build
