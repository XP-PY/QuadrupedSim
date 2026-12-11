#!/usr/bin/env bash
# Source this file so the virtual environment and exports apply to the caller.
if [[ ${BASH_SOURCE[0]} == "${0}" ]]; then
    echo "Load the environment with 'source scripts/env.sh'." >&2
    exit 1
fi

QUADRUPEDSIM_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
if [[ ! -f ${QUADRUPEDSIM_ROOT}/.venv/bin/activate ]]; then
    echo "Create a virtual environment from the repository root with 'python3 -m venv .venv'." >&2
    return 1
fi

source "${QUADRUPEDSIM_ROOT}/.venv/bin/activate" || return 1
export QUADRUPEDSIM_ROOT
export MUJOCO_GL=${MUJOCO_GL:-egl}

# Share caches across projects in the workspace and honor existing overrides.
export SHARED_ROOT="${SHARED_ROOT:-$(dirname -- "${QUADRUPEDSIM_ROOT}")}"
export HF_HOME="${HF_HOME:-${SHARED_ROOT}/.cache/huggingface}"
export HF_HUB_CACHE="${HF_HUB_CACHE:-${HF_HOME}/hub}"
export HF_DATASETS_CACHE="${HF_DATASETS_CACHE:-${HF_HOME}/datasets}"
export TORCH_HOME="${TORCH_HOME:-${SHARED_ROOT}/.cache/torch}"
export QUADRUPEDSIM_MODEL_DIR="${QUADRUPEDSIM_MODEL_DIR:-${SHARED_ROOT}/.cache/checkpoints/quadrupedsim}"
