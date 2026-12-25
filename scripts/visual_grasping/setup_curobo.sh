#!/usr/bin/env bash
# Keep CUDA dependencies separate from ROS and vision model interpreters.
set -euo pipefail
unset PYTHONPATH PYTHONHOME LD_LIBRARY_PATH

workspace=${SHARED_ROOT:-$(dirname "$PWD")}
root=${CUROBO_RUNTIME_DIR:-"$workspace/.cache/quadrupedsim/curobo"}
source_dir="$root/curobo-0.9.0"
python="$root/runtime312/bin/python"
revision=42498cf4e7d0d6fbd4ef9fbcec1243c00c888a83
mkdir -p "$root"
if [[ ! -s "$source_dir/pyproject.toml" ]]; then
    staging=$(mktemp -d "$root/.source.XXXXXXXX")
    trap 'rm -rf -- "$staging"' EXIT
    curl -fsSL --retry 3 --connect-timeout 15 --max-time 1800 \
        -o "$staging/source.tar.gz" https://codeload.github.com/NVlabs/curobo/tar.gz/refs/tags/v0.9.0
    tar -xzf "$staging/source.tar.gz" -C "$staging"
    # Drain the archive after reading its Git header so gzip can exit normally.
    if [[ $(gzip -dc "$staging/source.tar.gz" | { git get-tar-commit-id; cat >/dev/null; }) != "$revision" ]]; then
        echo "Unexpected cuRobo revision." >&2
        exit 1
    fi
    mv -T "$staging/curobo-0.9.0" "$source_dir"
fi
if [[ ! -x "$python" ]]; then
    uv venv --python 3.12 "$root/runtime312"
fi
uv pip install --python "$python" --torch-backend=cu128 \
    'torch==2.11.0+cu128' 'setuptools==81.0.0' 'setuptools_scm==9.2.2' wheel
SETUPTOOLS_SCM_PRETEND_VERSION=0.9.0 uv pip install --python "$python" --no-build-isolation \
    -e "${source_dir}[cu12]" 'numpy==2.2.6' 'warp-lang==1.19.0' 'yourdfpy==0.0.60' \
    'trimesh==5.2.6' 'cuda-core==1.3.1'
uv pip check --python "$python"
"$python" - <<'PY'
from importlib.metadata import version

import torch
from curobo.inverse_kinematics import InverseKinematics
from curobo.trajectory_optimizer import TrajectoryOptimizer
from curobo.robot_builder import RobotBuilder

if not torch.cuda.is_available() or version("nvidia-curobo") != "0.9.0":
    raise RuntimeError("Expected cuRobo 0.9.0 with a CUDA device.")
print(f"cuRobo ready on {torch.cuda.get_device_name()}.")
PY
