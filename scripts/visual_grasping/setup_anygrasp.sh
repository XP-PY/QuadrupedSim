#!/usr/bin/env bash
# Build only the detection SDK in an independent Python/CUDA environment.
set -eo pipefail
unset PYTHONPATH
workspace=${SHARED_ROOT:-$(dirname "$PWD")}
runtime=${ANYGRASP_RUNTIME_DIR:-"$workspace/.cache/quadrupedsim/anygrasp"}
model=${ANYGRASP_CHECKPOINT_DIR:-${QUADRUPEDSIM_MODEL_DIR:-"$workspace/.cache/checkpoints/quadrupedsim"}/anygrasp}
case ${1:-} in
    --feature-id|'') ;;
    *) echo 'Usage: bash scripts/visual_grasping/setup_anygrasp.sh [--feature-id]' >&2; exit 2 ;;
esac
mkdir -p "$runtime" "$model"
runtime=$(realpath "$runtime")

checkout_revision() {
    local destination="$runtime/$1" url="$2" revision="$3"
    if [[ ! -e $destination ]]; then
        git init -q "$destination"
        git -C "$destination" remote add origin "$url"
    fi
    if ! git -C "$destination" rev-parse --verify HEAD >/dev/null 2>&1; then
        git -C "$destination" fetch --depth 1 origin "$revision"
        git -C "$destination" checkout --detach FETCH_HEAD
    fi
    if [[ $(git -C "$destination" rev-parse HEAD) != "$revision" ]]; then
        echo "Unexpected revision in $destination. Choose a fresh ANYGRASP_RUNTIME_DIR." >&2
        exit 1
    fi
}

checkout_revision sdk https://github.com/graspnet/anygrasp_sdk.git b8eaafc9eca7babd5208e7a5ade3c561060be4c5
if [[ ! -x $runtime/runtime/bin/python ]]; then
    uv venv --python 3.10 "$runtime/runtime"
fi
source "$runtime/runtime/bin/activate"
cd "$runtime/sdk/grasp_detection"
binary=gsnet_versions/gsnet.cpython-310-x86_64-linux-gnu.so
if [[ ! -e gsnet.so ]]; then
    ln -s "$binary" gsnet.so
fi
if [[ ${1:-} == --feature-id ]]; then
    python -c 'from gsnet import get_feature_id; print(get_feature_id())'
    exit 0
fi

export CUDA_HOME=${CUDA_HOME:-/usr/local/cuda-12.1}
if [[ ! -x $CUDA_HOME/bin/nvcc ]]; then
    echo 'Set CUDA_HOME to the CUDA 12.1 toolkit directory before building AnyGrasp.' >&2
    exit 1
fi
export PATH="$CUDA_HOME/bin:$PATH"
export MAX_JOBS=${MAX_JOBS:-2}
export CFLAGS=${CFLAGS:--g0} CXXFLAGS=${CXXFLAGS:--g0}
driver_libs=${ANYGRASP_DRIVER_LIBS:-${GRASPGENX_DRIVER_LIBS:-}}
if [[ -n $driver_libs ]]; then
    export LD_LIBRARY_PATH="$driver_libs${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
checkout_revision MinkowskiEngine https://github.com/chenxi-wang/MinkowskiEngine.git 35862757e2586abc3b1528e012b6d80ce758a92c
checkout_revision graspnetAPI https://github.com/graspnet/graspnetAPI.git eb57dd2092d8dbe05312a29c3d0c22f3226efbfc
uv pip install 'numpy==1.26.4' 'setuptools<77' ninja wheel 'torch==2.4.1' \
    'scipy<1.16' pillow tqdm 'open3d==0.19.0' 'opencv-python<4.12' "$runtime/graspnetAPI"
python -c 'import torch; assert torch.cuda.is_available(), "AnyGrasp requires a working CUDA device."'

cd "$runtime/sdk/pointnet2"
python setup.py bdist_wheel
uv pip install --no-deps dist/*.whl
cd "$runtime/MinkowskiEngine"
blas=(--blas=openblas)
if [[ -n ${OPENBLAS_INCLUDE_DIR:-} ]]; then blas+=("--blas_include_dirs=$OPENBLAS_INCLUDE_DIR"); fi
if [[ -n ${OPENBLAS_LIBRARY_DIR:-} ]]; then blas+=("--blas_library_dirs=$OPENBLAS_LIBRARY_DIR"); fi
python setup.py bdist_wheel "${blas[@]}"
uv pip install --no-deps dist/*.whl
cd "$runtime/sdk/grasp_detection"
python -c 'import torch, pointnet2._ext, MinkowskiEngine, graspnetAPI; from gsnet import create_detector'
echo "AnyGrasp dependencies ready. Place the license in $PWD/license and checkpoint_detection.tar in $model."
