#!/usr/bin/env bash
# Install each upstream tracker in an independent Python environment.
set -euo pipefail
export LC_ALL=C.UTF-8 LANGUAGE=C
unset PYTHONPATH
choice=${1:-all}
case "$choice" in
    all|foundationpose|point2pose) ;;
    *) echo "Usage: setup_tracking.sh [foundationpose|point2pose|all]" >&2; exit 2 ;;
esac

workspace=${SHARED_ROOT:-$(dirname "$PWD")}
root=${TRACKING_RUNTIME_DIR:-"$workspace/.cache/quadrupedsim/tracking"}
models=${QUADRUPEDSIM_MODEL_DIR:-"$workspace/.cache/checkpoints/quadrupedsim"}
sam2=${SAM2_CHECKPOINT_DIR:-"$workspace/.cache/checkpoints/sam2"}
mkdir -p "$root" "$models"
export CUDA_HOME=${CUDA_HOME:-/usr/local/cuda}
export MAX_JOBS=${MAX_JOBS:-3}
if [[ ! -x "$CUDA_HOME/bin/nvcc" ]]; then
    echo "Set CUDA_HOME to a CUDA 12.1 toolkit containing bin/nvcc." >&2
    exit 1
fi
if [[ -n "${TRACKING_DRIVER_LIBS:-}" ]]; then
    export LD_LIBRARY_PATH="$TRACKING_DRIVER_LIBS${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
export PATH="$CUDA_HOME/bin:$PATH"
cd "$root"
stage=$(mktemp -d "$root/.install-XXXXXXXX")
trap 'rm -r -- "$stage"' EXIT

fetch_source() {
    local repo=$1 revision=$2 name=${1##*/}
    if [[ -e "$name" ]]; then
        if [[ $(cat "$name/.revision" 2>/dev/null || true) != "$revision" ]]; then
            echo "Different or unmarked source tree at $root/$name. Set a fresh TRACKING_RUNTIME_DIR." >&2
            exit 1
        fi
        return
    fi
    curl -fsSL --retry 4 --retry-all-errors --connect-timeout 15 \
        "https://codeload.github.com/$repo/tar.gz/$revision" -o "$stage/source.tar.gz"
    mkdir "$stage/$name"
    tar -xzf "$stage/source.tar.gz" --strip-components=1 -C "$stage/$name"
    printf '%s\n' "$revision" > "$stage/$name/.revision"
    mv "$stage/$name" "$name"
}

fetch_weight() {
    local destination=$1 url=$2 digest=$3
    if [[ -f "$destination" ]]; then
        printf '%s  %s\n' "$digest" "$destination" | sha256sum -c -
        return
    fi
    mkdir -p "$(dirname "$destination")"
    curl -fsSL --retry 4 --retry-all-errors --connect-timeout 15 "$url" -o "$stage/weight"
    printf '%s  %s\n' "$digest" "$stage/weight" | sha256sum -c -
    mv "$stage/weight" "$destination"
}

prepare_env() {
    local name=$1 version=$2
    if [[ ! -x "$root/$name/bin/python" ]]; then
        uv venv --python "$version" "$root/$name"
    fi
    export PATH="$root/$name/bin:$PATH"
    uv pip install --python "$root/$name/bin/python" torch==2.4.1 torchvision==0.19.1 \
        'setuptools<81' wheel ninja opencv-python==4.11.0.86 open3d==0.19.0 \
        tqdm pyyaml scikit-image==0.25.2 h5py "$3"
    # Toolkits assembled from split CUDA packages may use the headers from PyTorch wheels.
    export CPATH="$(find "$root/$name/lib" -type d -path '*/nvidia/*/include' | paste -sd: -)"
    python -c 'import torch; print("CUDA:", torch.cuda.get_device_name())'
}

# Both the CAD verifier and the model-free pipeline consume the same SAM 2.1 weights.
fetch_source Gy920/segment-anything-2-real-time e3623cda3f748df999f76db663f08da7a884a820
fetch_weight "$sam2/sam2.1_hiera_small.pt" \
    https://dl.fbaipublicfiles.com/segment_anything_2/092824/sam2.1_hiera_small.pt \
    6d1aa6f30de5c92224f8172114de081d104bbd23dd9dc5c58996f0cad5dc4d38

if [[ "$choice" != point2pose ]]; then
    fetch_source NVlabs/FoundationPose a1b694b83e633c2cb6115b9063d940a687759392
    # The upstream OBJ exporter writes shared material.mtl and texture files next
    # to its OBJ. Keep those files inside each worker's private temporary directory.
    sed -i "s|'/tmp/{uuid.uuid4()}.obj'|'{self.debug_dir}/{uuid.uuid4()}.obj'|" FoundationPose/estimater.py
    fetch_source NVlabs/nvdiffrast 253ac4fcea7de5f396371124af597e6cc957bfae
    fetch_source facebookresearch/pytorch3d 89653419d0973396f3eff1a381ba09a07fffc2ed
    prepare_env foundationpose 3.10 numpy==1.26.4
    uv pip install --python "$root/foundationpose/bin/python" numpy==1.26.4 pybind11==2.13.6 scipy==1.15.3 \
        trimesh==5.2.5 setuptools_scm requests joblib ruamel.yaml imageio transformations \
        matplotlib pandas Pillow pyrender PyOpenGL_accelerate kornia==0.8.2 hydra-core==1.3.8 omegaconf==2.3.0 \
        psutil warp-lang==1.19.0 iopath fvcore
    cmake -S FoundationPose/mycpp -B FoundationPose/mycpp/build \
        -DPYTHON_EXECUTABLE="$root/foundationpose/bin/python" \
        -Dpybind11_DIR="$(python -m pybind11 --cmakedir)"
    cmake --build FoundationPose/mycpp/build -j "$MAX_JOBS"
    if ! python -c 'import torch, _nvdiffrast_c' 2>/dev/null; then
        uv pip install --python "$root/foundationpose/bin/python" --no-deps --no-build-isolation ./nvdiffrast
    fi
    # Rendering uses nvdiffrast CUDA. PyTorch3D only supplies camera and transform utilities.
    if ! python -c 'import torch, pytorch3d._C' 2>/dev/null; then
        PYTORCH3D_FORCE_NO_CUDA=1 uv pip install --python "$root/foundationpose/bin/python" \
            --no-deps --no-build-isolation ./pytorch3d
    fi

    url=https://huggingface.co/gpue/foundationpose-weights/resolve/42d49e0633d245b3cf4dea6b1e7ec2b31d5b7654
    while read -r hash file; do
        fetch_weight "$models/foundationpose/$file" "$url/$file?download=true" "$hash"
    done <<'HASHES'
28a6ba94a33230ee5fc3c51939486281578b0972542bd9e38ca6123e75605686 2023-10-28-18-33-37/config.yml
774700586ddc435d408fc01c9809c43e151232936369dfbea0f0f964ba471d60 2023-10-28-18-33-37/model_best.pth
a79db4de3b95885dd5ae86833b37b8698a75dad81e87d1086cd50b2fcd8dda3f 2024-01-11-20-02-45/config.yml
81924d384bf5c26c646ee4783104982ae3d1e049c181c36641b6a7aeae494c26 2024-01-11-20-02-45/model_best.pth
HASHES
    if [[ ! FoundationPose/weights -ef "$models/foundationpose" ]]; then
        ln -sT "$models/foundationpose" FoundationPose/weights
    fi
    echo "FoundationPose runtime ready."
fi

if [[ "$choice" != foundationpose ]]; then
    fetch_source tzuyuan/point-to-pose 51856226610df75e5c06e8de545bd27f7c4ba99c
    fetch_source google-deepmind/tapnet ceedd60bb9f6c9f7c74796e4445aff6c6ddf7c9b
    fetch_source cvg/LightGlue 5a650c444718caffc2669dc0094cde908f42dd73
    prepare_env point2pose 3.11 numpy==2.1.3
    fetch_source NVlabs/nvdiffrast 253ac4fcea7de5f396371124af597e6cc957bfae
    if ! python -c 'import torch, _nvdiffrast_c' 2>/dev/null; then
        uv pip install --python "$root/point2pose/bin/python" --no-deps --no-build-isolation ./nvdiffrast
    fi
    uv pip install --python "$root/point2pose/bin/python" numpy==2.1.3 scipy==1.15.2 \
        trimesh==4.6.9 einops hydra-core omegaconf==2.3.0 numba==0.61.2 matplotlib==3.10.0 \
        gtsam==4.3a0 imageio==2.37.0 imageio-ffmpeg==0.6.0 kornia==0.8.3 absl-py \
        jax==0.5.3 chex==0.1.89 mediapy dm-tree einshape iopath
    (cd segment-anything-2-real-time && python setup.py build_ext --inplace)
    fetch_weight "$models/point2pose/causal_bootstapir_checkpoint.pt" \
        'https://huggingface.co/google/tapnet/resolve/5d3fb48e76c5422841e38501514121e251beabb7/causal_bootstapir_checkpoint.pt?download=true' \
        87c1e752cf5ce56e3e2f7da460aeb4d40fc826d04ef2939bade86a5c7495377f
    fetch_weight "$models/point2pose/hub/checkpoints/superpoint_v1.pth" \
        https://github.com/cvg/LightGlue/releases/download/v0.1_arxiv/superpoint_v1.pth \
        52b6708629640ca883673b5d5c097c4ddad37d8048b33f09c8ca0d69db12c40e
    echo "Point2Pose runtime ready."
fi
