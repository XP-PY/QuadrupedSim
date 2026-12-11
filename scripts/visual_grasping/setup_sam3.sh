#!/usr/bin/env bash
set -euo pipefail

# ROS overlays can contain extension modules for a different Python version.
unset PYTHONPATH

workspace=${SHARED_ROOT:-$(dirname "$PWD")}
runtime=${SAM3_RUNTIME_DIR:-"$workspace/.cache/quadrupedsim/sam3"}
model=${SAM3_CHECKPOINT_DIR:-"$workspace/.cache/checkpoints/sam3"}
revision=931158ed160467ef343b345a2e7d6a413d61ac45
weights_revision=3c879f39826c281e95690f02c7821c4de09afae7
source_dir="$runtime/source-$revision"

mkdir -p "$runtime" "$model"
if [ ! -f "$source_dir/pyproject.toml" ]; then
    staged=$(mktemp -d "$runtime/.source.XXXXXXXX")
    trap 'rm -rf -- "$staged"' EXIT
    curl -fsSL --retry 2 --connect-timeout 10 --max-time 180 -o "$staged/source.tar.gz" \
        "https://codeload.github.com/facebookresearch/sam3/tar.gz/$revision"
    mkdir "$staged/source"
    tar -xzf "$staged/source.tar.gz" --strip-components=1 -C "$staged/source"
    mv -T "$staged/source" "$source_dir"
fi

uv venv --allow-existing --python 3.12 "$runtime/runtime"
uv pip install --python "$runtime/runtime/bin/python" \
    --index-url https://download.pytorch.org/whl/cu128 'torch==2.11.0+cu128' 'torchvision==0.26.0+cu128'
uv pip install --python "$runtime/runtime/bin/python" -e "$source_dir" \
    'setuptools<81' einops psutil pycocotools scipy pyzmq msgpack 'msgpack-numpy==0.4.8'

if [ ! -s "$model/sam3.pt" ]; then
    "$runtime/runtime/bin/hf" download facebook/sam3 sam3.pt --revision "$weights_revision" --local-dir "$model"
fi
printf 'SAM 3 runtime ready at %s\n' "$runtime"
