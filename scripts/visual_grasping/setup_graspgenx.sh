#!/usr/bin/env bash
set -euo pipefail

workspace=${SHARED_ROOT:-$(dirname "$PWD")}
runtime=${GRASPGENX_RUNTIME_DIR:-"$workspace/.cache/quadrupedsim/graspgenx"}
model=${GRASPGENX_CHECKPOINT_DIR:-${QUADRUPEDSIM_MODEL_DIR:-"$workspace/.cache/checkpoints/quadrupedsim"}/graspgenx}
revision=16349a5c5d5cea1da6c3b0541d60c8312f0b0db6
weights_revision=7c834043c11a11417e31d6d5ea9355801e40a2c1
source_dir="$runtime/pinned-source"

mkdir -p "$runtime" "$model" "$runtime/local-gripper/assets"
if [ ! -e "$source_dir/.git" ]; then
    git init -q "$source_dir"
    git -C "$source_dir" remote add origin https://github.com/NVlabs/GraspGenX.git
fi
if ! git -C "$source_dir" cat-file -e "$revision^{commit}" 2>/dev/null; then
    git -C "$source_dir" fetch --depth 1 origin "$revision"
fi
git -C "$source_dir" checkout -q --detach "$revision"

uv venv --allow-existing --python 3.12 "$runtime/runtime"
uv pip install --python "$runtime/runtime/bin/python" \
    --index-url https://download.pytorch.org/whl/cu128 'torch==2.11.0+cu128'
uv pip install --python "$runtime/runtime/bin/python" -e "$source_dir[serve]"

# Fetch only the files needed by the pinned generator and discriminator.
while read -r checksum file; do
    target="$model/$file"
    if [ -f "$target" ] && printf '%s  %s\n' "$checksum" "$target" | sha256sum -c --status; then
        continue
    fi
    mkdir -p "$(dirname "$target")"
    staged=$(mktemp "$(dirname "$target")/.download.XXXXXX")
    trap 'rm -f "$staged"' EXIT
    curl -fsSL --retry 3 --connect-timeout 12 -o "$staged" \
        "https://huggingface.co/adithyamurali/GraspGenXModel/resolve/$weights_revision/$file?download=true"
    printf '%s  %s\n' "$checksum" "$staged" | sha256sum -c --status
    mv -f "$staged" "$target"
    trap - EXIT
done <<'CHECKSUMS'
43cf8ea0ade67d938040bde0df318b3f4c9c19e4f88d97052dc175df2c28c8e7 release/dis/config.yaml
cbf3f3bdb2e4c03fca8486ed24de0e6a8a859e6bd22bce2f1434a610335abd3e release/dis/epoch_1056.pth
16aedbdc23441a1db818261b865f55bd71451d6224fc514615e0d1ab744b7dcb release/gen/config.yaml
8b55f31cdb8340a573b4df27b027c15cff326bd6debcb389bf631d2aaab7ac44 release/gen/epoch_736.pth
CHECKSUMS

printf 'GraspGen-X runtime ready at %s\n' "$runtime"
