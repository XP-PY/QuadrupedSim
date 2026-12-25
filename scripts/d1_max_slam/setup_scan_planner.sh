#!/usr/bin/env bash
# Build the standalone ROS 2 port without the upstream robot or simulator workspace.
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh" --local
revision=d0b921c9b05a6d291d144d60882b2e0e88d2c0e0
repository=https://github.com/wuyi2121/SCAN-Planner.git
workspace="$D1_SLAM_WS/scan_planner"
planner=src/planner
layout=()
if [[ $# == 1 && $1 == --tron2 ]]; then
    revision=353e111cff70d6208851318f53c0edab43d2d146
    repository=https://github.com/limxdynamics/tron2-navigation-ros2.git
    workspace="$D1_SLAM_WS/scan_planner_tron2"
    planner=SCAN-Planner-ros2-community/src/planner
    # Keep all native library paths in one prefix for the TRON2 child process.
    layout=(--merge-install)
elif [[ $# != 0 ]]; then
    echo "Usage: scripts/d1_max_slam/setup_scan_planner.sh [--tron2]" >&2
    exit 2
fi
mkdir -p "$workspace"
cd "$workspace"
if [[ ! -d upstream/.git ]]; then
    git init -q upstream
    git -C upstream remote add origin "$repository"
fi
if ! git -C upstream rev-parse --verify HEAD >/dev/null 2>&1; then
    git -C upstream sparse-checkout init --cone
    git -C upstream sparse-checkout set "$planner"
    git -C upstream fetch --depth 1 --filter=blob:none origin "$revision"
    git -C upstream checkout --detach FETCH_HEAD
fi
if [[ $(git -C upstream rev-parse HEAD) != "$revision" ||
      -n $(git -C upstream status --porcelain -- "$planner") ]]; then
    echo "Expected unmodified SCAN-Planner sources at $revision in $workspace/upstream." >&2
    exit 1
fi
export CMAKE_BUILD_PARALLEL_LEVEL="${BUILD_JOBS:-2}" MAKEFLAGS="-j${BUILD_JOBS:-2}"
PATH="/usr/bin:$PATH" colcon build --executor sequential "${layout[@]}" --base-paths "upstream/$planner" \
    --packages-up-to scan_planner --cmake-args -DCMAKE_BUILD_TYPE=Release \
    -DPython3_EXECUTABLE=/usr/bin/python3 -DBUILD_TESTING=OFF
source install/local_setup.bash
python -c 'from scan_planner_msgs.msg import Bspline; from trajectory_msgs.msg import MultiDOFJointTrajectory'
echo "SCAN-Planner built at $workspace. Source scripts/d1_max_slam/env.sh in the launch terminal."
