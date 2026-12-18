#!/usr/bin/env bash
# Keep the physical feedback graph independent of simulation and robot control.
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
cd "$root"
export SHARED_ROOT="${SHARED_ROOT:-$(dirname "$root")}"
export ROS_DOMAIN_ID="${NOVA5_FEEDBACK_DOMAIN_ID:-106}" ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
overlay="${SHARED_ROOT:-$(dirname "$root")}/.cache/quadrupedsim/ros2_humble/install/setup.bash"
if [[ -f "$overlay" ]]; then
    source "$overlay"
fi
prefix="${SHARED_ROOT:-$(dirname "$root")}/.cache/quadrupedsim/ros2_joy/opt/ros/humble"
if [[ -d "$prefix" ]]; then
    export AMENT_PREFIX_PATH="$prefix${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
    export LD_LIBRARY_PATH="$prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
exec ros2 launch dobot_nova5_moveit feedback.launch.py "$@"
