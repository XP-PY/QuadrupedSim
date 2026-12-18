#!/usr/bin/env bash
# Start the commissioned arm graph in a separate local domain. Default to preview.
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
cd "$root"
export SHARED_ROOT="${SHARED_ROOT:-$(dirname "$root")}"
export ROS_DOMAIN_ID="${NOVA5_HARDWARE_DOMAIN_ID:-105}" ROS_LOCALHOST_ONLY=1
cache="$SHARED_ROOT/.cache/quadrupedsim"
source /opt/ros/humble/setup.bash
if [[ -f "$cache/ros2_humble/install/setup.bash" ]]; then
    source "$cache/ros2_humble/install/setup.bash"
fi
for dependency in servo joy; do
    prefix="$cache/ros2_$dependency/opt/ros/humble"
    if [[ -d "$prefix" ]]; then
        export AMENT_PREFIX_PATH="$prefix${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
        export LD_LIBRARY_PATH="$prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    fi
done
exec ros2 launch dobot_nova5_moveit hardware.launch.py "$@"
