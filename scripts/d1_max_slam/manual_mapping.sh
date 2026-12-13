#!/usr/bin/env bash
# Run both desktop views and let the operator start the estimator from MuJoCo.
set -e
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.."
source /opt/ros/jazzy/setup.bash
source scripts/env.sh
cache="$SHARED_ROOT/.cache/quadrupedsim"
if [[ -f "$cache/kiss_icp_v1.3.0/install/setup.bash" ]]; then
    source "$cache/kiss_icp_v1.3.0/install/setup.bash"
fi
source "$cache/ros2_jazzy/install/setup.bash"
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
exec ros2 launch d1_max_slam manual_mapping.launch.py "$@"
