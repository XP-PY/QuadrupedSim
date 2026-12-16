#!/usr/bin/env bash
# Load the robot's ROS graph without changing the vendor service configuration.
set -e
cd -- "$(dirname -- "$0")/../.."
if [[ -f /opt/runtime/env.bash ]]; then
    source /opt/runtime/env.bash
fi
source scripts/d1_max_slam/env.sh
if [[ -f $D1_SLAM_WS/motor_interfaces/install/local_setup.bash ]]; then
    source "$D1_SLAM_WS/motor_interfaces/install/local_setup.bash"
fi
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
export ROS_LOG_DIR="$D1_SLAM_WS/log/web"
mkdir -p "$ROS_LOG_DIR"
exec 8>"$D1_SLAM_WS/robot_web.lock"
flock -n 8 || { echo "The robot web server is already running." >&2; exit 1; }
exec python3 -u scripts/d1_max_slam/robot_web.py "$@"
