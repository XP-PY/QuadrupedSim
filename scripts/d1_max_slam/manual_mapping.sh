#!/usr/bin/env bash
# Run both desktop views and let the operator start the estimator from MuJoCo.
set -e
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.."
source scripts/d1_max_slam/env.sh --local
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
exec ros2 launch d1_max_slam manual_mapping.launch.py "$@"
