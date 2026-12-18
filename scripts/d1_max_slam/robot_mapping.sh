#!/usr/bin/env bash
# Run a foreground mapping session or save its current map from another shell.
set -e
if ! [[ $# == 1 && ( $1 == start || $1 == save ) ||
        $# == 2 && $1 == start && ( $2 == front || $2 == dual ) ]]; then
    echo "Usage: $0 start [front|dual] | save" >&2
    exit 2
fi
lidar_mode=${2:-}
# Honor Ctrl+C during setup before handing control to ros2 launch.
trap 'exit 130' INT

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.."
if [[ -f /opt/runtime/env.bash ]]; then
    # Keep the robot's ROS domain and middleware for both the node and the client.
    source /opt/runtime/env.bash
fi
source scripts/d1_max_slam/env.sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
data="${D1_SLAM_DATA:-$SHARED_ROOT/d1_max_slam}"
export ROS_LOG_DIR="$data/logs"
mkdir -p "$ROS_LOG_DIR"

# Two concurrent nodes would advertise the same save service.
exec 9>"$D1_SLAM_WS/robot_mapping.lock"
if [[ $1 == save ]]; then
    if flock -n 9; then
        echo "No robot mapping session is running." >&2
        exit 1
    fi
    exec ros2 service call /kiss_slam/save_map std_srvs/srv/Trigger '{}'
fi

flock -n 9 || { echo "A robot mapping session is already running." >&2; exit 1; }
mkdir -p "$data/maps" "$data/bags"
run=$(mktemp -d "$data/maps/$(date +%Y%m%d_%H%M%S)_XXXXXX")

# Preserve the exact indoor settings with the run and keep simulation defaults intact.
python3 - "$run" "$lidar_mode" <<'PY'
from pathlib import Path
import sys

sys.path.insert(0, "scripts/d1_max_slam")
from mapping_session import KISS, prepare_run

prepare_run(Path(sys.argv[1]), KISS, sys.argv[2])
PY

echo "Map directory: $run"
echo "Run '$0 save' in another terminal and wait for success before pressing Ctrl+C."
exec ros2 launch d1_max_slam experiment.launch.py \
    experiment_config:="$run/experiment.yaml" algorithm_config:="$run/kiss.yaml" slam_output:="$run"
