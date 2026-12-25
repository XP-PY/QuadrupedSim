#!/usr/bin/env bash
# Source this file in each SLAM terminal. Keep other ROS workspaces independent.
if [[ ${BASH_SOURCE[0]} == "$0" ]]; then
    echo "Use 'source scripts/d1_max_slam/env.sh' to load the SLAM environment." >&2
    exit 1
fi

load_d1_max_slam_environment() {
    local distro="${ROS_DISTRO:-}" cache
    if [[ -z $distro ]]; then
        if [[ -f /opt/ros/jazzy/setup.bash ]]; then
            distro=jazzy
        else
            distro=humble
        fi
    fi
    if [[ $distro != humble && $distro != jazzy ]] || [[ ! -f /opt/ros/$distro/setup.bash ]]; then
        echo "Load ROS 2 Humble or Jazzy before starting D1 Max SLAM." >&2
        return 1
    fi
    source "/opt/ros/$distro/setup.bash" || return 1
    QUADRUPEDSIM_ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd) || return 1
    export QUADRUPEDSIM_ROOT
    export SHARED_ROOT="${SHARED_ROOT:-$(dirname -- "$QUADRUPEDSIM_ROOT")}"
    cache="$SHARED_ROOT/.cache/quadrupedsim"
    export D1_SLAM_WS="$cache/d1_max_slam/$distro"
    export MUJOCO_GL="${MUJOCO_GL:-egl}"
    if [[ -f $D1_SLAM_WS/venv/bin/activate ]]; then
        source "$D1_SLAM_WS/venv/bin/activate" || return 1
    else
        source "$QUADRUPEDSIM_ROOT/scripts/env.sh" || return 1
    fi
    if [[ -f $D1_SLAM_WS/kiss_icp_v1.3.0/install/setup.bash ]]; then
        source "$D1_SLAM_WS/kiss_icp_v1.3.0/install/setup.bash" || return 1
    elif [[ $distro == jazzy && -f $cache/kiss_icp_v1.3.0/install/setup.bash ]]; then
        source "$cache/kiss_icp_v1.3.0/install/setup.bash" || return 1
    fi
    # Both implementations export "fast_lio". Only source the selected overlay.
    export D1_FAST_LIO_VARIANT="${D1_FAST_LIO_VARIANT:-tron2}"
    case "$D1_FAST_LIO_VARIANT" in
        tron2) export D1_FAST_LIO_WS="$D1_SLAM_WS/fast_lio_tron2" ;;
        hku) export D1_FAST_LIO_WS="$D1_SLAM_WS/fast_lio" ;;
        *) echo "Choose D1_FAST_LIO_VARIANT=tron2 or hku." >&2; return 1 ;;
    esac
    if [[ $D1_FAST_LIO_VARIANT == hku && -f $D1_FAST_LIO_WS/install/local_setup.bash ]]; then
        export LD_LIBRARY_PATH="$D1_SLAM_WS/fast_lio/sdk-install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    fi
    if [[ -f $D1_FAST_LIO_WS/install/local_setup.bash ]]; then
        source "$D1_FAST_LIO_WS/install/local_setup.bash" || return 1
    fi
    # Both SCAN variants ship identical message definitions. Only source one
    # Python overlay and select the native binary separately for each route.
    if [[ -f $D1_SLAM_WS/scan_planner/install/local_setup.bash ]]; then
        source "$D1_SLAM_WS/scan_planner/install/local_setup.bash" || return 1
    elif [[ -f $D1_SLAM_WS/scan_planner_tron2/install/local_setup.bash ]]; then
        source "$D1_SLAM_WS/scan_planner_tron2/install/local_setup.bash" || return 1
    fi
    # setup.bash can reintroduce the other fast_lio from the build-time chain.
    # The required underlays have already been sourced above.
    if [[ -f $D1_SLAM_WS/install/local_setup.bash ]]; then
        source "$D1_SLAM_WS/install/local_setup.bash" || return 1
    elif [[ $distro == jazzy && -f $cache/ros2_jazzy/install/setup.bash ]]; then
        source "$cache/ros2_jazzy/install/setup.bash" || return 1
    fi
}

load_d1_max_slam_environment || return 1
unset -f load_d1_max_slam_environment

# Humble's setup script sets ROS_LOCALHOST_ONLY=0 even in a fresh shell.
if [[ ${1:-} == --local ]]; then
    if [[ $ROS_DISTRO == humble ]]; then
        export ROS_LOCALHOST_ONLY=1
    else
        export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
    fi
fi
