#!/usr/bin/env bash
# Keep system Python for ROS. Each inference server selects its own interpreter.
set -eo pipefail
root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../.." && pwd)
config="$root/src/visual_grasping/config/interactive.yaml"
if [[ ${1:-} == --help || ${1:-} == -h ]]; then
    echo "Usage: bash scripts/visual_grasping/run.sh [config.yaml] [--route preset|point2pose] [--scene stock|ycb]"
    echo "       bash scripts/visual_grasping/run.sh --compare [--route NAME] [--scene NAME] [--output DIR]"
    echo "       Default compare: preset, ik_interp_mpc mpc curobo_mpc. Filter with --scene ycb --target mustard or --condition static shift_y20 base_translation base_rotation base_combined."
    echo "       bash scripts/visual_grasping/run.sh --benchmark robosuite_pick_place|gso_tabletop [--target NAME] [--interactive]"
    echo "       bash scripts/visual_grasping/run.sh --suite NAME [--plan-only|--selection-only|--modules-only|--report-only] [--videos] [--output DIR]"
    echo "For the three MPC controllers, add --strategy ik_interp_mpc mpc curobo_mpc after --suite NAME."
    echo "Suites: paired_v1, preset_texture_v1, preset_control_v1, preset_motion_v1, gso_control, pick_place_open_v1, variation_v1. Use --suite NAME --help for details."
    echo "Suite base motion: --condition static base_combined (optional: base_translation base_rotation)."
    echo "Benchmark and suite prompts: --prompt-fallback wrist_v1 or --prompt-profile wrist_v1 (default: original)"
    echo "Preset benchmark CAD: --route preset --cad stl|texture (default: stl)"
    echo "CAD tracking: --preset-tracker foundationpose|m3t|point2pose_model for --benchmark or --suite."
    echo "Add --sam2-log-only for FoundationPose or M3T to log mask checks without recovery."
    echo "Static preset benchmark or suite: --fixed-target keeps the registration fixed for ik_interp_mpc."
    echo "Staged benchmark travel: --approach-scale FACTOR. Use --axial-symmetry for one eligible preset --target."
    echo "PickPlace batch: --mode single|random_single|targeted|sort [--sampling fixed|jitter|random] [--seed N] [--repetitions N]"
    echo "PickPlaceSingle: --mode random_single draws one class per reset. Preview the sequence with --list."
    echo "Continuous sorting: --mode sort [--max-attempts N] (at least four attempts)"
    echo "Use --strategy open_loop|staged_closed_loop|hybrid_servoing|full_servoing|ik_interp_mpc|mpc|curobo_mpc|ik_interp|curobo|visual_servoing or configure a suite."
    echo "Select the wrist sensor with --camera-model auto|ideal|gemini305"
    echo "Batch GLFW display: VISUAL_GRASPING_RENDERER=auto|hardware|xvfb (default: auto)"
    echo "For --compare with a Servo strategy, add --shift-on-servo to delay target motion."
    exit 0
fi
if [[ ${1:-} == --suite ]]; then
    shift
    cd "$root"
    export MUJOCO_GL=${MUJOCO_GL:-egl}
    exec env PYTHONPATH="$root/src/visual_grasping" "$root/.venv/bin/python" scripts/visual_grasping/suite.py "$@"
fi
overrides=()
if [[ ${1:-} != --compare && ${1:-} != --benchmark ]]; then
    if [[ $# -gt 0 && $1 != -* ]]; then
        config=$(realpath "$1")
        shift
    fi
    while (( $# )); do
        if (( $# < 2 )) || [[ -z $2 || $2 == -* ]]; then
            echo "Missing value for $1. Use --help for usage." >&2
            exit 2
        fi
        case "$1" in
            --route) overrides+=("route:=$2") ;;
            --strategy) overrides+=("strategy:=$2") ;;
            --scene) overrides+=("scene_key:=$2") ;;
            --camera-model) overrides+=("camera_model:=$2") ;;
            *) echo "Unknown option: $1" >&2; exit 2 ;;
        esac
        shift 2
    done
fi
cd "$root"
export SHARED_ROOT=${SHARED_ROOT:-$(dirname "$root")}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-101} ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-1}
cache="$SHARED_ROOT/.cache/quadrupedsim"
if [[ -f "$cache/visual_grasping.bash" ]]; then
    source "$cache/visual_grasping.bash"
else
    source /opt/ros/humble/setup.bash
    if [[ -f "$cache/ros2_humble/install/setup.bash" ]]; then
        source "$cache/ros2_humble/install/setup.bash"
    fi
    export PYTHONPATH="$cache/ros2_python${PYTHONPATH:+:$PYTHONPATH}"
fi
# Also support a user-local extraction of the Humble Servo package.
servo_prefix="$cache/ros2_servo/opt/ros/humble"
if [[ -d "$servo_prefix" ]]; then
    export AMENT_PREFIX_PATH="$servo_prefix${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
    export LD_LIBRARY_PATH="$servo_prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
if ! ros2 pkg prefix visual_grasping >/dev/null 2>&1; then
    echo "Build and source the ROS workspace first. See docs/tasks/visual_grasping/simulation.md." >&2
    exit 1
fi
# Keep any driver compatibility libraries local to the model processes.
if [[ -n ${GRASPGENX_DRIVER_LIBS:-} && -d "$cache/sam3/driver-libs" ]]; then
    export SAM3_DRIVER_LIBS=${SAM3_DRIVER_LIBS:-"$cache/sam3/driver-libs"}
fi
if [[ ${1:-} == --benchmark ]]; then
    shift
    if [[ " $* " != *" --interactive "* && " $* " != *" --list "* && " $* " != *" --help "* ]]; then
        exec bash scripts/visual_grasping/batch_display.sh python3 scripts/visual_grasping/benchmark.py "$@"
    fi
    exec python3 scripts/visual_grasping/benchmark.py "$@"
fi
if [[ ${1:-} == --compare ]]; then
    shift
    exec bash scripts/visual_grasping/batch_display.sh python3 scripts/visual_grasping/compare.py "$@"
fi
echo "Interactive visual grasping | ROS domain $ROS_DOMAIN_ID | $config"
exec ros2 launch visual_grasping interactive.launch.py config:="$config" "${overrides[@]}"
