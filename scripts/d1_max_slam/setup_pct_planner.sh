#!/usr/bin/env bash
# Keep the upstream native libraries and optional CUDA tools out of other SLAM jobs.
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh" --local
source_name=limx
revision=1ae9ca446856ce334720ff4bd17302a4e3d4edac
repository=https://github.com/limxdynamics/tron2-navigation-pct-gpl.git
tomography=false
for option in "$@"; do
    case "$option" in
        --original)
            source_name=byangw
            revision=35cd73fd82bcd51bc538429294af7646b2a09815
            repository=https://github.com/byangw/PCT_planner.git
            ;;
        --with-tomography) tomography=true ;;
        *) echo "Usage: scripts/d1_max_slam/setup_pct_planner.sh [--original] [--with-tomography]" >&2; exit 2 ;;
    esac
done

workspace="$D1_SLAM_WS/pct_planner"
mkdir -p "$workspace"
cd "$workspace"
if [[ ! -d $source_name/.git ]]; then
    git init -q "$source_name"
    git -C "$source_name" remote add origin "$repository"
fi
if ! git -C "$source_name" rev-parse --verify HEAD >/dev/null 2>&1; then
    if [[ $source_name == byangw ]]; then
        # Skip demo point clouds and videos, retaining the bundled build dependencies.
        git -C "$source_name" sparse-checkout init --cone
        git -C "$source_name" sparse-checkout set planner tomography
        git -C "$source_name" fetch --depth 1 --filter=blob:none origin "$revision"
    else
        git -C "$source_name" fetch --depth 1 origin "$revision"
    fi
    git -C "$source_name" checkout --detach FETCH_HEAD
fi
if [[ $(git -C "$source_name" rev-parse HEAD) != "$revision" ]] || ! git -C "$source_name" diff --quiet HEAD --; then
    echo "Expected unmodified PCT source at $revision in $workspace/$source_name." >&2
    exit 1
fi
export PYTHONDONTWRITEBYTECODE=1
python -c 'import numpy, rclpy, nav_msgs; assert int(numpy.__version__.split(".")[0]) == 1, "PCT requires NumPy 1.x"'
lib="$workspace/$source_name/planner/lib"
if [[ ! -f $lib/3rdparty/gtsam-4.1.1/install/lib/libgtsam.so ||
      ! -f $lib/3rdparty/osqp/install/lib/libosqp.so ]]; then
    if [[ $source_name == limx ]]; then
        PATH="/usr/bin:$PATH" bash limx/planner/build_thirdparty.sh
    else
        # Limit parallelism and omit examples and tests on memory-constrained hosts.
        for dep in gtsam-4.1.1 osqp; do
            dir="$lib/3rdparty/$dep"
            flags=()
            if [[ $dep == gtsam-4.1.1 ]]; then
                flags=(-DGTSAM_USE_SYSTEM_EIGEN=ON -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF
                    -DGTSAM_BUILD_UNSTABLE=OFF -DGTSAM_BUILD_TESTS=OFF)
            fi
            /usr/bin/cmake -S "$dir" -B "$dir/build" -DCMAKE_INSTALL_PREFIX="$dir/install" \
                -DCMAKE_BUILD_TYPE=Release "${flags[@]}"
            /usr/bin/cmake --build "$dir/build" --parallel "${BUILD_JOBS:-2}" --target install
        done
    fi
fi
suffix=$(python -c 'import sysconfig; print(sysconfig.get_config_var("EXT_SUFFIX"))')
if [[ ! -f $lib/ele_planner$suffix || ! -f $lib/a_star$suffix ||
      ! -f $lib/traj_opt$suffix || ! -f $lib/py_map_manager$suffix ]]; then
    if [[ $source_name == limx ]]; then
        PATH="/usr/bin:$PATH" bash limx/planner/build.sh
    else
        /usr/bin/cmake -S "$lib" -B "$lib/build" -DCMAKE_BUILD_TYPE=Release \
            -DPYTHON_EXECUTABLE="$(command -v python)"
        /usr/bin/cmake --build "$lib/build" --parallel "${BUILD_JOBS:-2}"
        cp "$lib"/build/src/{a_star/a_star*,ele_planner/ele_planner*,trajectory_optimization/traj_opt*,map_manager/py_map_manager*,common/smoothing/libcommon_smoothing}.so "$lib/"
    fi
fi
(
    cd "$source_name/planner"
    export LD_LIBRARY_PATH="$PWD/lib/3rdparty/gtsam-4.1.1/install/lib:$PWD/lib/3rdparty/osqp/install/lib:$PWD/lib/build/src/common/smoothing:${LD_LIBRARY_PATH:-}"
    PYTHONPATH="$PWD/scripts:$PWD:${PYTHONPATH:-}" python -c 'from planner_wrapper import TomogramPlanner'
    if [[ $source_name == limx ]]; then
        python -m unittest discover -s tests -p 'test_*.py'
    fi
)
if [[ $tomography == true ]]; then
    # Reuse the active NumPy 1.x. A Jetson with a platform CuPy build can use it directly.
    if ! PYTHONPATH="$workspace/cuda:${PYTHONPATH:-}" python -c 'import cupy' 2>/dev/null; then
        python -m pip install --target "$workspace/cuda" --no-deps --upgrade \
            cupy-cuda12x==13.6.0 fastrlock==0.8.3 \
            nvidia-cuda-runtime-cu12==12.6.77 nvidia-cuda-nvrtc-cu12==12.6.85
    fi
    if ! python -c 'import open3d' 2>/dev/null && ! PYTHONPATH="$workspace/pcd:${PYTHONPATH:-}" python -c 'import pypcd4' 2>/dev/null; then
        python -m pip install --target "$workspace/pcd" --upgrade numpy==1.26.4 pypcd4==1.5.1
    fi
fi
