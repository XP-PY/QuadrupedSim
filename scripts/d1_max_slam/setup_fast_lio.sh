#!/usr/bin/env bash
# Build the selected, unmodified FAST-LIO packages in its own ROS 2 overlay.
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh" --local
workspace="$D1_FAST_LIO_WS"
target=fast_lio
if [[ $# == 1 && $1 == --localization2 ]]; then
    # This package has the same ROS name as the LimX fork. Keep it outside
    # the sourced overlays and let the launch adapter resolve its executables.
    target=fast_lio_localization
    workspace="$D1_SLAM_WS/fast_lio_localization2"
    # ros2-numpy pins a different NumPy. Isolate just its ROS conversion
    # helpers and keep the SLAM environment's existing NumPy and Open3D.
    python -m pip install --target "$workspace/python" --no-deps --upgrade \
        ros2-numpy==0.0.5 transformations==2025.1.1 pybase64==1.5.4
    PYTHONPATH="$workspace/python${PYTHONPATH:+:$PYTHONPATH}" \
        python -c 'import open3d, ros2_numpy, tf_transformations'
elif [[ $# != 0 ]]; then
    echo "Usage: scripts/d1_max_slam/setup_fast_lio.sh [--localization2]" >&2
    exit 2
fi
# Use the ROS distribution's system toolchain. The newer CMake in the KISS
# virtualenv puts upstream's explicit C++14 flag after Humble's required C++17.
export PATH="/usr/bin:$PATH"
mkdir -p "$workspace/src"
cd "$workspace"

checkout_pinned_source() {
    local repository="$1" commit="$2" path="$3"
    if [[ ! -e $path/.git ]]; then
        mkdir -p "$path"
        git -C "$path" init --quiet
        git -C "$path" remote add origin "https://github.com/$repository.git"
    fi
    if ! git -C "$path" rev-parse --verify HEAD >/dev/null 2>&1; then
        # Skip the large demonstration videos when fetching the mapper.
        if [[ $repository == hku-mars/FAST_LIO || $repository == Smart-Wheelchair-RRC/FAST_LIO_LOCALIZATION2 ]]; then
            git -C "$path" sparse-checkout init --cone
            git -C "$path" sparse-checkout set Log PCD config fast_lio_localization include launch msg rviz src
            git -C "$path" fetch --filter=blob:none --depth 1 origin "$commit"
        else
            git -C "$path" fetch --depth 1 origin "$commit"
        fi
        git -C "$path" checkout --detach FETCH_HEAD
    fi
    if [[ $(git -C "$path" rev-parse HEAD) != "$commit" ]] ||
       ! git -C "$path" diff --quiet HEAD --; then
        echo "Expected an unmodified $repository checkout at $commit in $workspace/$path." >&2
        exit 1
    fi
}

export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-1}"
export MAKEFLAGS="-j$CMAKE_BUILD_PARALLEL_LEVEL"
if [[ $target == fast_lio_localization ]]; then
    source_dir=src/FAST_LIO_LOCALIZATION2
    checkout_pinned_source Smart-Wheelchair-RRC/FAST_LIO_LOCALIZATION2 \
        f04974907c8da976dd0495b272d18ac4c534d41f "$source_dir"
    mkdir -p "$source_dir/Log"
elif [[ $D1_FAST_LIO_VARIANT == tron2 ]]; then
    # Both LimX v1.1.0 packages include their own ikd-Tree.
    checkout_pinned_source limxdynamics/tron2-navigation-fastlio-gpl \
        0fbf6e9cca72a66c330a22d13823f52d49f05948 src/tron2
    # Both upstream executables open files even with runtime logging disabled.
    mkdir -p src/tron2/{FAST_LIO,FAST_LIO_LOCALIZATION2}/Log
    colcon build --base-paths src/tron2/FAST_LIO src/tron2/FAST_LIO_LOCALIZATION2 \
        --executor sequential --packages-select fast_lio fast_lio_localization \
        --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_DISABLE_FIND_PACKAGE_livox_ros_driver2=ON \
        -DCMAKE_CXX_COMPILER_LAUNCHER="$QUADRUPEDSIM_ROOT/scripts/d1_max_slam/fast_lio_cxx17.sh" \
        -DPython3_EXECUTABLE=/usr/bin/python3 -DBUILD_TESTING=OFF
    echo "TRON2 FAST-LIO and localization built. Reload scripts/d1_max_slam/env.sh before launching."
    exit 0
else
    source_dir=src/FAST_LIO
    checkout_pinned_source hku-mars/FAST_LIO cc3c9e8b1469b33b8072764d6db2348ed6dc597f "$source_dir"
fi

# Fetch the exact gitlink without downloading the unrelated default branch first.
git -C "$source_dir" submodule init
tree_commit=$(git -C "$source_dir" rev-parse HEAD:include/ikd-Tree)
checkout_pinned_source hku-mars/ikd-Tree "$tree_commit" "$source_dir/include/ikd-Tree"
# The upstream mapping node links Livox message types even for PointCloud2.
checkout_pinned_source Livox-SDK/Livox-SDK2 c0796f04c143143899c87a773d9f6b7136453c0b sdk
checkout_pinned_source Livox-SDK/livox_ros_driver2 21445540f0d100dc86a7e6df312dd70bbdb4afdf src/livox_ros_driver2
# Select the ROS 2 manifest as in the driver's build.sh, without clearing other workspaces.
cp src/livox_ros_driver2/package_ROS2.xml src/livox_ros_driver2/package.xml

cmake -S sdk -B sdk-build -DCMAKE_INSTALL_PREFIX="$workspace/sdk-install" -DCMAKE_BUILD_TYPE=Release
cmake --build sdk-build --target install
export CMAKE_PREFIX_PATH="$workspace/sdk-install${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$workspace/sdk-install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
extra=()
if [[ $target == fast_lio_localization ]]; then
    extra+=("-DCMAKE_CXX_COMPILER_LAUNCHER=$QUADRUPEDSIM_ROOT/scripts/d1_max_slam/fast_lio_cxx17.sh")
fi
colcon build --base-paths src --executor sequential --packages-up-to "$target" \
    --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS="$ROS_DISTRO" \
    -DPython3_EXECUTABLE=/usr/bin/python3 -DBUILD_TESTING=OFF "${extra[@]}"
echo "Built $target in $workspace. Reload scripts/d1_max_slam/env.sh before launching."
