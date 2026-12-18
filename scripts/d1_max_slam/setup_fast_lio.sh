#!/usr/bin/env bash
# Build the unmodified upstream ROS 2 packages in the per-distro SLAM cache.
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/env.sh" --local
# Use the ROS distribution's system toolchain. The newer CMake in the KISS
# virtualenv puts upstream's explicit C++14 flag after Humble's required C++17.
export PATH="/usr/bin:$PATH"
workspace="$D1_SLAM_WS/fast_lio"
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
        if [[ $repository == hku-mars/FAST_LIO ]]; then
            git -C "$path" sparse-checkout init --cone
            git -C "$path" sparse-checkout set Log PCD config include launch msg rviz src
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

checkout_pinned_source hku-mars/FAST_LIO cc3c9e8b1469b33b8072764d6db2348ed6dc597f src/FAST_LIO
# Fetch the exact gitlink without downloading the unrelated default branch first.
git -C src/FAST_LIO submodule init
tree_commit=$(git -C src/FAST_LIO rev-parse HEAD:include/ikd-Tree)
checkout_pinned_source hku-mars/ikd-Tree "$tree_commit" src/FAST_LIO/include/ikd-Tree
# The upstream mapping node links Livox message types even for PointCloud2.
checkout_pinned_source Livox-SDK/Livox-SDK2 c0796f04c143143899c87a773d9f6b7136453c0b sdk
checkout_pinned_source Livox-SDK/livox_ros_driver2 21445540f0d100dc86a7e6df312dd70bbdb4afdf src/livox_ros_driver2
# Select the ROS 2 manifest as in the driver's build.sh, without clearing other workspaces.
cp src/livox_ros_driver2/package_ROS2.xml src/livox_ros_driver2/package.xml

export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-1}"
export MAKEFLAGS="-j$CMAKE_BUILD_PARALLEL_LEVEL"
cmake -S sdk -B sdk-build -DCMAKE_INSTALL_PREFIX="$workspace/sdk-install" -DCMAKE_BUILD_TYPE=Release
cmake --build sdk-build --target install
export CMAKE_PREFIX_PATH="$workspace/sdk-install${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$workspace/sdk-install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
colcon build --base-paths src --executor sequential --packages-up-to fast_lio \
    --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS="$ROS_DISTRO" \
    -DPython3_EXECUTABLE=/usr/bin/python3 -DBUILD_TESTING=OFF
echo "FAST-LIO built. Reload scripts/d1_max_slam/env.sh before launching."
