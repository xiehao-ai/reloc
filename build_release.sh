#!/usr/bin/env bash
set -e
cd "$(dirname "${BASH_SOURCE[0]}")"
source /opt/ros/humble/setup.bash

colcon build --base-paths src --packages-ignore livox_ros_driver \
     --symlink-install --build-base build/ros2 --cmake-args \
    "-DCMAKE_BUILD_TYPE=${RELOC_BUILD_CONFIG:-Release}" -DBUILD_TESTING=OFF "$@"
