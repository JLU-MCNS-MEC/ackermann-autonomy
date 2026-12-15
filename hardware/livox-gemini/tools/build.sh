#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
root="$PWD"
source /opt/ros/jazzy/setup.bash
sdk="$root/vendor/livox-sdk2-install"
cmake -S vendor/Livox-SDK2 -B vendor/livox-sdk2-build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$sdk"
cmake --build vendor/livox-sdk2-build -j2 --target livox_lidar_sdk_shared livox_lidar_sdk_static
cmake --install vendor/livox-sdk2-build
export MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2
colcon build --base-paths src --executor sequential --cmake-args -DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release \
  -DLIVOX_LIDAR_SDK_LIBRARY="$sdk/lib/liblivox_lidar_sdk_shared.so" -DLIVOX_LIDAR_SDK_INCLUDE_DIR="$sdk/include"
mkdir -p logs camera/.mobile-deps
/usr/bin/python3 -m venv --without-pip --system-site-packages camera/.mobile-deps/venv
camera/mobile_native/build.sh
