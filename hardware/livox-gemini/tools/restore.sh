#!/usr/bin/env bash
# Offline restoration in a new workspace. Never download, overwrite a checkout or start a sensor.
set -eo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
archives="$(realpath "${1:?Pass the directory with the three original source archives}")"
cd "$root"
if [[ -e src || -e vendor/Livox-SDK2 ]]; then
  echo 'Use a fresh workspace without src or vendor/Livox-SDK2.' >&2
  exit 1
fi
(cd "$archives"; sha256sum -c "$root/patches/archives.sha256")
mkdir -p src/{FAST_LIO_ROS2,livox_ros_driver2} vendor/Livox-SDK2
touch vendor/COLCON_IGNORE
tar xf "$archives/fast-lio2-src.tar.gz" -C src/FAST_LIO_ROS2
tar xf "$archives/livox_ros_driver2-21445540f0d1.tar.gz" -C src/livox_ros_driver2 --strip-components=1
tar xf "$archives/Livox-SDK2-c0796f04c143.tar.gz" -C vendor/Livox-SDK2 --strip-components=1
cp src/livox_ros_driver2/package_ROS2.xml src/livox_ros_driver2/package.xml
cd src/FAST_LIO_ROS2
sed -i 's/\r$//' CMakeLists.txt src/laserMapping.cpp src/IMU_Processing.hpp
patch --batch --fuzz=0 -p1 < "$root/patches/fast-lio2.patch"
sed -i 's/$/\r/' src/IMU_Processing.hpp
