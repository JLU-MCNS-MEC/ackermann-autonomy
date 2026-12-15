#!/usr/bin/env bash
set -eo pipefail
camera="$(cd -- "$(dirname -- "$0")/.." && pwd)"
workspace="$(dirname "$camera")"
source /opt/ros/jazzy/setup.bash
source "$workspace/install/local_setup.bash"
build="$workspace/build/mobile_native"
cmake -S "$camera/mobile_native" -B "$build" -DCMAKE_BUILD_TYPE=Release \
    -DPython3_EXECUTABLE=/usr/bin/python3 -DCMAKE_INSTALL_PREFIX="$camera/.mobile-deps/renderer"
cmake --build "$build" -j2
cmake --install "$build"
