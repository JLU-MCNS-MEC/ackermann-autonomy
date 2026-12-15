#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../camera"
source /opt/ros/jazzy/setup.bash
source ../install/local_setup.bash
export PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=".:$PYTHONPATH"
test -s .mobile-deps/renderer/lib/libmobile_display.so
.mobile-deps/venv/bin/python -c 'import mobile_cloud, mobile_scene, live_fusion, rgb_livox; print("Mapping modules loaded")'
.mobile-deps/venv/bin/python mobile_native/test_colour.py
