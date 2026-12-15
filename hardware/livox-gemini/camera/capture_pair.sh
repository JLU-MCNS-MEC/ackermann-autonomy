#!/usr/bin/env bash
set -eo pipefail

camera_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$camera_dir"
capture=$(mktemp -d "$camera_dir/captures/gemini-$(date +%Y%m%d-%H%M%S).XXXXXX")
source /opt/ros/jazzy/setup.bash
source "$camera_dir/../install/local_setup.bash"
python3 -u collect_livox.py "$capture" 18 > "$capture/livox-capture.log" 2>&1 &
collector=$!
depth_status=0
sdk="$camera_dir/sdk/v1.10.37"
LD_LIBRARY_PATH="$sdk/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" timeout 28s ./capture-depth "$capture" > "$capture/orbbec-capture.log" 2>&1 || depth_status=$?
wait "$collector"
if [ "$depth_status" -ne 0 ]; then
    tail -18 "$capture/orbbec-capture.log" >&2
    exit "$depth_status"
fi
python3 render_depth.py "$capture"
cat "$capture/lidar-capture.json"
printf '%s\n' "$capture" > latest-capture-path.txt
