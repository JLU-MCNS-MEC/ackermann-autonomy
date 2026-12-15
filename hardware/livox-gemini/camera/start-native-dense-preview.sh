#!/usr/bin/env bash
set -eo pipefail
camera="$(cd -- "$(dirname -- "$0")" && pwd)"
source /opt/ros/jazzy/setup.bash
source "$camera/../install/local_setup.bash"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 "$camera/native_dense_preview.py" &
publisher=$!
rviz2 -d "$camera/native_dense_live.rviz" --ros-args -r __node:=gemini_native_dense_rviz &
viewer=$!
cleanup() {
    kill "$publisher" "$viewer" 2>/dev/null || true
    wait "$publisher" "$viewer" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
wait -n "$publisher" "$viewer"
