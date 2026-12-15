#!/usr/bin/env bash
set -eo pipefail
workspace="$(cd -- "$(dirname -- "$0")" && pwd)"
source /opt/ros/jazzy/setup.bash
source "$workspace/install/local_setup.bash"
exec 9>"${XDG_RUNTIME_DIR:-/run/user/$UID}/fast-lio2-dense-view.lock"
if ! flock -n 9; then exit 0; fi
if ! pgrep -u "$UID" -x fastlio_mapping >/dev/null; then
    notify-send "Livox 高密度点云" "请先启动 FAST-LIO2 点云。"
    exit 1
fi
OPENBLAS_NUM_THREADS=1 python3 "$workspace/camera/livox_dense_view.py" &
bridge=$!
rviz2 -d "$workspace/config/livox-dense-view.rviz" --ros-args -r __node:=livox_dense_rviz &
viewer=$!
cleanup() {
    kill "$bridge" "$viewer" 2>/dev/null || true
    wait "$bridge" "$viewer" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
wait -n "$bridge" "$viewer"
