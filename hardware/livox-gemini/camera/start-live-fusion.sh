#!/usr/bin/env bash
set -eo pipefail

camera="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
workspace="$(dirname -- "$camera")"
mkdir -p "$workspace/logs"
exec >> "$workspace/logs/live-gemini-livox.log" 2>&1
runtime="${XDG_RUNTIME_DIR:-/run/user/$UID}"
source /opt/ros/jazzy/setup.bash
source "$workspace/install/local_setup.bash"
if [[ "${1:-}" != --headless ]]; then
    exec 8>"$runtime/gemini-livox-rviz.lock"
    if ! flock -n 8; then
        notify-send "实时彩色点云" "预览窗口已经打开。" || true
        exit 0
    fi
fi
exec 9>"$runtime/gemini-livox-live-view.lock"
if ! flock -n 9; then
    if [[ "${1:-}" == --headless ]]; then exit 0; fi
    # Mobile mapping already owns the camera. Attach a viewer to its live cloud.
    exec rviz2 -d "$camera/live_gemini_livox.rviz" --ros-args -r __node:=gemini_livox_rviz
fi

printf '\n[%s] Starting Gemini Pro and Livox live preview.\n' "$(date -Iseconds)"
if [[ "${1:-}" == --headless ]]; then
    export OPENBLAS_NUM_THREADS=1
    exec python3 "$camera/live_fusion.py"
fi
OPENBLAS_NUM_THREADS=1 python3 "$camera/live_fusion.py" &
publisher=$!
rviz2 -d "$camera/live_gemini_livox.rviz" --ros-args -r __node:=gemini_livox_rviz &
viewer=$!
cleanup() {
    kill "$publisher" "$viewer" 2>/dev/null || true
    wait "$publisher" "$viewer" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
if ! wait -n "$publisher" "$viewer"; then
    notify-send "实时彩色点云" "预览进程已退出，请查看 live-gemini-livox.log。" || true
    exit 1
fi
