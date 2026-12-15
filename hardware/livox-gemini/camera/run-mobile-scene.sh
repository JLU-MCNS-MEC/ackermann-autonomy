#!/usr/bin/env bash
set -eo pipefail
camera="$(cd -- "$(dirname -- "$0")" && pwd)"
workspace="$(dirname -- "$camera")"
source /opt/ros/jazzy/setup.bash
source "$workspace/install/local_setup.bash"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export AMENT_PREFIX_PATH="$camera/.mobile-deps/renderer:$AMENT_PREFIX_PATH"
report() { notify-send --app-name="移动三维建图" "移动三维建图" "$1" >/dev/null 2>&1 || true; }
if [[ ! -s "$camera/.mobile-deps/renderer/lib/libmobile_display.so" ]] ||
   ! "$camera/.mobile-deps/venv/bin/python" -c 'import sys; sys.path.insert(0, sys.argv[1]); import mobile_cloud' "$camera"; then
    report "正在编译移动建图模块。"
    if ! "$camera/mobile_native/build.sh" > "$workspace/logs/mobile-native-build.log" 2>&1; then
        report "移动建图模块编译失败，请查看 logs/mobile-native-build.log。"
        exit 1
    fi
fi
mapper="" viewer="" camera_process=""
cleanup() {
    trap - EXIT
    if [[ -n "$mapper" ]]; then
        kill -TERM "$mapper" 2>/dev/null || true
        wait "$mapper" || true
    fi
    if [[ -n "$viewer" ]]; then
        kill "$viewer" 2>/dev/null || true
        wait "$viewer" 2>/dev/null || true
    fi
    if [[ -n "$camera_process" ]]; then
        kill "$camera_process" 2>/dev/null || true
        wait "$camera_process" 2>/dev/null || true
    fi
    report "建图已结束。已自动导出的场景可在「文档 / 三维场景」查看。"
}
trap cleanup EXIT
trap 'exit 0' INT TERM
if ! pgrep -u "$UID" -x fastlio_mapping >/dev/null; then
    "$workspace/start-pointcloud.sh" &
fi
# The dense comparison preview owns the camera while its window is open.
if systemctl --user is-active --quiet gemini-native-dense-live.service; then
    systemctl --user stop gemini-native-dense-live.service
fi
runtime_dir="$XDG_RUNTIME_DIR"
if (flock -n 8) 8>"$runtime_dir/gemini-livox-live-view.lock"; then
    "$camera/start-live-fusion.sh" --headless &
    camera_process=$!
fi
"$camera/.mobile-deps/venv/bin/python" "$camera/mobile_scene.py" &
mapper=$!
rviz2 -d "$camera/mobile_scene.rviz" --ros-args -r __node:=gemini_mobile_rviz &
viewer=$!
report "正在等待传感器并自动累积场景。移动小车扫描，关闭地图窗口结束。"
wait -n "$mapper" "$viewer"
