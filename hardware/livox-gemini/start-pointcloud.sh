#!/usr/bin/env bash
set -eo pipefail

workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
configuration="$workspace/config/fastlio-dense.rviz"
title="FAST-LIO2 点云"
mkdir -p "$workspace/logs"
exec >> "$workspace/logs/desktop-launch.log" 2>&1

notify() {
    notify-send --app-name="$title" "$title" "$1" || true
}

fail() {
    printf '%s\n' "$1" >&2
    notify "$1"
    exit 1
}

exec 9>"${XDG_RUNTIME_DIR:-/run/user/$UID}/fast-lio2-pointcloud.lock"
if ! flock -n 9; then
    notify "RViz2 已经打开或正在启动。"
    exit 0
fi

printf '\n[%s] Starting FAST-LIO2 desktop launcher.\n' "$(date -Iseconds)"
addresses="$(ip -o -4 addr show dev enp48s0)" || fail "找不到雷达网口 enp48s0。"
if ! awk '$4 == "192.168.1.5/24" { found = 1 } END { exit !found }' <<< "$addresses"; then
    if [ -n "$addresses" ]; then
        fail "雷达网口已有其他 IPv4 地址，请先切换到 FAST-LIO2 Livox 连接。"
    fi
    nmcli --wait 20 connection up id "FAST-LIO2 Livox" ifname enp48s0 ||
        fail "无法连接雷达网口，请检查网线和雷达电源。"
fi

if ! systemctl --user is-active --quiet fast-lio2-live.service &&
   ! pgrep -u "$UID" -x fastlio_mapping >/dev/null; then
    systemd-run --user --quiet --collect --unit="fast-lio2-desktop-$$" --property=Type=exec         --description="FAST-LIO2 and Livox MID-360S" --working-directory="$workspace" "$workspace/run.sh" ||
        fail "FAST-LIO2 启动失败，请查看启动日志。"
else
    printf 'Reusing the running FAST-LIO2 backend.\n'
fi

if pgrep -a -u "$UID" -x rviz2 | grep -F -- "$configuration" >/dev/null; then
    printf 'The point cloud viewer is already open.\n'
    notify "点云窗口已打开，可从任务栏切换到 RViz2。"
    exit 0
fi

source /opt/ros/jazzy/setup.bash
source "$workspace/install/local_setup.bash"
OPENBLAS_NUM_THREADS=1 python3 "$workspace/camera/livox_dense_view.py" --ros-args -r __node:=fastlio_full_scan_view -r /livox/raw_dense_view:=/fast_lio/full_scan_view &
bridge=$!
trap 'kill "$bridge" 2>/dev/null || true' EXIT
rviz2 -d "$configuration" || fail "RViz2 启动失败，请查看启动日志。"
