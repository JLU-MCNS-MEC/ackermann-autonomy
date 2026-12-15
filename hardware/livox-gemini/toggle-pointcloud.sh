#!/usr/bin/env bash
set -euo pipefail

workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
configuration="$workspace/config/fastlio-dense.rviz"
viewer_unit="fast-lio2-rviz-toggle.service"
title="FAST-LIO2 点云开关"

report() {
    printf '%s\n' "$1"
    if [[ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
        notify-send --app-name="$title" "$title" "$1" >/dev/null 2>&1 || true
    fi
}

fail() {
    report "$1" >&2
    exit 1
}

active_units() {
    systemctl --user list-units --type=service --state=active,activating,deactivating \
        --no-legend --no-pager --plain "$@" | awk '{print $1}'
}

backend_units() {
    active_units fast-lio2-live.service 'fast-lio2-desktop-*.service'
}

viewer_units() {
    active_units 'fast-lio2-rviz-*.service'
}

viewer_pids() {
    local pid argument
    local -a arguments

    while IFS= read -r pid; do
        if ! mapfile -d '' -t arguments 2>/dev/null < "/proc/$pid/cmdline"; then
            continue
        fi
        for argument in "${arguments[@]}"; do
            if [[ "$argument" == "$configuration" || "$argument" == "$workspace/install/fast_lio/share/fast_lio/rviz/fastlio.rviz" ]]; then
                printf '%s\n' "$pid"
                break
            fi
        done
    done < <(pgrep -u "$UID" -x rviz2 || true)
}

start_program() {
    if [[ -n "$(viewer_pids)" || -n "$(viewer_units)" ]]; then
        report "点云窗口已打开或正在启动。"
        return
    fi

    local name
    local -a environment=()
    for name in DISPLAY WAYLAND_DISPLAY XAUTHORITY XDG_RUNTIME_DIR DBUS_SESSION_BUS_ADDRESS; do
        if [[ -n "${!name:-}" ]]; then
            environment+=("--setenv=$name=${!name}")
        fi
    done

    systemd-run --user --quiet --collect --unit="$viewer_unit" --property=Type=exec \
        --working-directory="$workspace" "${environment[@]}" "$workspace/start-pointcloud.sh" ||
        fail "启动失败，请查看 $workspace/logs/desktop-launch.log。"

    local attempt
    for attempt in {1..40}; do
        if [[ -n "$(viewer_pids)" ]]; then
            if [[ -r /sys/class/net/enp48s0/carrier && "$(cat /sys/class/net/enp48s0/carrier 2>/dev/null || true)" == 0 ]]; then
                report "点云已启动。雷达网口当前无物理链路，暂时收不到新点云。"
            else
                report "FAST-LIO2 点云已启动。"
            fi
            return
        fi
        systemctl --user is-active --quiet "$viewer_unit" ||
            fail "点云窗口未能启动，请查看 $workspace/logs/desktop-launch.log。"
        sleep 0.25
    done

    report "点云启动请求已提交，正在打开 RViz2。"
}

stop_program() {
    local units viewer backend pid
    viewer="$(viewer_units)" || fail "无法查询 RViz2 服务。"
    backend="$(backend_units)" || fail "无法查询 FAST-LIO2 服务。"
    units="$(printf '%s\n%s\n' "$viewer" "$backend" | awk 'NF')"
    if [[ -n "$units" ]]; then
        local -a running_units
        mapfile -t running_units <<< "$units"
        systemctl --user stop "${running_units[@]}" || fail "停止 FAST-LIO2 服务失败。"
    fi

    # A viewer opened by the original desktop shortcut can be outside these units.
    while IFS= read -r pid; do
        if [[ -n "$pid" ]] && ! kill -TERM "$pid" 2>/dev/null && kill -0 "$pid" 2>/dev/null; then
            fail "无法关闭 RViz2 点云窗口。"
        fi
    done < <(viewer_pids)
    report "FAST-LIO2 点云已停止。"
}

mode="${1:-toggle}"
case "$mode" in
    toggle|start|stop|status) ;;
    *)
        printf '用法  %s [toggle|start|stop|status]\n' "$0" >&2
        exit 2
        ;;
esac

runtime="${XDG_RUNTIME_DIR:-/run/user/$UID}"
exec 9>"$runtime/fast-lio2-pointcloud-toggle.lock"
if ! flock -n 9; then
    report "FAST-LIO2 正在切换，请稍等。"
    exit 0
fi

if [[ "$mode" == toggle || "$mode" == status ]]; then
    backend="$(backend_units)" || fail "无法连接用户服务管理器。"
    viewer="$(viewer_units)" || fail "无法连接用户服务管理器。"
    pids="$(viewer_pids)"
    if [[ "$mode" == status ]]; then
        if [[ -n "$backend" ]]; then printf '%s\n' "建图及雷达驱动服务已启动"; else printf '%s\n' "建图及雷达驱动服务已停止"; fi
        if [[ -n "$viewer$pids" ]]; then printf '%s\n' "RViz2 已打开或正在启动"; else printf '%s\n' "RViz2 已关闭"; fi
        exit 0
    fi
    if [[ -n "$backend$viewer$pids" ]]; then
        mode=stop
    else
        mode=start
    fi
fi

case "$mode" in
    start) start_program ;;
    stop) stop_program ;;
esac
