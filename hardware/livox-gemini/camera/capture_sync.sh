#!/usr/bin/env bash
set -eo pipefail

camera="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
directory="${1:-}"
seconds="${2:-10}"
mode="${3:-}"
if [[ -z "$directory" || ( -n "$mode" && "$mode" != --motion && "$mode" != --rgb-motion ) ]]; then
    printf 'Usage  %s DIRECTORY [SECONDS] [--motion|--rgb-motion]\n' "$0" >&2
    exit 2
fi
if [[ "$(cat /sys/class/net/enp48s0/carrier 2>/dev/null || true)" != 1 ]]; then
    printf '%s\n' 'The Livox Ethernet link is down.' >&2
    exit 1
fi
mkdir -p -- "$directory"
directory="$(cd -- "$directory" && pwd)"
if [[ -e "$directory/rgb-timestamps.csv" || -e "$directory/lidar-timestamps.csv" ]]; then
    printf '%s\n' 'Use a fresh synchronization capture directory.' >&2
    exit 2
fi

exec 9>"${XDG_RUNTIME_DIR:-/run/user/$UID}/fast-lio2-a4-capture.lock"
flock -n 9 || { printf '%s\n' 'The camera is already in use for capture.' >&2; exit 1; }
source /opt/ros/jazzy/setup.bash
source "$camera/../install/local_setup.bash"
options=()
if [[ -n "$mode" ]]; then options+=(--motion); fi
if [[ "$mode" == --rgb-motion ]]; then options+=(--full-scan); fi

python3 "$camera/record_livox_sync.py" "$directory" "$seconds" "${options[@]}" >"$directory/livox.log" 2>&1 &
collector=$!
trap 'kill "$collector" 2>/dev/null || true' EXIT
camera_status=0
if [[ "$mode" == --rgb-motion ]]; then
    timeout 40s python3 "$camera/record_color_sync.py" "$directory" "$seconds" >"$directory/rgb.log" 2>&1 || camera_status=$?
else
    sdk="$camera/sdk/v1.10.37"
    timeout 40s env LD_LIBRARY_PATH="$sdk/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" \
        "$camera/record-rgb-sync" "$directory" "$seconds" "${options[@]}" >"$directory/rgb.log" 2>&1 || camera_status=$?
fi
lidar_status=0
wait "$collector" || lidar_status=$?
trap - EXIT
if (( camera_status || lidar_status )); then
    tail -n 10 "$directory/rgb.log" "$directory/livox.log" >&2
    exit 1
fi
printf 'Saved sensor timing data in %s\n' "$directory"
