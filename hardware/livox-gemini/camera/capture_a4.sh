#!/usr/bin/env bash
set -eo pipefail

camera="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
mode="${1:-}"
session="${2:-}"
case "$mode" in
    background) name=background ;;
    shot) name="${3:-}" ;;
    *) name="" ;;
esac
if [[ -z "$session" || ! "$name" =~ ^[a-zA-Z0-9][a-zA-Z0-9_-]*$ || ( "$mode" == shot && "$name" == background ) ]]; then
    printf 'Usage\n  %s background SESSION\n  %s shot SESSION POSE_NAME\n' "$0" "$0" >&2
    exit 2
fi
if [[ "$(cat /sys/class/net/enp48s0/carrier 2>/dev/null || true)" != 1 ]]; then
    printf '%s\n' 'The Livox Ethernet link is down.' >&2
    exit 1
fi

mkdir -p -- "$session"
session="$(cd -- "$session" && pwd)"
exec 9>"${XDG_RUNTIME_DIR:-/run/user/$UID}/fast-lio2-a4-capture.lock"
if ! flock -n 9; then
    printf '%s\n' 'A calibration capture is already in progress.' >&2
    exit 1
fi
if [[ -e "$session/$name" ]]; then
    printf 'This capture already exists: %s\n' "$session/$name" >&2
    exit 1
fi

source /opt/ros/jazzy/setup.bash
source "$camera/../install/local_setup.bash"
capture="$(mktemp -d -- "$session/.$name.XXXXXX")"
printf '%s\n' 'Keep the LiDAR, camera and target still for 18 seconds.'
python3 -u "$camera/collect_livox.py" "$capture" 18 >"$capture/livox.log" 2>&1 &
collector=$!
trap 'kill "$collector" 2>/dev/null || true' EXIT

# Sequence the RGB exposure after the first real scan so the fitting window overlaps it.
for ((attempt=0; attempt<100; attempt++)); do
    if grep -q '^Receiving Livox scans' "$capture/livox.log" || ! kill -0 "$collector" 2>/dev/null; then
        break
    fi
    sleep .1
done
camera_status=0
timeout 20s python3 "$camera/rgb_livox.py" "$capture" >"$capture/gemini.log" 2>&1 || camera_status=$?
lidar_status=0
wait "$collector" || lidar_status=$?
trap - EXIT
if (( lidar_status != 0 || camera_status != 0 )); then
    printf 'Capture failed. Logs: %s\n' "$capture" >&2
    tail -n 5 "$capture/livox.log" >&2
    if (( camera_status != 0 )); then tail -n 8 "$capture/gemini.log" >&2; fi
    exit 1
fi

mv -T -- "$capture" "$session/$name"
cat -- "$session/$name/lidar-capture.json"
printf 'Saved: %s\n' "$session/$name"
