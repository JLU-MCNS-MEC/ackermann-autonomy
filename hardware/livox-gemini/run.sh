#!/usr/bin/env bash
set -eo pipefail

workspace="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if ! ip -o -4 addr show dev enp48s0 | awk '$4 == "192.168.1.5/24" { found = 1 } END { exit !found }'; then
    printf '%s\n' 'The Livox interface enp48s0 needs IPv4 address 192.168.1.5/24.' >&2
    exit 1
fi

source /opt/ros/jazzy/setup.bash
source "$workspace/install/local_setup.bash"
export LD_LIBRARY_PATH="$workspace/vendor/livox-sdk2-install/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
exec ros2 launch "$workspace/config/mid360s.launch.py" "$@"
