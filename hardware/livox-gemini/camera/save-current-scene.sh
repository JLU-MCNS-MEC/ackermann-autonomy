#!/usr/bin/env bash
set -eo pipefail
camera="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/jazzy/setup.bash
source "$camera/../install/local_setup.bash"
exec python3 "$camera/save_scene_client.py" "$@"
