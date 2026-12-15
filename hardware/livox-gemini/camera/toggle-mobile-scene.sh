#!/usr/bin/env bash
set -eo pipefail
camera="$(cd -- "$(dirname -- "$0")" && pwd)"
workspace="$(dirname -- "$camera")"
unit=gemini-livox-mobile-map.service
exec 9>"${XDG_RUNTIME_DIR:-/run/user/$UID}/gemini-livox-mobile-toggle.lock"
flock 9
if systemctl --user is-active --quiet "$unit"; then
    systemctl --user stop "$unit"
    exit
fi
args=()
for name in DISPLAY WAYLAND_DISPLAY XAUTHORITY XDG_RUNTIME_DIR DBUS_SESSION_BUS_ADDRESS; do
    if [[ -n "${!name:-}" ]]; then args+=("--setenv=$name=${!name}"); fi
done
systemd-run --user --quiet --collect --unit="$unit" --property=Type=exec \
    --property=KillMode=mixed --property=TimeoutStopSec=50s \
    --working-directory="$workspace" "${args[@]}" "$camera/run-mobile-scene.sh"
