#!/usr/bin/env bash
# Private SSH stream-local forwarding. No TCP listener or local ROS processes.
set -euo pipefail
host="${JETSON_HOST:-orin}"
gui="${ROVER_GUI_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)/GUI}"
[[ -f "$gui/RUN_GUI.sh" ]] || { echo "Set ROVER_GUI_DIR to the sibling GUI checkout." >&2; exit 1; }
folder="$(mktemp -d /tmp/shakhr.XXXXXXXX)"
cleanup() {
    ssh -S "$folder/master" -O exit -- "$host" >/dev/null 2>&1 || true
    rm -f "$folder/drive.sock" "$folder/master"
    rmdir "$folder"
}
trap cleanup EXIT
ssh -M -S "$folder/master" -o ServerAliveInterval=5 -o ServerAliveCountMax=2 -fNT -- "$host"
remote="$(ssh -S "$folder/master" -- "$host" 'test -S "$HOME/.shakhr/run/drive.sock" && echo "$HOME/.shakhr/run/drive.sock"')" || {
    echo 'No Jetson drive socket. Start telemetry or check deploy.sh logs.' >&2
    exit 1
}
ssh -S "$folder/master" -O forward -L "$folder/drive.sock:$remote" -- "$host"
args=(--jetson-socket "$folder/drive.sock")
if [[ "${1:-}" == diagnostics ]]; then args+=(--diagnostics); fi
bash "$gui/RUN_GUI.sh" "${args[@]}"
