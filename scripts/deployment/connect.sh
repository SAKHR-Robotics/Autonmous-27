#!/usr/bin/env bash
# Private SSH stream-local forwarding. No TCP listener or local ROS processes.
set -euo pipefail
gui="${ROVER_GUI_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)/GUI}"
args=(jetson)
if [[ ${1:-} == diagnostics ]]; then args+=(--diagnostics); fi
exec bash "$gui/launch_gui.sh" "${args[@]}"
