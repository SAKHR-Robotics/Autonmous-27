#!/usr/bin/env bash
# Compatibility for old desktop shortcuts, including --rover.
gui="${ROVER_GUI_DIR:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)/GUI}"
if [[ ${1:-} == --rover ]]; then shift; fi
exec bash "$gui/launch_gui.sh" "$@"
