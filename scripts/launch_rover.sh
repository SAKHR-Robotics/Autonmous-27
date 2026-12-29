#!/usr/bin/env bash
# Desktop entry point. The operator chooses a fixed backend before ROS starts.
set -eu
if ! command -v docker >/dev/null 2>&1; then
    echo "Run bash scripts/launch_rover.sh on the desktop host with Docker installed, outside the development container." >&2
    exit 2
fi
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec bash "$root/Control/scripts/run_gui_docker.sh" --select
