#!/usr/bin/env bash
# Existing desktop shortcut defaults to the standalone Gazebo manual guard.
set -eu
scripts="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../scripts" && pwd)"
if [[ "${1:-}" == --select ]]; then
    shift
    exec "$scripts/launch_rover.sh" "$@"
fi
exec "$scripts/simulation/start.sh" --profile "${ROVER_GUI_PROFILE:-gazebo-teleop}" "$@"
