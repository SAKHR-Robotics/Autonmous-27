#!/usr/bin/env bash
# Desktop entry point. The operator chooses a fixed backend before ROS starts.
set -eu
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec bash "$root/Control/scripts/run_gui_docker.sh" --select
