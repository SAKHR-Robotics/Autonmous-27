#!/usr/bin/env bash
set -e
source /workspace/scripts/common/build_overlay.sh supervised-sim
printf '%s\n' "$ROVER_WORLD" > /run/shakhr/world
exec ros2 launch /workspace/Bringup/launch/simulation.launch.py "world:=$ROVER_WORLD" "$@"
