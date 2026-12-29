#!/usr/bin/env bash
# Run inside the managed physical GUI container.
set -e
source /workspace/scripts/common/build_overlay.sh physical-monitor
echo "Launching competition modules"
exec ros2 launch /workspace/scripts/deployment/competition.launch.py
