#!/usr/bin/env bash
# Simulation container entry point. No USB socket or drive agent.
set -e
source /workspace/scripts/common/build_overlay.sh "$ROVER_GUI_PROFILE"
exec bash /workspace/Control/scripts/run_gui_teleop.sh \
    gui_dir:=/gui gui_python:=/usr/bin/python3 \
    "rocker_suspension:=${ROVER_ROCKER:-false}" "world:=$ROVER_WORLD" "gui_profile:=$ROVER_GUI_PROFILE"
