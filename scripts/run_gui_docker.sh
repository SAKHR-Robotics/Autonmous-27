#!/usr/bin/env bash
# ==============================================================================
# Launch Gazebo + MarsRover1 + New Control Station GUI in Docker
# ==============================================================================
# Wrapper around Control/scripts/run_gui_docker.sh so all launchers live in scripts/.
# Usage:
#   ./scripts/run_gui_docker.sh
#   ./scripts/run_gui_docker.sh --choose-world --profile full-sim
#   ./scripts/run_gui_docker.sh --world "final_world_R&A.world"
# ==============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

exec bash "$WORKSPACE_ROOT/Control/scripts/run_gui_docker.sh" "$@"
