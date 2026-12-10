#!/usr/bin/env bash
# ==============================================================================
# Interactive Gazebo World Selector & Launcher (scripts/ wrapper)
# ==============================================================================
# Delegates to worlds/launch_world.sh.
# Usage:
#   ./scripts/launch_world.sh
#   ./scripts/launch_world.sh --list
#   ./scripts/launch_world.sh --world "final_world_R&A.world"
#   ./scripts/launch_world.sh --with-rover
#   ./scripts/launch_world.sh --with-gui
# ==============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

exec bash "$WORKSPACE_ROOT/worlds/launch_world.sh" "$@"
