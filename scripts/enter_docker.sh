#!/usr/bin/env bash
# ==============================================================================
# Enter the Running Autonomous-27 Dev/Operator Docker Container
# ==============================================================================
# Wrapper delegating to docker/enter_docker.sh.
# Usage:
#   ./scripts/enter_docker.sh
#   ./scripts/enter_docker.sh ros2 topic list
# ==============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

exec bash "$WORKSPACE_ROOT/docker/enter_docker.sh" "$@"
