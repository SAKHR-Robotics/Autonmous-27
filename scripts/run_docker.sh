#!/usr/bin/env bash
# ==============================================================================
# Start the Autonomous-27 Laptop Dev/Operator Docker Container (autonomous27:gui)
# ==============================================================================
# Wrapper delegating to docker/run_docker.sh.
# Usage:
#   ./scripts/run_docker.sh
#   ROS_DOMAIN_ID=42 ./scripts/run_docker.sh
# ==============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

exec bash "$WORKSPACE_ROOT/docker/run_docker.sh" "$@"
