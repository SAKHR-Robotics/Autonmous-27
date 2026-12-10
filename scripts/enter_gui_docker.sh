#!/usr/bin/env bash
# ==============================================================================
# Enter the Running autonomous27:gui Docker Container Shell
# ==============================================================================
# Opens an interactive bash shell inside the running GUI/Simulation container
# with ROS 2 Jazzy and /tmp/gui_ws overlay sourced.
# Usage:
#   ./scripts/enter_gui_docker.sh                 # Open interactive bash shell
#   ./scripts/enter_gui_docker.sh ros2 topic list # Run a command inside container
# ==============================================================================

set -e

if ! docker ps >/dev/null 2>&1; then
    if sg docker -c "docker ps" >/dev/null 2>&1; then
        exec sg docker -c "$0 $*"
    else
        echo "Docker permission denied for your current user." >&2
        echo "Run 'newgrp docker' or re-run with sudo." >&2
        exit 1
    fi
fi

CONTAINER_ID="$(docker ps -q -f ancestor=autonomous27:gui | head -n 1)"
if [ -z "$CONTAINER_ID" ]; then
    CONTAINER_ID="$(docker ps -q --filter "name=gui_teleop" | head -n 1)"
fi

if [ -z "$CONTAINER_ID" ]; then
    SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
    echo "No running autonomous27:gui container found." >&2
    echo "Start it first with: bash \"$SCRIPT_DIR/run_gui_docker.sh\" --choose-world" >&2
    exit 1
fi

if [ $# -gt 0 ]; then
    exec docker exec -it "$CONTAINER_ID" bash -lc \
        'source /opt/ros/jazzy/setup.bash; [ -f /tmp/gui_ws/install/setup.bash ] && source /tmp/gui_ws/install/setup.bash; "$@"' \
        -- "$@"
else
    exec docker exec -it "$CONTAINER_ID" bash -lc \
        'source /opt/ros/jazzy/setup.bash; [ -f /tmp/gui_ws/install/setup.bash ] && source /tmp/gui_ws/install/setup.bash; exec bash'
fi
