#!/usr/bin/env bash
# Laptop bench session. This profile exclusively owns the local USB connection.
set -eu
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
mode="${1:-manual}"
if (( $# > 1 )) || [[ "$mode" != manual && "$mode" != monitor ]]; then
    echo "Usage: scripts/bench/start.sh [manual|monitor]"
    echo "Both modes use local USB and start disarmed. Monitor adds navigation preview."
    if [[ "$mode" == --help || "$mode" == -h ]]; then exit 0; fi
    exit 2
fi
source "$here/../common/desktop.sh"
export ROVER_ROS_DOMAIN_ID=0
exec python3 "$here/drive_session.py" "$DOCKER_DIR/compose.gui.yaml" "$mode"
