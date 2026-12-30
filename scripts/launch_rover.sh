#!/usr/bin/env bash
# Desktop selector and shortcuts. Keep the old --rover shortcut.
set -eu
scripts="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
case "${1:-}" in
    jetson) exec "$scripts/deployment/connect.sh" ;;
    simulation) shift; exec "$scripts/simulation/start.sh" "$@" ;;
    physical) shift; exec "$scripts/deployment/start.sh" "$@" ;;
    ""|--rover)
        source "$scripts/common/desktop.sh"
        result=0
        ROVER_ROS_DOMAIN_ID=0 python3 "$scripts/deployment/drive_session.py" \
            "$DOCKER_DIR/compose.gui.yaml" || result=$?
        # The selector exits with 43 after choosing Gazebo, releasing the USB socket.
        if [[ "$result" == 43 ]]; then
            exec "$scripts/simulation/start.sh"
        fi
        exit "$result"
        ;;
    -h|--help) ;;
    *) echo "Unknown mode: $1" >&2; exit 2 ;;
esac
cat <<'HELP'
Usage: scripts/launch_rover.sh [simulation|physical|jetson]
  no arguments              Open the desktop selector
  jetson                    Open the GUI over SSH (JETSON_HOST defaults to orin)
  simulation [--world FILE] Start supervised Gazebo on domain 175
  physical [manual|monitor] Start local USB control disarmed on domain 0
                            Monitor adds mapping and Nav2 preview only
HELP
