#!/usr/bin/env bash
# Launch the GUI entirely in the project's Jazzy/Harmonic environment.
set -e
CONTROL_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DOCKER_DIR="$(cd "$CONTROL_DIR/../docker" && pwd)"
: "${DISPLAY:?Run this from your desktop session with DISPLAY set}"
if [[ -z "${XAUTHORITY:-}" ]]; then
    if [[ -f "${XDG_RUNTIME_DIR:-/run/user/$(id -u)}/gdm/Xauthority" ]]; then
        export XAUTHORITY="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}/gdm/Xauthority"
    elif [[ -f "$HOME/.Xauthority" ]]; then
        export XAUTHORITY="$HOME/.Xauthority"
    fi
fi
if [[ ! -r "${XAUTHORITY:-}" ]]; then
    echo 'Set XAUTHORITY to your desktop Xauthority file before launching.' >&2
    exit 2
fi
if ! docker image inspect autonomous27:jazzy >/dev/null 2>&1; then
    echo 'Build the existing autonomous27:jazzy base image using docker/Dockerfile first.' >&2
    exit 2
fi
if ! docker image inspect autonomous27:gui >/dev/null 2>&1; then
    docker build -t autonomous27:gui -f "$DOCKER_DIR/Dockerfile.gui" "$DOCKER_DIR"
fi

if [[ "${1:-}" == --select ]]; then
    # The chooser runs in the Jazzy image. Exit 42 selects manual Gazebo and 43 selects supervised Gazebo.
    result=0
    ROVER_ROS_DOMAIN_ID=0 python3 "$CONTROL_DIR/../scripts/deployment/drive_session.py" \
        "$DOCKER_DIR/compose.gui.yaml" || result=$?
    case "$result" in
        42) export ROVER_ROS_DOMAIN_ID=174 ROVER_GUI_PROFILE=gazebo-teleop ;;
        43) export ROVER_GUI_PROFILE=supervised-sim ;;
        *) exit "$result" ;;
    esac
    shift
fi

while [[ $# -gt 0 ]]; do
    case "$1" in
        --world|-w)
            export ROVER_WORLD="$2"
            shift 2
            ;;
        --profile)
            export ROVER_GUI_PROFILE="$2"
            shift 2
            ;;
        *)
            echo "Unknown argument: $1" >&2
            exit 2
            ;;
    esac
done

if [[ "${ROVER_GUI_PROFILE:-}" == supervised-sim ]]; then
    export ROVER_ROS_DOMAIN_ID=175
    export ROVER_WORLD="${ROVER_WORLD:-final_world_R&A.world}"
fi

exec docker compose -f "$DOCKER_DIR/compose.gui.yaml" up --abort-on-container-exit
