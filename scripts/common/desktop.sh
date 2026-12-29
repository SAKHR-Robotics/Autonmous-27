#!/usr/bin/env bash
# Sourced by desktop launchers only. No ROS or hardware startup here.
DOCKER_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../docker" && pwd)"
if ! command -v docker >/dev/null 2>&1; then
    echo "Run the desktop launcher on the host with Docker installed." >&2
    exit 2
fi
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
