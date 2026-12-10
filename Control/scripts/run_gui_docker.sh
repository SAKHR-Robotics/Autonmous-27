#!/usr/bin/env bash
# Launch Phase 1 entirely in the project's Jazzy/Harmonic environment.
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

WS_ROOT="$(cd "$CONTROL_DIR/.." && pwd)"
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
        --choose-world)
            if [[ -f "$WS_ROOT/worlds/launch_world.sh" ]]; then
                mapfile -t WORLD_LIST < <(bash "$WS_ROOT/worlds/launch_world.sh" --list)
                if [[ ${#WORLD_LIST[@]} -gt 0 ]]; then
                    echo "Select World for Docker Session:"
                    for i in "${!WORLD_LIST[@]}"; do
                        echo "  [$((i + 1))] ${WORLD_LIST[$i]}"
                    done
                    read -r -p "Choose world [1-${#WORLD_LIST[@]}] (default 1): " wchoice
                    wchoice="${wchoice:-1}"
                    if [[ "$wchoice" =~ ^[0-9]+$ && "$wchoice" -ge 1 && "$wchoice" -le "${#WORLD_LIST[@]}" ]]; then
                        export ROVER_WORLD="${WORLD_LIST[$((wchoice - 1))]}"
                    else
                        export ROVER_WORLD="${WORLD_LIST[0]}"
                    fi
                fi
            fi
            shift
            ;;
        *)
            shift
            ;;
    esac
done

exec docker compose -f "$DOCKER_DIR/compose.gui.yaml" up --abort-on-container-exit
