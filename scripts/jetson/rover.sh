#!/usr/bin/env bash
# Run on the Orin. This script only manages the dedicated Compose project.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd -P)"
cd "$root"
state="$HOME/.shakhr"
umask 077
mkdir -p "$state/run"
export ROVER_UID="$(id -u)" ROVER_GID="$(id -g)"
export ROVER_RELEASE="$(basename "$root")"
compose=(docker compose -p shakhr-jetson -f "$root/docker/compose.jetson.yaml")
if [[ -f "$state/agents.json" && "${1:-status}" != build ]]; then
    compose+=(-f "$state/agents.json")
fi
case "${1:-status}" in
    build)
        [[ "$(uname -m)" == aarch64 ]] || { echo 'Expected an ARM64 Orin.' >&2; exit 1; }
        docker compose version
        docker pull microros/micro-ros-agent:jazzy
        "${compose[@]}" build drive
        ;;
    telemetry|manual)
        exec 9>"$state/install.lock"
        flock -n 9 || { echo 'Jetson deployment in progress.' >&2; exit 1; }
        active="$("${compose[@]}" ps -q)"
        if [[ -n "$active" ]]; then
            echo 'Disarm and stop the running Jetson session before changing profiles.' >&2
            exit 1
        fi
        selection=drive
        case "$*" in
            manual|telemetry) ;;
            "telemetry --all") selection=all ;;
            "telemetry --board "*) [[ $# == 3 && "$2" == --board ]] || exit 2; selection=$3 ;;
            *) echo 'Use telemetry [--board NAME | --all] or manual' >&2; exit 2 ;;
        esac
        PYTHONPATH="$root/Supervisor" PYTHONDONTWRITEBYTECODE=1 \
            python3 Hardware/micro_ros/agents.py "$1" "$selection"
        compose=(docker compose -p shakhr-jetson -f "$root/docker/compose.jetson.yaml" -f "$state/agents.json")
        if [[ -S "$state/run/drive.sock" ]]; then
            rm "$state/run/drive.sock"
        fi
        echo "Starting $1 for $selection"
        "${compose[@]}" up -d --no-build --force-recreate
        for attempt in {1..20}; do
            if [[ -S "$state/run/drive.sock" ]]; then
                echo 'Gateway socket present. Confirm live STM feedback in the GUI.'
                exit 0
            fi
            sleep .5
        done
        echo 'Gateway did not become available. Check logs and stop the project.' >&2
        exit 1
        ;;
    stop)
        exec 9>"$state/install.lock"
        flock -n 9 || { echo 'Jetson deployment in progress.' >&2; exit 1; }
        "${compose[@]}" down
        ;;
    status)
        echo "Release $ROVER_RELEASE"
        "${compose[@]}" ps -a
        "${compose[@]}" logs --tail=6 drive
        ;;
    logs) "${compose[@]}" logs --tail=100 ;;
    enter) exec "${compose[@]}" exec drive bash -c 'source /opt/ros/jazzy/setup.bash && exec bash' ;;
    *) echo 'Usage: rover.sh build | telemetry [--board NAME | --all] | manual | stop | status | logs | enter' >&2; exit 2 ;;
esac
