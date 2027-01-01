#!/usr/bin/env bash
# Run on the Orin. This script only manages the dedicated Compose project.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd -P)"
cd "$root"
state="$HOME/.shakhr"
umask 077
mkdir -p "$state/run" "$state/data/physical"
export ROVER_UID="$(id -u)" ROVER_GID="$(id -g)"
export ROVER_RELEASE="$(basename "$root")"
if [[ -e .git ]]; then ROVER_RELEASE="$(git rev-parse HEAD)"; fi
base=(docker compose -p shakhr-jetson -f "$root/docker/compose.jetson.yaml")
compose=("${base[@]}" -f "$root/docker/compose.physical.yaml")
if [[ -f "$state/agents.json" && "${1:-status}" != build ]]; then
    compose+=(-f "$state/agents.json")
fi
case "${1:-status}" in
    build)
        [[ "$(uname -m)" =~ ^(aarch64|x86_64)$ ]] || exit 1
        docker compose version
        docker pull microros/micro-ros-agent:jazzy
        "${base[@]}" build drive
        if ! "${compose[@]}" build modules; then
            echo 'Optional processing build failed. Only telemetry and drive-only manual are available.' >&2
        fi
        ;;
    telemetry|manual|physical)
        exec 9>"$state/install.lock"
        flock -n 9 || { echo 'Jetson deployment in progress.' >&2; exit 1; }
        active="$("${compose[@]}" ps -q)"
        if [[ -n "$active" ]]; then
            echo 'Disarm and stop the running Jetson session before changing profiles.' >&2
            exit 1
        fi
        mode="$1"
        selection=drive
        case "$*" in
            physical) mode=manual; selection=all ;;
            manual|telemetry) ;;
            "telemetry --all") selection=all ;;
            "telemetry --board "*) [[ $# == 3 && "$2" == --board ]] || exit 2; selection=$3 ;;
            *) echo 'Use telemetry [--board NAME | --all] or manual' >&2; exit 2 ;;
        esac
        PYTHONPATH="$root/Supervisor" PYTHONDONTWRITEBYTECODE=1 \
            python3 Hardware/micro_ros/agents.py "$mode" "$selection"
        compose=("${base[@]}")
        if [[ $1 == physical ]]; then
            compose+=(-f "$root/docker/compose.physical.yaml")
        fi
        rm -f "$state/run/modules.sock"
        compose+=(-f "$state/agents.json")
        if [[ -S "$state/run/drive.sock" ]]; then
            rm "$state/run/drive.sock"
        fi
        echo "Starting $1 for $selection"
        if ! "${compose[@]}" up -d --no-build --force-recreate; then
            "${compose[@]}" down
            exit 1
        fi
        for attempt in {1..60}; do
            if [[ -S "$state/run/drive.sock" && ( $1 != physical || -S "$state/run/modules.sock" ) ]]; then
                echo 'Gateway socket present. Confirm live STM feedback in the GUI.'
                exit 0
            fi
            sleep .5
        done
        "${compose[@]}" logs --tail=25
        "${compose[@]}" down
        echo 'Backend failed to start. Project stopped.' >&2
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
    *) echo 'Usage: rover.sh build | physical | telemetry [--board NAME | --all] | manual | stop | status | logs | enter' >&2; exit 2 ;;
esac
