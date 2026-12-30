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
export DRIVE_PORT=/dev/null DRIVE_ID=unavailable DRIVE_MODE=telemetry
compose=(docker compose -p shakhr-jetson -f "$root/docker/compose.jetson.yaml")
case "${1:-status}" in
    build)
        [[ "$(uname -m)" == aarch64 ]] || { echo 'Expected an ARM64 Orin.' >&2; exit 1; }
        docker compose version
        "${compose[@]}" pull agent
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
        device=/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_366735643133-if00
        if [[ -f "$state/drive-device" ]]; then
            device="$(cat "$state/drive-device")"
        fi
        if [[ "$(dirname "$device")" != /dev/serial/by-id || ! -L "$device" || ! -c "$device" ]]; then
            echo "Missing drive board: $device. Verify the serial ID before setting $state/drive-device." >&2
            ls -l /dev/serial/by-id/ >&2 || true
            exit 1
        fi
        DRIVE_ID="$(basename "$device")"
        DRIVE_PORT="$(realpath "$device")"
        DRIVE_MODE="$1"
        # A second agent (including one with a different container name) must not own this port.
        containers="$(docker ps -q)"
        for container in $containers; do
            mapped="$(docker inspect --format '{{range .HostConfig.Devices}}{{println .PathOnHost}}{{end}}' "$container")"
            if grep -Fxq "$DRIVE_PORT" <<<"$mapped"; then
                echo "USB already mapped into $container" >&2
                exit 1
            fi
        done
        if [[ -S "$state/run/drive.sock" ]]; then
            rm "$state/run/drive.sock"
        fi
        echo "Starting $DRIVE_MODE on $DRIVE_ID"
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
    *) echo 'Usage: rover.sh build|telemetry|manual|stop|status|logs|enter' >&2; exit 2 ;;
esac
