#!/usr/bin/env bash
set -eu
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
for arg in "$@"; do
    if [[ $arg == --profile ]]; then exec "$here/legacy.sh" "$@"; fi
done
export ROVER_WORLD="${ROVER_WORLD:-final_world_R&A.world}"
while (( $# )); do
    case "$1" in
        --world|-w) export ROVER_WORLD="${2:?Missing world file}"; shift 2 ;;
        --rocker) shift ;; # Always enabled
        -h|--help) echo 'simulation [--world FILE]'; exit ;;
        *) echo "Unknown simulation option $1" >&2; exit 2 ;;
    esac
done
if [[ $ROVER_WORLD == */* || ( $ROVER_WORLD != empty_with_sensors.sdf && ! -f "$here/../../worlds/worlds/$ROVER_WORLD" ) ]]; then
    echo 'Select a filename from worlds/worlds or empty_with_sensors.sdf.' >&2
    exit 2
fi
source "$here/../common/desktop.sh"
umask 077
mkdir -p "$HOME/.shakhr/simulation" "$HOME/.shakhr/data/simulation"
export ROVER_UID="$(id -u)" ROVER_GID="$(id -g)"
exec docker compose -f "$DOCKER_DIR/compose.simulation.yaml" run --rm --name sakhr_simulation backend
