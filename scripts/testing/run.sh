#!/usr/bin/env bash
# Run a validation fixture in a sourced development overlay or a private desktop container.
set -e
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
entry="$here/../simulation/launch_system.sh"
case "${1:-}" in
    rover|slam|perception|planning|full) ;;
    -h|--help) exec bash "$entry" --help ;;
    *) echo 'Usage: launch_rover.sh test rover|slam|perception|planning|full [--headless] [--dry-run]' >&2; exit 2 ;;
esac
headless=false
dry=false
for flag in "${@:2}"; do
    case "$flag" in
        --dry-run) dry=true ;;
        --headless) headless=true ;;
        *) echo "Unknown option: $flag" >&2; exit 2 ;;
    esac
done
export ROS_DOMAIN_ID="${ROVER_TEST_DOMAIN_ID:-93}"
if [[ ! "$ROS_DOMAIN_ID" =~ ^[1-9][0-9]*$ || "$ROS_DOMAIN_ID" == 174 || "$ROS_DOMAIN_ID" == 175 ]]; then
    echo 'Choose an unused ROVER_TEST_DOMAIN_ID outside 0, 174 and 175.' >&2
    exit 2
fi
if $dry || [[ "${ROS_DISTRO:-}" == jazzy ]]; then
    exec bash "$entry" "$@"
fi
if $headless; then
    exec docker run --rm --init --network bridge -e ROS_DOMAIN_ID \
        -v "$(cd "$here/../.." && pwd):/workspace:ro" -w /tmp/gui_ws autonomous27:gui \
        bash /workspace/scripts/testing/container.sh "$@"
fi
source "$here/../common/desktop.sh"
export ROVER_ROS_DOMAIN_ID="$ROS_DOMAIN_ID"
exec docker compose -f "$DOCKER_DIR/compose.gui.yaml" run --rm gui_teleop \
    bash /workspace/scripts/testing/container.sh "$@"
