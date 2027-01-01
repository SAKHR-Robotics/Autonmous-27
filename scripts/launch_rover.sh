#!/usr/bin/env bash
# Laptop entry point. A connection failure never selects another environment.
set -eu
scripts="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
usage() {
    cat <<'HELP'
SAKHR  |  Laptop commands from Autonmous_Ws
  ./scripts/launch_rover.sh                       Choose a session
  ./scripts/launch_rover.sh simulation [--world FILE]  Gazebo + GUI, domain 175
  ./scripts/launch_rover.sh 4ws [--world FILE]         Independent wheel controls, domain 174
  ./scripts/launch_rover.sh simulation --rocker       Articulated 4WS teleop, domain 174
  ./scripts/launch_rover.sh bench [manual|monitor]     Local USB, domain 0
  ./scripts/launch_rover.sh jetson                Connect to the active Jetson session
  ./scripts/launch_rover.sh diagnostics           Require a telemetry-only Jetson
  ./scripts/launch_rover.sh test PROFILE          rover | slam | perception | planning | full
  ./scripts/deployment/deploy.sh --help          Install and manage Jetson services
  ./scripts/run_docker.sh                        Open the development container
  ./scripts/enter_docker.sh                      Join the development container
The old physical shortcut still means local USB. Exit the dashboard to switch.
HELP
}

case "${1:-}" in
    -h|--help) usage; exit 0 ;;
    ""|--rover)
        result=0
        gui="${ROVER_GUI_DIR:-$(cd "$scripts/../../.." && pwd)/GUI}"
        if [[ -x "$gui/.venv/bin/python" ]]; then
            bash "$gui/RUN_GUI.sh" --choose-session || result=$?
        else
            source "$scripts/common/desktop.sh"
            docker compose -f "$DOCKER_DIR/compose.gui.yaml" run --rm -T gui_teleop \
                /usr/bin/python3 /gui/control_station.py --choose-session || result=$?
        fi
        case "$result" in
            40) set -- bench manual ;;
            41) set -- bench monitor ;;
            43) set -- simulation ;;
            46) set -- 4ws ;;
            44) set -- jetson ;;
            45) set -- diagnostics ;;
            *) exit "$result" ;;
        esac ;;
esac
mode=$1
shift
case "$mode" in
    jetson|diagnostics)
        if (( $# )); then usage >&2; exit 2; fi
        exec "$scripts/deployment/connect.sh" "$mode" ;;
    4ws) exec bash "$scripts/simulation/start.sh" "$@" --profile gazebo-teleop ;;
    simulation) exec "$scripts/simulation/start.sh" "$@" ;;
    physical|bench) exec "$scripts/bench/start.sh" "$@" ;;
    test) exec "$scripts/testing/run.sh" "$@" ;;
    *) usage >&2; exit 2 ;;
esac
