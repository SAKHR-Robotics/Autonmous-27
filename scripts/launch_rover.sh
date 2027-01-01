#!/usr/bin/env bash
# Backend only. The laptop GUI may disconnect without stopping this session.
set -eu
scripts="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
usage() {
    cat <<'HELP'
./scripts/launch_rover.sh simulation [--world FILE]   Gazebo with articulated 4WS
./scripts/launch_rover.sh physical                    Local USB, disarmed manual
./scripts/launch_rover.sh status                      Inspect both backends
./scripts/launch_rover.sh stop [physical|simulation]  Stop after disarming
./scripts/deploy.sh                                   Install on Orin
./scripts/test.sh --help                              Tests and legacy bench
Open the separate GUI with GUI/launch_gui.sh local or jetson.
HELP
}
if (( !$# )) || [[ $1 == --rover ]]; then
    echo 'SAKHR rover   1 Physical   2 Simulation   3 Status   4 Stop   0 Exit'
    read -rp 'Select: ' choice
    case "$choice" in
        1) set -- physical ;; 2) set -- simulation ;; 3) set -- status ;;
        4) set -- stop ;; 0) exit ;; *) usage; exit 2 ;;
    esac
fi
mode=$1; shift
physical="$scripts/jetson/rover.sh"
case "$mode" in
    --help|-h) usage ;;
    physical)
        if (( $# )); then
            echo 'Legacy physical manual|monitor uses laptop USB bench.' >&2
            exec "$scripts/bench/start.sh" "$@"
        fi
        exec "$scripts/physical/start.sh" ;;
    simulation|4ws) exec "$scripts/simulation/start.sh" "$@" ;;
    status)
        docker ps -a --filter name=^/sakhr_simulation$
        exec "$physical" status ;;
    stop)
        if (( !$# )); then
            sim=$(docker ps -q --filter name=^/sakhr_simulation$)
            phy=$(docker ps -q --filter label=com.docker.compose.project=shakhr-jetson)
            if [[ -n $sim && -n $phy ]]; then
                echo 'Both running. Specify stop simulation or stop physical.' >&2; exit 2
            fi
            if [[ -n $sim ]]; then set -- simulation; else set -- physical; fi
        fi
        case "$*" in
            physical) exec "$physical" stop ;;
            simulation) exec docker stop -t 30 sakhr_simulation ;;
            *) usage; exit 2 ;;
        esac ;;
    jetson|diagnostics) exec "$scripts/deployment/connect.sh" "$mode" ;;
    bench) exec "$scripts/bench/start.sh" "$@" ;;
    test) exec "$scripts/test.sh" "$@" ;;
    *) usage >&2; exit 2 ;;
esac
