#!/usr/bin/env bash
set -eu
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if (( !$# )); then
    PS3='Select a test: '
    select profile in rover slam perception planning full drive steering imu all bench; do
        [[ -n $profile ]] || exit 2
        set -- "$profile"
        break
    done
fi
case "${1:-}" in
    -h|--help) echo 'test.sh rover|slam|perception|planning|full [--dry-run] [--headless]
test.sh drive|steering|imu|all    Local read-only telemetry
test.sh bench [manual|monitor]    Legacy USB GUI' ;;
    bench) shift; exec "$here/bench/start.sh" "$@" ;;
    all) exec "$here/jetson/rover.sh" telemetry --all ;;
    drive|steering|imu) exec "$here/jetson/rover.sh" telemetry --board "$1" ;;
    *) exec "$here/testing/run.sh" "$@" ;;
esac
