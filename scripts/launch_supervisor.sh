#!/usr/bin/env bash
# Optional observer. Run beside the GUI without mounting USB or the Docker socket.
set -eu
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
case "${1:-}" in
    physical) domain=0 ;;
    simulation) domain=174 ;;
    *) echo "Usage: bash scripts/launch_supervisor.sh physical|simulation" >&2; exit 2 ;;
esac
exec docker run --rm --init --pull=never --network=host --ipc=host \
    --name "sakhr_supervisor_$1" \
    -e ROS_DOMAIN_ID="$domain" -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
    -v "$root/Supervisor:/supervisor:ro" -w /supervisor autonomous27:gui \
    bash -c 'source /opt/ros/jazzy/setup.bash && exec /usr/bin/python3 -m rover_supervisor.node --ros-args -p environment:="$1"' _ "$1"
