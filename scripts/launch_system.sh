#!/usr/bin/env bash
# One supervised simulation or wall-clock fixture at a time.
set -e
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(dirname "$here")"

usage() {
    cat <<'HELP'
Usage: scripts/launch_system.sh PROFILE [--headless] [--world FILE] [--dry-run]
  rover       Gazebo + rover + standalone transforms
  slam        Synthetic wheels and IMU + local EKF
  perception  Synthetic RGB-D + terrain and marker pipelines
  planning    Mock map, rover and obstacles + real Nav2
  full        Gazebo + EKF + RTAB-Map + perception + Nav2
RViz opens unless --headless is set. Only rover/full accept --world.
Use an unused ROS_DOMAIN_ID. Stop the session with Ctrl+C.
HELP
}

if (($# == 0)); then
    usage
    echo '1 Simulation menu   2 SLAM menu    3 Perception menu   4 Planning menu'
    echo '5 Full simulation   6 Control GUI  7 Test profiles     8 Exit'
    read -rp 'Select [1-8] or enter a profile name: ' choice
    case "$choice" in
        1) exec "$here/launch_sim.sh" ;;
        2) exec "$here/launch_slam.sh" ;;
        3) exec "$here/launch_perception.sh" ;;
        4) exec "$here/launch_planning.sh" ;;
        5) choice=full ;;
        6) exec "$here/launch_new_gui.sh" --rover ;;
        7) read -rp 'Profile (rover, slam, perception, planning, full): ' choice ;;
        8) exit 0 ;;
    esac
    set -- "$choice"
fi
profile="$1"
shift
case "$profile" in
    -h|--help) usage; exit 0 ;;
    rover|slam|perception|planning|full) ;;
    *) usage >&2; exit 2 ;;
esac

gui=true
dry_run=false
world=empty_with_sensors.sdf
while (($#)); do
    case "$1" in
        --world)
            if [[ "$profile" != rover && "$profile" != full ]] || [[ -z "$2" || "$2" == -* ]]; then
                echo 'Expected --world FILE for rover or full.' >&2; exit 2
            fi
            world="$2"; shift 2 ;;
        --headless) gui=false; shift ;;
        --dry-run) dry_run=true; shift ;;
        *) echo "Unknown option: $1" >&2; exit 2 ;;
    esac
done
cmd=(ros2 launch "$root/testing/validation_bringup/session.launch.py" "profile:=$profile" "gui:=$gui" "world:=$world")
if $dry_run; then
    printf '%q ' "${cmd[@]}"; printf '\n'; exit 0
fi
if [[ -z "$ROS_DISTRO" && -f /opt/ros/jazzy/setup.bash ]]; then
    source /opt/ros/jazzy/setup.bash
fi
if [[ "$ROS_DISTRO" != jazzy ]]; then
    echo 'Use ROS 2 Jazzy. From the workspace run bash scripts/run_docker.sh.' >&2; exit 1
fi
if [[ -n "$ROVER_INSTALL_DIR" ]]; then
    source "$ROVER_INSTALL_DIR/setup.bash"
elif [[ -f "$root/install/setup.bash" ]]; then
    source "$root/install/setup.bash"
fi
if [[ "$gui" == true && -z "$DISPLAY$WAYLAND_DISPLAY" ]]; then
    echo 'No graphical display. Add --headless or configure Docker display access.' >&2; exit 1
fi
echo "Profile=$profile  domain=${ROS_DOMAIN_ID:-0}  gui=$gui  Ctrl+C stops this session"
exec "${cmd[@]}"
