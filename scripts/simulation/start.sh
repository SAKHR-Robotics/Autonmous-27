#!/usr/bin/env bash
# Host launcher. The standalone Control shortcut supplies its own profile.
set -eu
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export ROVER_GUI_PROFILE=supervised-sim ROVER_ROCKER=false
profile_set=false
while (($#)); do
    case "$1" in
        --world|-w) export ROVER_WORLD="${2:?Missing world file}"; shift 2 ;;
        --rocker) export ROVER_ROCKER=true; shift ;;
        --profile) profile_set=true; export ROVER_GUI_PROFILE="${2:?Missing simulation profile}"; shift 2 ;;
        -h|--help)
            echo "Usage: scripts/simulation/start.sh [--rocker] [--world FILE] [--profile supervised-sim|gazebo-teleop|full-sim]"
            exit 0 ;;
        *) echo "Unknown simulation argument: $1" >&2; exit 2 ;;
    esac
done

if [[ $ROVER_ROCKER == true ]]; then
    if $profile_set && [[ $ROVER_GUI_PROFILE != gazebo-teleop ]]; then
        echo 'Rocker steering requires the gazebo-teleop profile.' >&2
        exit 2
    fi
    export ROVER_GUI_PROFILE=gazebo-teleop
fi
case "$ROVER_GUI_PROFILE" in
    supervised-sim)
        export ROVER_ROS_DOMAIN_ID=175
        export ROVER_WORLD="${ROVER_WORLD:-final_world_R&A.world}" ;;
    gazebo-teleop|full-sim)
        export ROVER_ROS_DOMAIN_ID="${ROVER_ROS_DOMAIN_ID:-174}"
        if [[ ! "$ROVER_ROS_DOMAIN_ID" =~ ^[1-9][0-9]*$ || "$ROVER_ROS_DOMAIN_ID" == 175 ]]; then
            echo "Use a nonzero simulation domain other than supervised domain 175." >&2
            exit 2
        fi ;;
    *) echo "Unknown simulation profile: $ROVER_GUI_PROFILE" >&2; exit 2 ;;
esac
source "$here/../common/desktop.sh"
exec docker compose -f "$DOCKER_DIR/compose.gui.yaml" up --abort-on-container-exit
