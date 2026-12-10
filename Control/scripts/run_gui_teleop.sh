#!/usr/bin/env bash
# Run the existing GUI and simulation from any working directory.
set -e
CONTROL_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PROJECT_DIR="$(cd "$CONTROL_DIR/../.." && pwd)"

if [[ -z "${ROS_DISTRO:-}" && -f /opt/ros/jazzy/setup.bash ]]; then
    source /opt/ros/jazzy/setup.bash
fi
if [[ -z "${ROS_DISTRO:-}" ]]; then
    echo "Source the ROS environment first. The rover simulation targets Jazzy/Harmonic." >&2
    exit 2
fi
if [[ -f "$PROJECT_DIR/install/setup.bash" ]]; then
    source "$PROJECT_DIR/install/setup.bash"
elif [[ -f "$PROJECT_DIR/Autonmous_Ws/install/setup.bash" ]]; then
    source "$PROJECT_DIR/Autonmous_Ws/install/setup.bash"
fi

# Resolve workspace root for worlds/models resource paths
WS_ROOT="$PROJECT_DIR"
if [[ -d "$PROJECT_DIR/Autonmous_Ws/worlds" ]]; then
    WS_ROOT="$PROJECT_DIR/Autonmous_Ws"
fi
if [[ -d "$WS_ROOT/worlds/models" ]]; then
    MODELS_DIR="$WS_ROOT/worlds/models"
    EXTRA_PATHS="$WS_ROOT/worlds:$MODELS_DIR:$MODELS_DIR/rocks:$MODELS_DIR/aruco"
    export GZ_SIM_RESOURCE_PATH="$EXTRA_PATHS:${GZ_SIM_RESOURCE_PATH:-}"
    export IGN_GAZEBO_RESOURCE_PATH="$EXTRA_PATHS:${IGN_GAZEBO_RESOURCE_PATH:-}"
fi

if ! gz sim --versions >/dev/null 2>&1; then
    echo "Gazebo Sim (gz sim) is missing. This rover targets Harmonic; this host may only have Fortress (ign gazebo)." >&2
    echo "Use the project's Jazzy/Harmonic environment; do not mix ROS distributions in one shell." >&2
    exit 2
fi

EXTRA_ARGS=()
CHOOSE_WORLD=false
for arg in "$@"; do
    if [[ "$arg" == "--choose-world" ]]; then
        CHOOSE_WORLD=true
    else
        EXTRA_ARGS+=("$arg")
    fi
done

if [[ "$CHOOSE_WORLD" == true && -f "$WS_ROOT/worlds/launch_world.sh" ]]; then
    mapfile -t WORLD_LIST < <(bash "$WS_ROOT/worlds/launch_world.sh" --list)
    if [[ ${#WORLD_LIST[@]} -gt 0 ]]; then
        echo "Select World:"
        for i in "${!WORLD_LIST[@]}"; do
            echo "  [$((i + 1))] ${WORLD_LIST[$i]}"
        done
        read -r -p "Choose world [1-${#WORLD_LIST[@]}] (default 1): " wchoice
        wchoice="${wchoice:-1}"
        if [[ "$wchoice" =~ ^[0-9]+$ && "$wchoice" -ge 1 && "$wchoice" -le "${#WORLD_LIST[@]}" ]]; then
            EXTRA_ARGS+=("world:=${WORLD_LIST[$((wchoice - 1))]}")
        else
            EXTRA_ARGS+=("world:=${WORLD_LIST[0]}")
        fi
    fi
fi

exec ros2 launch "$CONTROL_DIR/launch/gui_teleop.launch.py" "${EXTRA_ARGS[@]}"
