#!/usr/bin/env bash
# ==============================================================================
# Interactive World Selector & Gazebo Launcher (worlds/launch_world.sh)
# ==============================================================================
# Usage:
#   ./worlds/launch_world.sh                    # Interactive world selection menu
#   ./worlds/launch_world.sh --list             # Print discovered world names
#   ./worlds/launch_world.sh --world <name|idx> # Launch specific world or menu #
#   ./worlds/launch_world.sh --with-rover       # Launch world + MarsRover1
#   ./worlds/launch_world.sh --with-gui         # Launch world + MarsRover1 + New GUI
# ==============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Locate workspace root whether invoked from source tree or install/lib/worlds
if [ -d "$SCRIPT_DIR/worlds" ]; then
    WORLDS_PKG_DIR="$SCRIPT_DIR"
    WORKSPACE_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
elif [ -d "$SCRIPT_DIR/../../../worlds/worlds" ]; then
    WORKSPACE_ROOT="$(cd "$SCRIPT_DIR/../../.." && pwd)"
    WORLDS_PKG_DIR="$WORKSPACE_ROOT/worlds"
else
    WORKSPACE_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
    WORLDS_PKG_DIR="$SCRIPT_DIR"
fi

describe_world() {
    case "$1" in
        "final_world_R&A.world") echo "Mars Yard + Rocks + ArUco markers (Primary)" ;;
        "final_world_RA.world") echo "Mars Yard + Rocks + ArUco markers (Alias)" ;;
        "marsyard.world") echo "Base Mars Yard terrain" ;;
        "world1.world") echo "Mars Yard + Rock obstacles" ;;
        "world_Rotated.world") echo "Rotated Mars Yard terrain" ;;
        "world_Rotated_Aruco.world") echo "Rotated Mars Yard + ArUco markers" ;;
        "empty_with_sensors.sdf") echo "Empty sensor test world (fast startup)" ;;
        *) echo "Custom Gazebo world" ;;
    esac
}

discover_worlds() {
    local worlds_dir="$WORLDS_PKG_DIR/worlds"
    local empty_world="$WORKSPACE_ROOT/Rover/my_robot_description/worlds/empty_with_sensors.sdf"
    local -a discovered=()
    local -a others=()
    local f base

    if [ -f "$worlds_dir/final_world_R&A.world" ]; then
        discovered+=("final_world_R&A.world")
    fi

    if [ -d "$worlds_dir" ]; then
        while IFS= read -r -d '' f; do
            base="$(basename "$f")"
            if [ "$base" != "final_world_R&A.world" ]; then
                others+=("$base")
            fi
        done < <(find "$worlds_dir" -maxdepth 1 -type f \( -name '*.world' -o -name '*.sdf' \) -print0 | LC_ALL=C sort -z)
    fi

    discovered+=("${others[@]}")

    if [ -f "$empty_world" ]; then
        discovered+=("empty_with_sensors.sdf")
    fi

    printf '%s\n' "${discovered[@]}"
}

usage() {
    cat <<EOF
Usage: $(basename "$0") [OPTIONS] [-- EXTRA_ROS_LAUNCH_ARGS...]

Options:
  -l, --list               Print discovered world filenames (one per line) and exit
  -w, --world <name|index> World filename, absolute path, or 1-based menu index
      --with-rover         Launch Gazebo world + MarsRover1 (my_robot_description gazebo.launch.py)
      --with-gui           Launch Gazebo world + MarsRover1 + New Control Station GUI
  -h, --help               Show this help message
EOF
}

LIST_ONLY=false
SELECTED_WORLD=""
MODE="world_only"
EXTRA_ARGS=()

while [[ $# -gt 0 ]]; do
    case "$1" in
        -l|--list)
            LIST_ONLY=true
            shift
            ;;
        -w|--world)
            [[ $# -ge 2 ]] || { echo "Missing argument for $1" >&2; exit 2; }
            SELECTED_WORLD="$2"
            shift 2
            ;;
        --with-rover)
            MODE="with_rover"
            shift
            ;;
        --with-gui)
            MODE="with_gui"
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        --)
            shift
            EXTRA_ARGS+=("$@")
            break
            ;;
        *)
            EXTRA_ARGS+=("$1")
            shift
            ;;
    esac
done

mapfile -t WORLD_LIST < <(discover_worlds)

if [ "$LIST_ONLY" = true ]; then
    if [ ${#WORLD_LIST[@]} -gt 0 ]; then
        printf '%s\n' "${WORLD_LIST[@]}"
    fi
    exit 0
fi

if [ ${#WORLD_LIST[@]} -eq 0 ] && [ -z "$SELECTED_WORLD" ]; then
    echo "No world files found under $WORLDS_PKG_DIR/worlds" >&2
    exit 1
fi

if [ -z "$SELECTED_WORLD" ]; then
    if [ -t 0 ]; then
        echo "========================================================================"
        echo "🌍 MARS YARD WORLD SELECTOR"
        echo "========================================================================"
        for i in "${!WORLD_LIST[@]}"; do
            idx=$((i + 1))
            wname="${WORLD_LIST[$i]}"
            printf "  [%d] %-28s - %s\n" "$idx" "$wname" "$(describe_world "$wname")"
        done
        echo "========================================================================"
        read -r -p "Choose world [1-${#WORLD_LIST[@]}] (default 1): " choice
        choice="${choice:-1}"
        if [[ "$choice" =~ ^[0-9]+$ ]] && [ "$choice" -ge 1 ] && [ "$choice" -le "${#WORLD_LIST[@]}" ]; then
            SELECTED_WORLD="${WORLD_LIST[$((choice - 1))]}"
        else
            echo "Invalid selection: $choice" >&2
            exit 2
        fi
    else
        SELECTED_WORLD="${WORLD_LIST[0]}"
    fi
elif [[ "$SELECTED_WORLD" =~ ^[0-9]+$ ]]; then
    if [ "$SELECTED_WORLD" -ge 1 ] && [ "$SELECTED_WORLD" -le "${#WORLD_LIST[@]}" ]; then
        SELECTED_WORLD="${WORLD_LIST[$((SELECTED_WORLD - 1))]}"
    else
        echo "World index out of range: $SELECTED_WORLD (1-${#WORLD_LIST[@]})" >&2
        exit 2
    fi
fi

# Source ROS 2 environment
if [ -z "${ROS_DISTRO:-}" ]; then
    if [ -f "/opt/ros/jazzy/setup.bash" ]; then
        source /opt/ros/jazzy/setup.bash
    elif [ -f "/opt/ros/humble/setup.bash" ]; then
        source /opt/ros/humble/setup.bash
    fi
fi

# Source workspace overlay if present
for setup_candidate in \
    "/root/ros_build/install/setup.bash" \
    "$WORKSPACE_ROOT/install/setup.bash" \
    "$WORKSPACE_ROOT/../install/setup.bash"; do
    if [ -f "$setup_candidate" ]; then
        source "$setup_candidate"
        break
    fi
done

# Configure Gazebo resource paths for models, rocks, and ArUco markers
MODELS_DIR="$WORLDS_PKG_DIR/models"
EXTRA_PATHS="$WORLDS_PKG_DIR:$MODELS_DIR:$MODELS_DIR/rocks:$MODELS_DIR/aruco"
if [ -d "$WORKSPACE_ROOT/install/worlds/share/worlds/models" ]; then
    INST_MODELS="$WORKSPACE_ROOT/install/worlds/share/worlds/models"
    EXTRA_PATHS="$EXTRA_PATHS:$INST_MODELS:$INST_MODELS/rocks:$INST_MODELS/aruco"
fi
export GZ_SIM_RESOURCE_PATH="$EXTRA_PATHS:${GZ_SIM_RESOURCE_PATH:-}"
export IGN_GAZEBO_RESOURCE_PATH="$EXTRA_PATHS:${IGN_GAZEBO_RESOURCE_PATH:-}"

echo "🌍 Selected world: $SELECTED_WORLD ($(describe_world "$SELECTED_WORLD"))"

case "$MODE" in
    with_rover)
        exec ros2 launch my_robot_description gazebo.launch.py "world:=$SELECTED_WORLD" "${EXTRA_ARGS[@]}"
        ;;
    with_gui)
        exec ros2 launch my_robot_description gazebo_with_teleop.launch.py "world:=$SELECTED_WORLD" "${EXTRA_ARGS[@]}"
        ;;
    world_only|*)
        exec ros2 launch worlds launch_map.launch.py "world:=$SELECTED_WORLD" "${EXTRA_ARGS[@]}"
        ;;
esac
