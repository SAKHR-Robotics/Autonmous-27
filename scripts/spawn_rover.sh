#!/usr/bin/env bash
# ==============================================================================
# Spawn MarsRover1 Into an Already-Running Gazebo World
# ==============================================================================
# Usage:
#   ./scripts/spawn_rover.sh                        # Interactive world menu (prod TF)
#   ./scripts/spawn_rover.sh --world marsyard.world # Spawn in specific world
#   ./scripts/spawn_rover.sh --mode test            # Standalone teleop TF bridges ON
#   ./scripts/spawn_rover.sh --mode prod            # Clean TF for SLAM/EKF (default)
# ==============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

usage() {
    cat <<EOF
Usage: $(basename "$0") [OPTIONS] [-- EXTRA_ROS_LAUNCH_ARGS...]

Spawns MarsRover1 and ROS-Gazebo bridges into a running Gazebo world using
my_robot_description/launch/spawn_rover.launch.py.

Options:
  -w, --world <name|index> World filename, path, or 1-based menu index
  -m, --mode <prod|test>   prod: clean TF for SLAM/EKF (default)
                           test: publish_map_tf:=true bridge_sim_tf:=true
  -h, --help               Show this help message
EOF
}

WORLD=""
MODE="prod"
EXTRA_ARGS=()

while [[ $# -gt 0 ]]; do
    case "$1" in
        -w|--world)
            [[ $# -ge 2 ]] || { echo "Missing value for $1" >&2; exit 2; }
            WORLD="$2"
            shift 2
            ;;
        -m|--mode)
            [[ $# -ge 2 ]] || { echo "Missing value for $1" >&2; exit 2; }
            MODE="$2"
            shift 2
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

[[ "$MODE" == "prod" || "$MODE" == "test" ]] || {
    echo "Error: --mode must be 'prod' or 'test' (got '$MODE')" >&2
    exit 2
}

WORLD_SCRIPT="$WORKSPACE_ROOT/worlds/launch_world.sh"
mapfile -t WORLD_LIST < <(
    if [ -f "$WORLD_SCRIPT" ]; then
        bash "$WORLD_SCRIPT" --list
    fi
)

if [ -z "$WORLD" ]; then
    if [ -t 0 ] && [ ${#WORLD_LIST[@]} -gt 0 ]; then
        echo "Select Running Gazebo World for MarsRover1 Spawn:"
        for i in "${!WORLD_LIST[@]}"; do
            echo "  [$((i + 1))] ${WORLD_LIST[$i]}"
        done
        read -r -p "Choose world [1-${#WORLD_LIST[@]}] (default 1): " wchoice
        wchoice="${wchoice:-1}"
        if [[ "$wchoice" =~ ^[0-9]+$ ]] && [ "$wchoice" -ge 1 ] && [ "$wchoice" -le "${#WORLD_LIST[@]}" ]; then
            WORLD="${WORLD_LIST[$((wchoice - 1))]}"
        else
            echo "Invalid selection: $wchoice" >&2
            exit 2
        fi
    else
        WORLD="${WORLD_LIST[0]:-final_world_R&A.world}"
    fi
elif [[ "$WORLD" =~ ^[0-9]+$ ]] && [ ${#WORLD_LIST[@]} -gt 0 ]; then
    if [ "$WORLD" -ge 1 ] && [ "$WORLD" -le "${#WORLD_LIST[@]}" ]; then
        WORLD="${WORLD_LIST[$((WORLD - 1))]}"
    else
        echo "World index out of range: $WORLD (1-${#WORLD_LIST[@]})" >&2
        exit 2
    fi
fi

# Resolve to a full world file path when present so spawn_rover.launch.py
# reads the exact <world name="..."> from SDF/world XML.
WORLD_ARG="$WORLD"
if [ ! -f "$WORLD_ARG" ]; then
    for cand in \
        "$WORKSPACE_ROOT/worlds/worlds/$WORLD" \
        "$WORKSPACE_ROOT/Rover/my_robot_description/worlds/$WORLD"; do
        if [ -f "$cand" ]; then
            WORLD_ARG="$cand"
            break
        fi
    done
fi

# Source ROS 2 environment
if [ -z "${ROS_DISTRO:-}" ]; then
    if [ -f "/opt/ros/jazzy/setup.bash" ]; then
        source /opt/ros/jazzy/setup.bash
    elif [ -f "/opt/ros/humble/setup.bash" ]; then
        source /opt/ros/humble/setup.bash
    fi
fi

# Source workspace overlay
for setup_candidate in \
    "/root/ros_build/install/setup.bash" \
    "/tmp/gui_ws/install/setup.bash" \
    "$WORKSPACE_ROOT/install/setup.bash" \
    "$WORKSPACE_ROOT/../install/setup.bash"; do
    if [ -f "$setup_candidate" ]; then
        source "$setup_candidate"
        break
    fi
done

MODELS_DIR="$WORKSPACE_ROOT/worlds/models"
EXTRA_PATHS="$WORKSPACE_ROOT/worlds:$MODELS_DIR:$MODELS_DIR/rocks:$MODELS_DIR/aruco:$WORKSPACE_ROOT/install/worlds/share/worlds/models"
export GZ_SIM_RESOURCE_PATH="$EXTRA_PATHS:${GZ_SIM_RESOURCE_PATH:-}"
export IGN_GAZEBO_RESOURCE_PATH="$EXTRA_PATHS:${IGN_GAZEBO_RESOURCE_PATH:-}"

if [ "$MODE" = "test" ]; then
    PUBLISH_MAP_TF=true
    BRIDGE_SIM_TF=true
else
    PUBLISH_MAP_TF=false
    BRIDGE_SIM_TF=false
fi

echo "🤖 Spawning MarsRover1 into '$WORLD' (mode=$MODE, publish_map_tf=$PUBLISH_MAP_TF, bridge_sim_tf=$BRIDGE_SIM_TF)..."
exec ros2 launch my_robot_description spawn_rover.launch.py \
    "world:=$WORLD_ARG" \
    "publish_map_tf:=$PUBLISH_MAP_TF" \
    "publish_camera_tf:=false" \
    "bridge_sim_tf:=$BRIDGE_SIM_TF" \
    "${EXTRA_ARGS[@]}"
