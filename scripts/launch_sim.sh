#!/usr/bin/env bash
# ==============================================================================
# 🚀 Simulation Launcher: Mars Yard World, MarsRover1 & Control Station GUI
# ==============================================================================
# Usage:
#   ./scripts/launch_sim.sh                        # Interactive Menu + World Picker
#   ./scripts/launch_sim.sh --mode validate        # Empty world + rover only, standalone TF
#   ./scripts/launch_sim.sh --mode validate --steering independent # Steering angles only
#   ./scripts/launch_sim.sh --mode prod            # Production (clean TF, for SLAM/Nav2)
#   ./scripts/launch_sim.sh --mode prod_gui        # Production + New Control Station GUI
#   ./scripts/launch_sim.sh --mode test            # Standalone Teleop + New Control Station GUI
#   ./scripts/launch_sim.sh --world marsyard.world # Specific world
#   ./scripts/launch_sim.sh --target world_only    # Launch chosen world without rover
#   ./scripts/launch_sim.sh --target gui_only      # Launch New Control Station GUI only
# ==============================================================================

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

# Source ROS 2 environment
if [ -z "${ROS_DISTRO:-}" ] || ! command -v ros2 >/dev/null 2>&1; then
    if [ -f "/opt/ros/jazzy/setup.bash" ]; then
        source /opt/ros/jazzy/setup.bash
    elif [ -f "/opt/ros/humble/setup.bash" ]; then
        source /opt/ros/humble/setup.bash
    fi
fi

# Source workspace install. An explicit overlay is useful for isolated validation.
if [ -n "${ROVER_INSTALL_DIR:-}" ] && [ ! -f "$ROVER_INSTALL_DIR/setup.bash" ]; then
    echo "Missing overlay: $ROVER_INSTALL_DIR/setup.bash" >&2
    exit 1
fi
for setup_candidate in \
    "${ROVER_INSTALL_DIR:-/nonexistent}/setup.bash" \
    "/root/ros_build/install/setup.bash" \
    "$WORKSPACE_ROOT/install/setup.bash" \
    "$WORKSPACE_ROOT/../install/setup.bash"; do
    if [ -f "$setup_candidate" ]; then
        source "$setup_candidate"
        break
    fi
done

# Configure Gazebo model paths
MODELS_DIR="$WORKSPACE_ROOT/worlds/models"
EXTRA_PATHS="$WORKSPACE_ROOT/worlds:$MODELS_DIR:$MODELS_DIR/rocks:$MODELS_DIR/aruco:$WORKSPACE_ROOT/install/worlds/share/worlds/models"
export GZ_SIM_RESOURCE_PATH="$EXTRA_PATHS:${GZ_SIM_RESOURCE_PATH:-}"
export IGN_GAZEBO_RESOURCE_PATH="$EXTRA_PATHS:${IGN_GAZEBO_RESOURCE_PATH:-}"

# Parse CLI arguments
MODE=""
WORLD=""
TARGET="full"
GAZEBO_GUI="true"
STEERING_MODE="locked"

while [[ $# -gt 0 ]]; do
    case "$1" in
        --mode|-m)
            MODE="$2"
            shift 2
            ;;
        --world|-w)
            WORLD="$2"
            shift 2
            ;;
        --steering)
            [[ $# -ge 2 ]] || { echo "Missing value for --steering" >&2; exit 2; }
            STEERING_MODE="$2"
            shift 2
            ;;
        --headless)
            GAZEBO_GUI="false"
            shift
            ;;
        --target|-t)
            TARGET="$2"
            shift 2
            ;;
        *)
            echo "Unknown option: $1" >&2; exit 2
            ;;
    esac
done

choose_world_interactive() {
    local world_script="$WORKSPACE_ROOT/worlds/launch_world.sh"
    local -a world_list=()
    if [ -x "$world_script" ] || [ -f "$world_script" ]; then
        mapfile -t world_list < <(bash "$world_script" --list)
    fi
    if [ ${#world_list[@]} -eq 0 ]; then
        WORLD="final_world_R&A.world"
        return
    fi
    echo "Select World:"
    for i in "${!world_list[@]}"; do
        echo "  [$((i + 1))] ${world_list[$i]}"
    done
    read -r -p "Choose world [1-${#world_list[@]}] (default 1): " wchoice
    wchoice="${wchoice:-1}"
    if [[ "$wchoice" =~ ^[0-9]+$ ]] && [ "$wchoice" -ge 1 ] && [ "$wchoice" -le "${#world_list[@]}" ]; then
        WORLD="${world_list[$((wchoice - 1))]}"
    else
        WORLD="${world_list[0]}"
    fi
}

# If no mode specified, prompt interactively
if [ -z "$MODE" ]; then
    echo "========================================================================"
    echo "🪐 MARS YARD SIMULATION LAUNCHER (MarsRover1 + New Control Station GUI)"
    echo "========================================================================"
    echo "Select Operating Mode:"
    echo "  [1] Production Sim (Clean TF for SLAM/EKF/Nav2, no GUI)"
    echo "  [2] Production Sim + New Control Station GUI (Full System profile)"
    echo "  [3] Standalone Teleop (Sim TF + New Control Station GUI + Guard)"
    echo "  [4] World Only (Launch simulation world without rover)"
    echo "  [5] New Control Station GUI Only (Connect to existing simulation)"
    read -r -p "Choose option [1-5] (default 1): " choice
    case "$choice" in
        2) MODE="prod_gui" ;;
        3) MODE="test" ;;
        4) MODE="prod"; TARGET="world_only" ;;
        5) TARGET="gui_only" ;;
        *) MODE="prod" ;;
    esac
fi

if [[ "$STEERING_MODE" != "locked" && "$STEERING_MODE" != "independent" ]]; then
    echo "--steering must be locked or independent" >&2
    exit 2
fi
if [ "$STEERING_MODE" = "independent" ] && [ "$MODE" != "validate" ]; then
    echo "Use --mode validate for independent steering tests" >&2
    exit 2
fi

if [ "$MODE" = "validate" ] && [ -z "$WORLD" ]; then
    WORLD="empty_with_sensors.sdf"
fi

if [ -z "$WORLD" ]; then
    if [ -t 0 ] && [ "$TARGET" != "gui_only" ]; then
        echo ""
        choose_world_interactive
    else
        WORLD="final_world_R&A.world"
    fi
fi

case "$MODE" in
    prod|prod_gui|test|validate|"") ;;
    *) echo "Unknown mode: $MODE" >&2; exit 2 ;;
esac
# Execute selection
case "$TARGET" in
    world_only)
        echo "🌍 Launching Mars Yard world only (world: $WORLD)..."
        exec ros2 launch worlds launch_map.launch.py "world:=$WORLD"
        ;;
    gui_only|teleop_only)
        echo "🎮 Launching New Rover Control Station GUI..."
        exec bash "$SCRIPT_DIR/launch_new_gui.sh" --rover --world "$WORLD"
        ;;
    full)
        if [ "$MODE" = "validate" ]; then
            echo "Launching MarsRover1 validation: $WORLD (no Control Station, SLAM, or navigation)."
            exec ros2 launch my_robot_description gazebo.launch.py \
                "world:=$WORLD" "gui:=$GAZEBO_GUI" "steering_mode:=$STEERING_MODE" \
                publish_map_tf:=true bridge_sim_tf:=true
        elif [ "$MODE" = "test" ]; then
            echo "🚀 Launching MarsRover1 Simulation + New Control Station GUI (Standalone Teleop)..."
            exec ros2 launch my_robot_description gazebo_with_teleop.launch.py \
                "world:=$WORLD" \
                publish_map_tf:=true \
                publish_camera_tf:=false \
                bridge_sim_tf:=true \
                gui_profile:=gazebo-teleop
        elif [ "$MODE" = "prod_gui" ]; then
            echo "🚀 Launching MarsRover1 Simulation + New Control Station GUI (Full System TF)..."
            exec ros2 launch my_robot_description gazebo_with_teleop.launch.py \
                "world:=$WORLD" \
                publish_map_tf:=false \
                publish_camera_tf:=false \
                bridge_sim_tf:=false \
                gui_profile:=full-sim \
                use_teleop_guard:=true
        else
            echo "🚀 Launching MarsRover1 Simulation in PRODUCTION mode (Clean TF for EKF/SLAM)..."
            exec ros2 launch my_robot_description gazebo.launch.py \
                "world:=$WORLD" "gui:=$GAZEBO_GUI" \
                publish_map_tf:=false \
                publish_camera_tf:=false \
                bridge_sim_tf:=false
        fi
        ;;
    *) echo "Unknown target: $TARGET" >&2; exit 2 ;;
esac
