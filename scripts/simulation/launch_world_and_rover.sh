#!/usr/bin/env bash
# Start Mars Yard with SLAM-owned TF, or an isolated sensor fixture.
# ==============================================================================

set -e

SCRIPT_DIR="$(dirname "$(realpath "${BASH_SOURCE[0]}")")"
WORKSPACE_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"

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

MODE=prod
GAZEBO_GUI=true
STEERING_MODE=locked
ROCKER=true
while (($#)); do
    case "$1" in
        --mode|-m|--steering|--rocker)
            [[ $# -ge 2 ]] || { echo "Missing value for $1" >&2; exit 2; }
            if [[ "$1" == --steering ]]; then STEERING_MODE="$2"
            elif [[ "$1" == --rocker ]]; then ROCKER="$2"
            else MODE="$2"; fi
            shift 2 ;;
        --headless) GAZEBO_GUI=false; shift ;;
        --help|-h)
            echo "Usage: $0 [--mode prod|test|validate] [--headless] [--steering locked|independent|coordinated|per_wheel] [--rocker true|false]"
            exit 0 ;;
        *) echo "Unknown option: $1" >&2; exit 2 ;;
    esac
done

if [[ "$STEERING_MODE" != "locked" && "$STEERING_MODE" != "independent" && "$STEERING_MODE" != "coordinated" && "$STEERING_MODE" != "per_wheel" ]]; then
    echo "--steering must be locked, independent, coordinated or per_wheel" >&2
    exit 2
fi
if [[ "$ROCKER" != "true" && "$ROCKER" != "false" ]]; then
    echo "--rocker must be true or false" >&2
    exit 2
fi

case "$MODE" in
    prod)
        world='final_world_R&A.world'
        standalone=false ;;
    validate)
        world=empty_with_sensors.sdf
        standalone=true ;;
    test)
        [[ "$GAZEBO_GUI" == true ]] || { echo "Standalone teleop requires a display" >&2; exit 2; }
        exec ros2 launch my_robot_description gazebo_with_teleop.launch.py \
            world:=empty_with_sensors.sdf publish_map_tf:=true publish_camera_tf:=false \
            bridge_sim_tf:=true gui_profile:=gazebo-teleop ;;
    *) echo "Unknown mode: $MODE" >&2; exit 2 ;;
esac
exec ros2 launch my_robot_description gazebo.launch.py \
    "world:=$world" "gui:=$GAZEBO_GUI" "steering_mode:=$STEERING_MODE" \
    "rocker_suspension:=$ROCKER" \
    "publish_map_tf:=$standalone" publish_camera_tf:=false "bridge_sim_tf:=$standalone"
