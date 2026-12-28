#!/usr/bin/env bash
# ==============================================================================
# 👁️ Perception Subsystem Launcher (Modular & Interactive)
# ==============================================================================
# Usage:
#   ./scripts/simulation/launch_perception.sh                     # Interactive Menu
#   ./scripts/simulation/launch_perception.sh --mode prod         # Production (costmap bypass ON, RViz OFF)
#   ./scripts/simulation/launch_perception.sh --mode test         # Standalone (wall time, costmap ON, RViz ON)
#   ./scripts/simulation/launch_perception.sh --node terrain      # Terrain geometry only
#   ./scripts/simulation/launch_perception.sh --mode prod --terrain-profile mars_rover1
#   ./scripts/simulation/launch_perception.sh --node marker       # ArUco marker detection only
# ==============================================================================

set -e

SCRIPT_DIR="$(dirname "$(realpath "${BASH_SOURCE[0]}")")"
WORKSPACE_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"

# Source ROS 2 environment
if [ -z "$ROS_DISTRO" ]; then
    if [ -f "/opt/ros/jazzy/setup.bash" ]; then
        source /opt/ros/jazzy/setup.bash
    elif [ -f "/opt/ros/humble/setup.bash" ]; then
        source /opt/ros/humble/setup.bash
    fi
fi

# Source workspace install
if [ -f "$WORKSPACE_ROOT/install/setup.bash" ]; then
    source "$WORKSPACE_ROOT/install/setup.bash"
fi

CLOCK=true
TERRAIN_PROFILE=generic
MODE=""
NODE="full"

while [[ $# -gt 0 ]]; do
    [[ $# -ge 2 ]] || { echo "Missing value for $1" >&2; exit 2; }
    case "$1" in
        --terrain-profile)
            TERRAIN_PROFILE="$2"
            shift 2
            ;;
        --use-sim-time)
            CLOCK="$2"
            shift 2
            ;;
        --mode|-m)
            MODE="$2"
            shift 2
            ;;
        --node|-n)
            NODE="$2"
            shift 2
            ;;
        *)
            echo "Unknown option: $1" >&2; exit 2
            ;;
    esac
done

if [ -z "$MODE" ] && [ "$NODE" = "full" ]; then
    echo "========================================================================"
    echo "👁️ PERCEPTION SUBSYSTEM LAUNCHER"
    echo "========================================================================"
    echo "Select Operating Mode or Specific Pipeline:"
    echo "  [1] Production (Unified Terrain & ArUco, costmap bypass ON for Nav2)"
    echo "  [2] Standalone Testing (Synthetic inputs, real processing, 2D costmap and RViz)"
    echo "  [3] Terrain Geometry Only (Rock clustering & bounding boxes)"
    echo "  [4] ArUco Marker Detection & Tracking Only"
    echo "  [5] ArUco Action Interface Node Only (/marker_detection/targets)"
    read -p "Choose option [1-5] (default 1): " choice
    case "$choice" in
        2) MODE="test" ;;
        3) NODE="terrain" ;;
        4) NODE="marker" ;;
        5) NODE="action" ;;
        *) MODE="prod" ;;
    esac
fi

[[ "$CLOCK" == true || "$CLOCK" == false ]] || { echo 'Invalid clock' >&2; exit 2; }
[[ "${MODE:-prod}" == prod || "$MODE" == test ]] || { echo 'Invalid mode' >&2; exit 2; }
case "$NODE" in
    terrain)
        echo "🪨 Starting Terrain Geometry Pipeline only..."
        ros2 launch terrain_geometry terrain.launch.py "use_sim_time:=$CLOCK" \
            "terrain_profile:=$TERRAIN_PROFILE" enable_costmap:=false
        ;;
    marker)
        echo "🏷️ Starting ArUco Marker Branch only..."
        ros2 launch marker_detection marker_branch.launch.py "use_sim_time:=$CLOCK"
        ;;
    action)
        echo "🎯 Starting Marker Action Interface Node only..."
        ros2 launch marker_detection marker_action_interface.launch.py "use_sim_time:=$CLOCK"
        ;;
    full)
        if [ "$MODE" = "test" ]; then
            echo "👁️ Launching Perception in STANDALONE TESTING mode..."
            ros2 launch perception_test_tools test_stack.launch.py pipeline:=all
        else
            echo "👁️ Launching Perception in PRODUCTION mode (Clean defaults for Nav2)..."
            ros2 launch perception_bringup perception.launch.py \
                "use_sim_time:=$CLOCK" \
                "terrain_profile:=$TERRAIN_PROFILE" \
                enable_costmap:=false \
                launch_rviz:=false
        fi
        ;;
    *) echo "Unknown node: $NODE" >&2; exit 2 ;;
esac
