#!/usr/bin/env bash
# ==============================================================================
# 🗺️ Path Planning & Navigation Launcher (Modular & Interactive)
# ==============================================================================
# Usage:
#   ./scripts/simulation/launch_planning.sh                     # Interactive Menu
#   ./scripts/simulation/launch_planning.sh --mode prod         # Production (with live SLAM map)
#   ./scripts/simulation/launch_planning.sh --mode test         # Standalone (dummy map + static anchor)
#   ./scripts/simulation/launch_planning.sh --node bridge       # Costmap bridge node only
# ==============================================================================

set -e

SCRIPT_DIR="$(dirname "$(realpath "${BASH_SOURCE[0]}")")"
WORKSPACE_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"

# Source ROS 2 environment
if [ -z "$ROS_DISTRO" ]; then
    if [ -f "/opt/ros/jazzy/setup.bash" ]; then
        source /opt/ros/jazzy/setup.bash
    fi
fi

if [ "${ROS_DISTRO:-}" != "jazzy" ]; then
    echo "Run this launcher inside autonomous27:jazzy with the Jazzy overlay sourced." >&2
    exit 1
fi

# Source workspace install
if [ -f "$WORKSPACE_ROOT/install/setup.bash" ]; then
    source "$WORKSPACE_ROOT/install/setup.bash"
fi

CLOCK=true
MODE=""
NODE="full"

while [[ $# -gt 0 ]]; do
    [[ $# -ge 2 ]] || { echo "Missing value for $1" >&2; exit 2; }
    case "$1" in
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
    echo "🗺️ PATH PLANNING & NAV2 LAUNCHER"
    echo "========================================================================"
    echo "Select Operating Mode or Specific Component:"
    echo "  [1] Production Navigation (Integrated with live SLAM /map & Perception)"
    echo "  [2] Standalone Navigation Testing (dummy_map.yaml + static map anchor)"
    echo "  [3] Costmap Perception Bridge Node Only (Dense 3D PointCloud publisher)"
    echo "  [4] Smac Global Planner Server Only"
    echo "  [5] MPPI Local Controller Server Only"
    read -p "Choose option [1-5] (default 1): " choice
    case "$choice" in
        2) MODE="test" ;;
        3) NODE="bridge" ;;
        4) NODE="planner" ;;
        5) NODE="controller" ;;
        *) MODE="prod" ;;
    esac
fi

[[ "$CLOCK" == true || "$CLOCK" == false ]] || { echo 'Invalid clock' >&2; exit 2; }
[[ "${MODE:-prod}" == prod || "$MODE" == test ]] || { echo 'Invalid mode' >&2; exit 2; }
case "$NODE" in
    bridge)
        echo "🌉 Starting Costmap Perception Bridge Node only..."
        ros2 run erc_path_planner costmap_bridge_node --ros-args -p "use_sim_time:=$CLOCK"
        ;;
    planner)
        echo "📐 Starting Smac Planner Server only..."
        ros2 launch erc_path_planner planner.launch.py "use_sim_time:=$CLOCK"
        ;;
    controller)
        echo "🎮 Starting MPPI Controller Server only..."
        ros2 launch erc_path_planner controller.launch.py "use_sim_time:=$CLOCK"
        ;;
    full)
        if [ "$MODE" = "test" ]; then
            echo "🗺️ Launching Nav2 Stack in STANDALONE TESTING mode (dummy map)..."
            ros2 launch pathplanner_mock_tools test_planner_standalone.launch.py "use_sim_time:=$CLOCK"
        else
            echo "🗺️ Launching Nav2 Stack in PRODUCTION mode (RTAB-Map SLAM map)..."
            ros2 launch erc_path_planner path_planning.launch.py \
                use_slam:=true \
                "use_sim_time:=$CLOCK" \
                autostart:=true
        fi
        ;;
    *) echo "Unknown node: $NODE" >&2; exit 2 ;;
esac
