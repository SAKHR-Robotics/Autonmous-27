#!/usr/bin/env bash
# Build outside the read-only source mount. The container owns this temporary overlay.
set -e
source /opt/ros/jazzy/setup.bash
cd /tmp/gui_ws
case "$1" in
    rover) packages=(my_robot_description worlds) ;;
    slam) packages=(slam_test_tools rover_slam) ;;
    perception) packages=(perception_test_tools perception_bringup) ;;
    planning) packages=(pathplanner_mock_tools erc_path_planner) ;;
    full) packages=(my_robot_description worlds rover_slam perception_bringup erc_path_planner) ;;
    *) exit 2 ;;
esac
colcon build --base-paths /workspace --packages-up-to "${packages[@]}" \
    --symlink-install --cmake-args -DBUILD_TESTING=OFF
export ROVER_INSTALL_DIR=/tmp/gui_ws/install
exec bash /workspace/scripts/simulation/launch_system.sh "$@"
