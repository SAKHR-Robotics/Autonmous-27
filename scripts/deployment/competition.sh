#!/usr/bin/env bash
# Run inside the managed GUI container. Keep build products off the host.
set -e
source /opt/ros/jazzy/setup.bash
cd /tmp/gui_ws
colcon build --base-paths /workspace/SLAM/rover_slam \
    /workspace/Perception/terrain_geometry /workspace/Perception/terrain_geometry_msgs \
    /workspace/PathPlanning/erc_path_planner --symlink-install --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
echo "Launching competition modules"
exec ros2 launch /workspace/scripts/deployment/competition.launch.py
