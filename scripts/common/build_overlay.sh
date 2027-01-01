#!/usr/bin/env bash
# Source inside the managed container. Each session has a private /tmp/gui_ws.
source /opt/ros/jazzy/setup.bash
cd /tmp/gui_ws
core=(/workspace/Perception/marker_detection /workspace/Perception/marker_detection_msgs /workspace/SLAM/rover_slam /workspace/Perception/terrain_geometry
      /workspace/Perception/terrain_geometry_msgs /workspace/PathPlanning/erc_path_planner)
gazebo=(/workspace/Rover/my_robot_description /workspace/worlds)
case "$1" in
    supervised-sim) packages=("${gazebo[@]}" "${core[@]}") ;;
    gazebo-teleop|full-sim) packages=("${gazebo[@]}") ;;
    physical-monitor) packages=("${core[@]}") ;;
    *) echo "Unknown build profile: $1" >&2; exit 2 ;;
esac
colcon --log-base /tmp/gui_ws/log build --base-paths "${packages[@]}" \
    --build-base /tmp/gui_ws/build --install-base /tmp/gui_ws/install \
    --symlink-install --cmake-args -DBUILD_TESTING=OFF
source /tmp/gui_ws/install/setup.bash
