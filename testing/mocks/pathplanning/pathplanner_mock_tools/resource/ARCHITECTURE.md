# Planner fixtures / resource

The marker file registers the package in the ament resource index so ROS can locate its installed share directory.

A mock rover integrates Twist, supplies localization and draws markers. A synthetic map and detections exercise production Nav2.

## Contents

[pathplanner_mock_tools](pathplanner_mock_tools)

## Integration limits

Marking-only fixtures lack camera rays for clearing.

## Review step

Compare mock truth with controller odometry and repeat clearing checks in Gazebo.

[System architecture](../../../../../ARCHITECTURE.md)
