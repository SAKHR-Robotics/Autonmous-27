# Planner fixtures / pathplanner_mock_tools

A mock rover integrates Twist, supplies localization and draws markers. A synthetic map and detections exercise production Nav2.

## Contents

[README.md](README.md) · [custom_maps](custom_maps) · [launch](launch) · [maps](maps) · [package.xml](package.xml) · [pathplanner_mock_tools](pathplanner_mock_tools) · [resource](resource) · [rviz](rviz) · [setup.cfg](setup.cfg) · [setup.py](setup.py) · [test](test)

## Integration limits

Marking-only fixtures lack camera rays for clearing.

## Review step

Compare mock truth with controller odometry and repeat clearing checks in Gazebo.

[System architecture](../../../../ARCHITECTURE.md)
