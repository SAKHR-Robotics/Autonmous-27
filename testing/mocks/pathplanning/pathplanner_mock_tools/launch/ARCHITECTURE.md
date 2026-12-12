# Planner fixtures / launch

Launch descriptions select nodes, topic remaps, clock and optional stages. Check the declared defaults before composing them.

A mock rover integrates Twist, supplies localization and draws markers. A synthetic map and detections exercise production Nav2.

## Contents

[mocked_planner.launch.py](mocked_planner.launch.py) · [test_planner_standalone.launch.py](test_planner_standalone.launch.py)

## Integration limits

Marking-only fixtures lack camera rays for clearing.

## Review step

Compare mock truth with controller odometry and repeat clearing checks in Gazebo.

[System architecture](../../../../../ARCHITECTURE.md)
