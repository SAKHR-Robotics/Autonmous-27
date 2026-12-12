# Planner fixtures / pathplanner_mock_tools

This directory groups the pathplanner mock tools files used by planner fixtures.

A mock rover integrates Twist, supplies localization and draws markers. A synthetic map and detections exercise production Nav2.

## Contents

[__init__.py](__init__.py) · [algo_node.py](algo_node.py) · [drop_stone.py](drop_stone.py) · [generate_benchmark_maps.py](generate_benchmark_maps.py) · [mock_base.py](mock_base.py) · [mock_perception.py](mock_perception.py) · [mock_rover_sim.py](mock_rover_sim.py) · [scene_assets.py](scene_assets.py)

## Integration limits

Marking-only fixtures lack camera rays for clearing.

## Review step

Compare mock truth with controller odometry and repeat clearing checks in Gazebo.

[System architecture](../../../../../ARCHITECTURE.md)
