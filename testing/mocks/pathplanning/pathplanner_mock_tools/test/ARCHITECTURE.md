# Planner fixtures / test

Regression cases exercise the package contracts independently of a complete mission. Read fixture inputs before interpreting results.

A mock rover integrates Twist, supplies localization and draws markers. A synthetic map and detections exercise production Nav2.

## Contents

[test_mock_fault_injection.py](test_mock_fault_injection.py)

## Integration limits

Marking-only fixtures lack camera rays for clearing.

## Review step

Compare mock truth with controller odometry and repeat clearing checks in Gazebo.

[System architecture](../../../../../ARCHITECTURE.md)
