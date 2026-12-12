# Sensor fixtures / slam_mock_tools

This directory groups the slam mock tools files used by sensor fixtures.

The adapter converts side-joint motion into wheel and IMU observations, with selectable dropout.

## Contents

[__init__.py](__init__.py) · [costmap_test_stub.py](costmap_test_stub.py) · [image_gate.py](image_gate.py) · [mock_aruco_publisher.py](mock_aruco_publisher.py) · [rover_sensor_adapter.py](rover_sensor_adapter.py)

## Integration limits

The shared kinematic source limits independence and cannot reproduce real terrain slip.

## Review step

Compare loss and recovery phases against /testing/slam/truth.

[System architecture](../../../../../ARCHITECTURE.md)
