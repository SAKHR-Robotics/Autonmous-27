# Estimator probe / slam_test_tools

This directory groups the slam test tools files used by estimator probe.

The local fixture adapts mock side joints into four wheel signals. The probe commands stationary, straight and turning phases followed by sensor loss and recovery.

## Contents

[__init__.py](__init__.py) · [costmap_test_stub.py](costmap_test_stub.py) · [ekf_validator.py](ekf_validator.py) · [local_estimator_probe.py](local_estimator_probe.py) · [mock_aruco_publisher.py](mock_aruco_publisher.py)

## Integration limits

Eight interface checks passed while the largest matched position error reached 0.330 m.

## Review step

Investigate the turn phase with time-aligned truth, raw wheels and EKF output.

[System architecture](../../../../../ARCHITECTURE.md)
