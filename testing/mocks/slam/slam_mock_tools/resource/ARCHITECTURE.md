# Sensor fixtures / resource

The marker file registers the package in the ament resource index so ROS can locate its installed share directory.

The adapter converts side-joint motion into wheel and IMU observations, with selectable dropout.

## Contents

[slam_mock_tools](slam_mock_tools)

## Integration limits

The shared kinematic source limits independence and cannot reproduce real terrain slip.

## Review step

Compare loss and recovery phases against /testing/slam/truth.

[System architecture](../../../../../ARCHITECTURE.md)
