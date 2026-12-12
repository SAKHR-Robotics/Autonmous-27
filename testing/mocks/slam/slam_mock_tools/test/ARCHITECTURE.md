# Sensor fixtures / test

Regression cases exercise the package contracts independently of a complete mission. Read fixture inputs before interpreting results.

The adapter converts side-joint motion into wheel and IMU observations, with selectable dropout.

## Contents

[test_rover_sensor_adapter.py](test_rover_sensor_adapter.py)

## Integration limits

The shared kinematic source limits independence and cannot reproduce real terrain slip.

## Review step

Compare loss and recovery phases against /testing/slam/truth.

[System architecture](../../../../../ARCHITECTURE.md)
