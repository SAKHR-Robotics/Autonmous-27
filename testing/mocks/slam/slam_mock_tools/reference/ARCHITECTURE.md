# Sensor fixtures / reference

This directory groups the reference files used by sensor fixtures.

The adapter converts side-joint motion into wheel and IMU observations, with selectable dropout.

## Contents

[legacy_pose_fixture.py](legacy_pose_fixture.py)

## Integration limits

The shared kinematic source limits independence and cannot reproduce real terrain slip.

## Review step

Compare loss and recovery phases against /testing/slam/truth.

[System architecture](../../../../../ARCHITECTURE.md)
