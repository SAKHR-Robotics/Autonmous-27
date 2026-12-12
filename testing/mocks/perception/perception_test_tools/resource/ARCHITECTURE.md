# Camera fixtures / resource

The marker file registers the package in the ament resource index so ROS can locate its installed share directory.

The feeder projects known geometry and publishes synthetic images, depth, calibration, clouds and expected markers. RViz remaps sensor inputs into /testing/perception.

## Contents

[perception_test_tools](perception_test_tools)

## Integration limits

The default flat floor at zero differs from the current base-relative ground plane.

## Review step

Repeat with ground_z_offset:=-0.4282915 and compare expected versus detected obstacles.

[System architecture](../../../../../ARCHITECTURE.md)
