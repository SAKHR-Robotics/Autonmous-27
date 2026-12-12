# Camera fixtures / rviz

RViz presets select a fixed frame, message subscriptions and display policies. A blank view can indicate missing transforms or incompatible QoS.

The feeder projects known geometry and publishes synthetic images, depth, calibration, clouds and expected markers. RViz remaps sensor inputs into /testing/perception.

## Contents

[perception_test_view.rviz](perception_test_view.rviz)

## Integration limits

The default flat floor at zero differs from the current base-relative ground plane.

## Review step

Repeat with ground_z_offset:=-0.4282915 and compare expected versus detected obstacles.

[System architecture](../../../../../ARCHITECTURE.md)
