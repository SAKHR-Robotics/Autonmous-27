# Combined startup / rviz

RViz presets select a fixed frame, message subscriptions and display policies. A blank view can indicate missing transforms or incompatible QoS.

perception.launch.py passes one clock and the camera topics to both branches. Optional memory replaces the direct obstacle publisher. Risk, memory, global marker mapping and landmark adaptation are off by default.

## Contents

[perception_system_view.rviz](perception_system_view.rviz)

## Integration limits

Changing the perception input cloud does not rewrite Nav2 clearing_depth. A remapped camera must reach both consumers.

## Review step

Confirm one publisher on /perception/obstacles_only and verify the clearing cloud separately.

[System architecture](../../../ARCHITECTURE.md)
