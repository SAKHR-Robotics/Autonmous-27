# Terrain benchmark / resource

The marker file registers the package in the ament resource index so ROS can locate its installed share directory.

Synthetic XYZ frames exercise terrain helpers and measure processing cost outside the ROS graph.

## Contents

[perception_benchmark_tools](perception_benchmark_tools)

## Integration limits

This excludes camera transport, TF waits and downstream response.

## Review step

Compare timing with live frame latency and labeled terrain errors.

[System architecture](../../../../../ARCHITECTURE.md)
