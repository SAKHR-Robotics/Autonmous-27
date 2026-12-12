# Terrain benchmark / perception_benchmark_tools

This directory groups the perception benchmark tools files used by terrain benchmark.

Synthetic XYZ frames exercise terrain helpers and measure processing cost outside the ROS graph.

## Contents

[__init__.py](__init__.py) · [terrain_benchmark.py](terrain_benchmark.py)

## Integration limits

This excludes camera transport, TF waits and downstream response.

## Review step

Compare timing with live frame latency and labeled terrain errors.

[System architecture](../../../../../ARCHITECTURE.md)
