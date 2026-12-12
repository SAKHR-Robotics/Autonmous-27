# Observers and evidence / slam

This directory groups the slam files used by observers and evidence.

Benchmarks separate scenario generation, observations and scoring. Planning uses action results and geometry. SLAM probes compare odometry streams. Perception timing isolates helper costs.

## Contents

[Readme.md](Readme.md) · [SlamTesterDoc.md](SlamTesterDoc.md) · [slam_test_tools](slam_test_tools)

## Integration limits

These measurements have different units and test boundaries. A timing result cannot establish classification accuracy.

## Review step

Keep raw observations with each report and label synthetic versus simulated inputs.

[System architecture](../../../ARCHITECTURE.md)
