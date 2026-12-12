# Terrain geometry / test

Regression cases exercise the package contracts independently of a complete mission. Read fixture inputs before interpreting results.

The node transforms finite points into base_link, crops the region, splits ground, downsamples, removes outliers and clusters with DBSCAN. It publishes boxes and markers. Optional memory associates local observations across frames using odometry.

## Contents

[test_observation_semantics.py](test_observation_semantics.py) · [test_obstacle_memory.py](test_obstacle_memory.py) · [test_pointcloud_layout.py](test_pointcloud_layout.py) · [test_surface_risk.py](test_surface_risk.py) · [test_tf_temporal.py](test_tf_temporal.py)

## Integration limits

Controlled ground tests in INTEGRATION_REVIEW.md found classification errors. False ground obstacles can block valid paths. Missing TF is different from observed free space.

## Review step

Use ground_only and a known box at matching floor height. Inspect ground and clustered clouds before tuning Nav2 inflation.

[System architecture](../../../ARCHITECTURE.md)
