# Terrain geometry / launch

Launch descriptions select nodes, topic remaps, clock and optional stages. Check the declared defaults before composing them.

The node transforms finite points into base_link, crops the region, splits ground, downsamples, removes outliers and clusters with DBSCAN. It publishes boxes and markers. Optional memory associates local observations across frames using odometry.

## Contents

[obstacle_memory.launch.py](obstacle_memory.launch.py) · [perception_system.launch.py](perception_system.launch.py) · [rviz.launch.py](rviz.launch.py) · [terrain.launch.py](terrain.launch.py)

## Integration limits

Controlled ground tests in INTEGRATION_REVIEW.md found classification errors. False ground obstacles can block valid paths. Missing TF is different from observed free space.

## Review step

Use ground_only and a known box at matching floor height. Inspect ground and clustered clouds before tuning Nav2 inflation.

[System architecture](../../../ARCHITECTURE.md)
