# Terrain geometry / terrain_geometry

This directory groups the terrain geometry files used by terrain geometry.

The node transforms finite points into base_link, crops the region, splits ground, downsamples, removes outliers and clusters with DBSCAN. It publishes boxes and markers. Optional memory associates local observations across frames using odometry.

## Contents

[__init__.py](__init__.py) · [clustering.py](clustering.py) · [costmap_inflation.py](costmap_inflation.py) · [ground_removal.py](ground_removal.py) · [obstacle_features.py](obstacle_features.py) · [obstacle_memory.py](obstacle_memory.py) · [obstacle_tracking.py](obstacle_tracking.py) · [occupancy_grid.py](occupancy_grid.py) · [outlier_filter.py](outlier_filter.py) · [performance_profiling.py](performance_profiling.py) · [roi_filter.py](roi_filter.py) · [surface_risk.py](surface_risk.py) · [terrain_node.py](terrain_node.py) · [tf_transform.py](tf_transform.py) · [visualization.py](visualization.py) · [voxel_filter.py](voxel_filter.py)

## Integration limits

Controlled ground tests in INTEGRATION_REVIEW.md found classification errors. False ground obstacles can block valid paths. Missing TF is different from observed free space.

## Review step

Use ground_only and a known box at matching floor height. Inspect ground and clustered clouds before tuning Nav2 inflation.

[System architecture](../../../ARCHITECTURE.md)
