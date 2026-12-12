# Terrain geometry / resource

The marker file registers the package in the ament resource index so ROS can locate its installed share directory.

The node transforms finite points into base_link, crops the region, splits ground, downsamples, removes outliers and clusters with DBSCAN. It publishes boxes and markers. Optional memory associates local observations across frames using odometry.

## Contents

[terrain_geometry](terrain_geometry)

## Integration limits

Controlled ground tests in INTEGRATION_REVIEW.md found classification errors. False ground obstacles can block valid paths. Missing TF is different from observed free space.

## Review step

Use ground_only and a known box at matching floor height. Inspect ground and clustered clouds before tuning Nav2 inflation.

[System architecture](../../../ARCHITECTURE.md)
