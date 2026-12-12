# Terrain geometry / config

Parameter files control runtime behavior. Node names must match the YAML keys. Launch overrides take precedence.

The node transforms finite points into base_link, crops the region, splits ground, downsamples, removes outliers and clusters with DBSCAN. It publishes boxes and markers. Optional memory associates local observations across frames using odometry.

## Contents

[obstacle_memory.yaml](obstacle_memory.yaml)

## Integration limits

Controlled ground tests in INTEGRATION_REVIEW.md found classification errors. False ground obstacles can block valid paths. Missing TF is different from observed free space.

## Review step

Use ground_only and a known box at matching floor height. Inspect ground and clustered clouds before tuning Nav2 inflation.

[System architecture](../../../ARCHITECTURE.md)
