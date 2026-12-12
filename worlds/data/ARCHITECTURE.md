# Simulation environments / data

This directory groups the data files used by simulation environments.

Gazebo resolves the selected world, terrain, marker boards and rocks. Camera rays and contact physics create sensor observations. The height and traversal grids are offline products. RTAB-Map builds the live /map independently.

## Contents

[costmap.npz](costmap.npz) · [costmap.png](costmap.png) · [costmap_detailed.png](costmap_detailed.png) · [csv](csv) · [heightmap.npz](heightmap.npz) · [heightmap.png](heightmap.png) · [heightmap_3d.png](heightmap_3d.png) · [heightmap_contour.png](heightmap_contour.png) · [heightmap_hillshade.png](heightmap_hillshade.png) · [metadata.txt](metadata.txt) · [obstacle_data.npy](obstacle_data.npy) · [obstacle_data_info.txt](obstacle_data_info.txt)

## Integration limits

World filenames and internal SDF names can differ. An incorrect name breaks scoped camera bridges. Offline costs do not enter Nav2 automatically.

## Review step

Start with empty_with_sensors.sdf from the rover package. Then select the quoted Mars Yard file and confirm all camera streams before comparing maps.

[System architecture](../../ARCHITECTURE.md)
