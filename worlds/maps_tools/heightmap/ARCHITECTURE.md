# Simulation environments / heightmap

This directory groups the heightmap files used by simulation environments.

Gazebo resolves the selected world, terrain, marker boards and rocks. Camera rays and contact physics create sensor observations. The height and traversal grids are offline products. RTAB-Map builds the live /map independently.

## Contents

[HEIGHTMAP_TASK.md](HEIGHTMAP_TASK.md) · [__init__.py](__init__.py) · [data](data) · [heightmap_generator.py](heightmap_generator.py) · [visualize_heightmap.py](visualize_heightmap.py)

## Integration limits

World filenames and internal SDF names can differ. An incorrect name breaks scoped camera bridges. Offline costs do not enter Nav2 automatically.

## Review step

Start with empty_with_sensors.sdf from the rover package. Then select the quoted Mars Yard file and confirm all camera streams before comparing maps.

[System architecture](../../../ARCHITECTURE.md)
