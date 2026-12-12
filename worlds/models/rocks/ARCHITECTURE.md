# Simulation environments / rocks

This directory groups the rocks files used by simulation environments.

Gazebo resolves the selected world, terrain, marker boards and rocks. Camera rays and contact physics create sensor observations. The height and traversal grids are offline products. RTAB-Map builds the live /map independently.

## Contents

[rock_1](rock_1) · [rock_2](rock_2) · [rock_3](rock_3) · [rock_4](rock_4) · [rock_5](rock_5) · [rock_6](rock_6) · [rock_7](rock_7) · [rock_8](rock_8) · [rock_9](rock_9)

## Integration limits

World filenames and internal SDF names can differ. An incorrect name breaks scoped camera bridges. Offline costs do not enter Nav2 automatically.

## Review step

Start with empty_with_sensors.sdf from the rover package. Then select the quoted Mars Yard file and confirm all camera streams before comparing maps.

[System architecture](../../../ARCHITECTURE.md)
