# Simulation environments / worlds

This directory groups the worlds files used by simulation environments.

Gazebo resolves the selected world, terrain, marker boards and rocks. Camera rays and contact physics create sensor observations. The height and traversal grids are offline products. RTAB-Map builds the live /map independently.

## Contents

[final_world_R&A.world](final_world_R%26A.world) · [final_world_RA.world](final_world_RA.world) · [marsyard.world](marsyard.world) · [world1.world](world1.world) · [world_Rotated.world](world_Rotated.world) · [world_Rotated_Aruco.world](world_Rotated_Aruco.world)

## Integration limits

World filenames and internal SDF names can differ. An incorrect name breaks scoped camera bridges. Offline costs do not enter Nav2 automatically.

## Review step

Start with empty_with_sensors.sdf from the rover package. Then select the quoted Mars Yard file and confirm all camera streams before comparing maps.

[System architecture](../../ARCHITECTURE.md)
