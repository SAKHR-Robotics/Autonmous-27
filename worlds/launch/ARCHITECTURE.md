# Simulation environments / launch

Launch descriptions select nodes, topic remaps, clock and optional stages. Check the declared defaults before composing them.

Gazebo resolves the selected world, terrain, marker boards and rocks. Camera rays and contact physics create sensor observations. The height and traversal grids are offline products. RTAB-Map builds the live /map independently.

## Contents

[final_world_R_A.launch.py](final_world_R_A.launch.py) · [launch_map.launch.py](launch_map.launch.py) · [marsyard.launch.py](marsyard.launch.py) · [world1.launch.py](world1.launch.py) · [world_Rotated.launch.py](world_Rotated.launch.py) · [world_Rotated_Aruco.launch.py](world_Rotated_Aruco.launch.py)

## Integration limits

World filenames and internal SDF names can differ. An incorrect name breaks scoped camera bridges. Offline costs do not enter Nav2 automatically.

## Review step

Start with empty_with_sensors.sdf from the rover package. Then select the quoted Mars Yard file and confirm all camera streams before comparing maps.

[System architecture](../../ARCHITECTURE.md)
