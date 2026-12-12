# Simulation environments / worlds

Gazebo resolves the selected world, terrain, marker boards and rocks. Camera rays and contact physics create sensor observations. The height and traversal grids are offline products. RTAB-Map builds the live /map independently.

## Contents

[CMakeLists.txt](CMakeLists.txt) · [README.md](README.md) · [data](data) · [docs](docs) · [launch](launch) · [launch_world.sh](launch_world.sh) · [maps_tools](maps_tools) · [models](models) · [package.xml](package.xml) · [worlds](worlds)

## Integration limits

World filenames and internal SDF names can differ. An incorrect name breaks scoped camera bridges. Offline costs do not enter Nav2 automatically.

## Review step

Start with empty_with_sensors.sdf from the rover package. Then select the quoted Mars Yard file and confirm all camera streams before comparing maps.

[System architecture](../ARCHITECTURE.md)
