# Simulation environments / textures

Surface images are referenced by model materials. Missing paths can leave valid geometry without its intended camera appearance.

Gazebo resolves the selected world, terrain, marker boards and rocks. Camera rays and contact physics create sensor observations. The height and traversal grids are offline products. RTAB-Map builds the live /map independently.

## Contents

[marsyard_coordsys_exact.jpg](marsyard_coordsys_exact.jpg) · [marsyard_coordsys_exact.png](marsyard_coordsys_exact.png) · [marsyard_coordsys_exact_closed.jpg](marsyard_coordsys_exact_closed.jpg) · [marsyard_coordsys_exact_closed.png](marsyard_coordsys_exact_closed.png)

## Integration limits

World filenames and internal SDF names can differ. An incorrect name breaks scoped camera bridges. Offline costs do not enter Nav2 automatically.

## Review step

Start with empty_with_sensors.sdf from the rover package. Then select the quoted Mars Yard file and confirm all camera streams before comparing maps.

[System architecture](../../../../../ARCHITECTURE.md)
