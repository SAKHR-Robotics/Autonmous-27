# Simulation environments / meshes

Mesh assets provide visual geometry. Check scaling and local origins against the model definition.

Gazebo resolves the selected world, terrain, marker boards and rocks. Camera rays and contact physics create sensor observations. The height and traversal grids are offline products. RTAB-Map builds the live /map independently.

## Contents

[mars_yard_exact.mtl](mars_yard_exact.mtl) · [mars_yard_exact_closed.mtl](mars_yard_exact_closed.mtl) · [mars_yard_exact_collision.obj](mars_yard_exact_collision.obj) · [mars_yard_exact_visual.obj](mars_yard_exact_visual.obj) · [mars_yard_exact_visual_closed.obj](mars_yard_exact_visual_closed.obj)

## Integration limits

World filenames and internal SDF names can differ. An incorrect name breaks scoped camera bridges. Offline costs do not enter Nav2 automatically.

## Review step

Start with empty_with_sensors.sdf from the rover package. Then select the quoted Mars Yard file and confirm all camera streams before comparing maps.

[System architecture](../../../../ARCHITECTURE.md)
