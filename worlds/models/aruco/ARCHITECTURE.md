# Simulation environments / aruco

This directory groups the aruco files used by simulation environments.

Gazebo resolves the selected world, terrain, marker boards and rocks. Camera rays and contact physics create sensor observations. The height and traversal grids are offline products. RTAB-Map builds the live /map independently.

## Contents

[aruco_1](aruco_1) · [aruco_10](aruco_10) · [aruco_11](aruco_11) · [aruco_12](aruco_12) · [aruco_13](aruco_13) · [aruco_14](aruco_14) · [aruco_15](aruco_15) · [aruco_2](aruco_2) · [aruco_3](aruco_3) · [aruco_4](aruco_4) · [aruco_5](aruco_5) · [aruco_6](aruco_6) · [aruco_7](aruco_7) · [aruco_8](aruco_8) · [aruco_9](aruco_9)

## Integration limits

World filenames and internal SDF names can differ. An incorrect name breaks scoped camera bridges. Offline costs do not enter Nav2 automatically.

## Review step

Start with empty_with_sensors.sdf from the rover package. Then select the quoted Mars Yard file and confirm all camera streams before comparing maps.

[System architecture](../../../ARCHITECTURE.md)
