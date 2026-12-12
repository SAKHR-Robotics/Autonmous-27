# Combined startup / perception_bringup

perception.launch.py passes one clock and the camera topics to both branches. Optional memory replaces the direct obstacle publisher. Risk, memory, global marker mapping and landmark adaptation are off by default.

## Contents

[CMakeLists.txt](CMakeLists.txt) · [README.md](README.md) · [launch](launch) · [package.xml](package.xml) · [rviz](rviz) · [test](test)

## Integration limits

Changing the perception input cloud does not rewrite Nav2 clearing_depth. A remapped camera must reach both consumers.

## Review step

Confirm one publisher on /perception/obstacles_only and verify the clearing cloud separately.

[System architecture](../../ARCHITECTURE.md)
