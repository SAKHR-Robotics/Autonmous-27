# Camera fixtures / perception_test_tools

The feeder projects known geometry and publishes synthetic images, depth, calibration, clouds and expected markers. RViz remaps sensor inputs into /testing/perception.

## Contents

[README.md](README.md) · [launch](launch) · [package.xml](package.xml) · [perception_test_tools](perception_test_tools) · [resource](resource) · [rviz](rviz) · [setup.cfg](setup.cfg) · [setup.py](setup.py) · [test](test)

## Integration limits

The default flat floor at zero differs from the current base-relative ground plane.

## Review step

Repeat with ground_z_offset:=-0.4282915 and compare expected versus detected obstacles.

[System architecture](../../../../ARCHITECTURE.md)
