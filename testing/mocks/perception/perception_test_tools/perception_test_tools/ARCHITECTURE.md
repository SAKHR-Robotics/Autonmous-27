# Camera fixtures / perception_test_tools

This directory groups the perception test tools files used by camera fixtures.

The feeder projects known geometry and publishes synthetic images, depth, calibration, clouds and expected markers. RViz remaps sensor inputs into /testing/perception.

## Contents

[__init__.py](__init__.py) · [scene.py](scene.py) · [sensor_inputs.py](sensor_inputs.py) · [terrain_scene.py](terrain_scene.py)

## Integration limits

The default flat floor at zero differs from the current base-relative ground plane.

## Review step

Repeat with ground_z_offset:=-0.4282915 and compare expected versus detected obstacles.

[System architecture](../../../../../ARCHITECTURE.md)
