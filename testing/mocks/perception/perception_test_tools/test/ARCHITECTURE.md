# Camera fixtures / test

Regression cases exercise the package contracts independently of a complete mission. Read fixture inputs before interpreting results.

The feeder projects known geometry and publishes synthetic images, depth, calibration, clouds and expected markers. RViz remaps sensor inputs into /testing/perception.

## Contents

[test_bridge_integration.py](test_bridge_integration.py) · [test_live_stack.py](test_live_stack.py) · [test_scene.py](test_scene.py)

## Integration limits

The default flat floor at zero differs from the current base-relative ground plane.

## Review step

Repeat with ground_z_offset:=-0.4282915 and compare expected versus detected obstacles.

[System architecture](../../../../../ARCHITECTURE.md)
