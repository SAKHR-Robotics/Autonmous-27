# Camera fixtures / launch

Launch descriptions select nodes, topic remaps, clock and optional stages. Check the declared defaults before composing them.

The feeder projects known geometry and publishes synthetic images, depth, calibration, clouds and expected markers. RViz remaps sensor inputs into /testing/perception.

## Contents

[legacy_map_anchor.launch.py](legacy_map_anchor.launch.py) · [sensor_inputs.launch.py](sensor_inputs.launch.py) · [test_stack.launch.py](test_stack.launch.py)

## Integration limits

The default flat floor at zero differs from the current base-relative ground plane.

## Review step

Repeat with ground_z_offset:=-0.4282915 and compare expected versus detected obstacles.

[System architecture](../../../../../ARCHITECTURE.md)
