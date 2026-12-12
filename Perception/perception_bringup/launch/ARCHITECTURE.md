# Combined startup / launch

Launch descriptions select nodes, topic remaps, clock and optional stages. Check the declared defaults before composing them.

perception.launch.py passes one clock and the camera topics to both branches. Optional memory replaces the direct obstacle publisher. Risk, memory, global marker mapping and landmark adaptation are off by default.

## Contents

[perception.launch.py](perception.launch.py) · [rviz.launch.py](rviz.launch.py)

## Integration limits

Changing the perception input cloud does not rewrite Nav2 clearing_depth. A remapped camera must reach both consumers.

## Review step

Confirm one publisher on /perception/obstacles_only and verify the clearing cloud separately.

[System architecture](../../../ARCHITECTURE.md)
