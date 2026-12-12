# Combined startup / test

Regression cases exercise the package contracts independently of a complete mission. Read fixture inputs before interpreting results.

perception.launch.py passes one clock and the camera topics to both branches. Optional memory replaces the direct obstacle publisher. Risk, memory, global marker mapping and landmark adaptation are off by default.

## Contents

[test_launch_contract.py](test_launch_contract.py)

## Integration limits

Changing the perception input cloud does not rewrite Nav2 clearing_depth. A remapped camera must reach both consumers.

## Review step

Confirm one publisher on /perception/obstacles_only and verify the clearing cloud separately.

[System architecture](../../../ARCHITECTURE.md)
