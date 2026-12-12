# Estimator probe / launch

Launch descriptions select nodes, topic remaps, clock and optional stages. Check the declared defaults before composing them.

The local fixture adapts mock side joints into four wheel signals. The probe commands stationary, straight and turning phases followed by sensor loss and recovery.

## Contents

[ekf_validation.launch.py](ekf_validation.launch.py) · [local_mocked.launch.py](local_mocked.launch.py) · [test_slam_standalone.launch.py](test_slam_standalone.launch.py)

## Integration limits

Eight interface checks passed while the largest matched position error reached 0.330 m.

## Review step

Investigate the turn phase with time-aligned truth, raw wheels and EKF output.

[System architecture](../../../../../ARCHITECTURE.md)
