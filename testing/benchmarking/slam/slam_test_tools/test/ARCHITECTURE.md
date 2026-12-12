# Estimator probe / test

Regression cases exercise the package contracts independently of a complete mission. Read fixture inputs before interpreting results.

The local fixture adapts mock side joints into four wheel signals. The probe commands stationary, straight and turning phases followed by sensor loss and recovery.

## Contents

[test_ros_contracts.py](test_ros_contracts.py) · [test_slip_uncertainty.py](test_slip_uncertainty.py) · [test_wheel_odometry.py](test_wheel_odometry.py)

## Integration limits

Eight interface checks passed while the largest matched position error reached 0.330 m.

## Review step

Investigate the turn phase with time-aligned truth, raw wheels and EKF output.

[System architecture](../../../../../ARCHITECTURE.md)
