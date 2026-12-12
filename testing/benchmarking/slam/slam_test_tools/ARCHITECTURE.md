# Estimator probe / slam_test_tools

The local fixture adapts mock side joints into four wheel signals. The probe commands stationary, straight and turning phases followed by sensor loss and recovery.

## Contents

[README.md](README.md) · [launch](launch) · [package.xml](package.xml) · [resource](resource) · [setup.cfg](setup.cfg) · [setup.py](setup.py) · [slam_test_tools](slam_test_tools) · [test](test)

## Integration limits

Eight interface checks passed while the largest matched position error reached 0.330 m.

## Review step

Investigate the turn phase with time-aligned truth, raw wheels and EKF output.

[System architecture](../../../../ARCHITECTURE.md)
