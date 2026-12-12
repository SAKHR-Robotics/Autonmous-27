# Localization and mapping / SLAM

The slip filter changes wheel uncertainty using IMU evidence. A planar extended Kalman filter (EKF) fuses velocity and inertial observations in odom. RTAB-Map combines filtered odometry, RGB, depth and calibration for graph updates and global mapping.

## Contents

[README.md](README.md) · [SLAMImprovments.md](SLAMImprovments.md) · [VALIDATION.md](VALIDATION.md) · [docs](docs) · [info.md](info.md) · [rover_slam](rover_slam)

## Integration limits

A locally smooth pose can still drift. Global corrections move map relative to odom. Planar estimation cannot describe all pitch and roll effects on slopes.

## Review step

Compare stationary and turning trajectories to independent truth. Inspect raw, slip-adjusted and fused velocity before attributing drift to loop closure.

[System architecture](../ARCHITECTURE.md)
