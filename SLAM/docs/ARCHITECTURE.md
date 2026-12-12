# Localization and mapping / docs

Design references explain earlier choices. Compare examples to the current implementation before reproducing a result.

The slip filter changes wheel uncertainty using IMU evidence. A planar extended Kalman filter (EKF) fuses velocity and inertial observations in odom. RTAB-Map combines filtered odometry, RGB, depth and calibration for graph updates and global mapping.

## Contents

[SlamAIWorkingGuide.html](SlamAIWorkingGuide.html) · [SlamAiGuide.md](SlamAiGuide.md) · [SlamProp&Sol.md](SlamProp%26Sol.md) · [SlamTasks.md](SlamTasks.md) · [saif SLAM.html](saif%20SLAM.html) · [slam_nodes_and_topics.html](slam_nodes_and_topics.html) · [slam_nodes_and_topics.md](slam_nodes_and_topics.md)

## Integration limits

A locally smooth pose can still drift. Global corrections move map relative to odom. Planar estimation cannot describe all pitch and roll effects on slopes.

## Review step

Compare stationary and turning trajectories to independent truth. Inspect raw, slip-adjusted and fused velocity before attributing drift to loop closure.

[System architecture](../../ARCHITECTURE.md)
