# Estimator interfaces / rover_slam

This directory groups the rover slam files used by estimator interfaces.

The master uses /odom from Gazebo. For wheel inputs enable the converter and choose /wheel/odom_raw. Slip publishes /wheel/odom_filtered. The 30 Hz EKF owns odom to base_link and publishes /odometry/filtered. RTAB-Map owns map to odom, /map and /mapPath.

## Contents

[__init__.py](__init__.py) · [encoder_ticks_to_odom.py](encoder_ticks_to_odom.py) · [heuristic_slip_checker.py](heuristic_slip_checker.py) · [wheel_odometry.py](wheel_odometry.py)

## Integration limits

The standalone EKF expects /wheel/odom_raw. Using that default with Gazebo leaves it waiting. Static fallback frames can conflict with the robot description.

## Review step

Run local estimation in odom first. Enable global mapping once synchronized RGB, depth and CameraInfo arrive. Keep the same clock throughout.

[System architecture](../../../ARCHITECTURE.md)
