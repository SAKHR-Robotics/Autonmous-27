# Estimator interfaces / rover_slam

The master uses /odom from Gazebo. For wheel inputs enable the converter and choose /wheel/odom_raw. Slip publishes /wheel/odom_filtered. The 30 Hz EKF owns odom to base_link and publishes /odometry/filtered. RTAB-Map owns map to odom, /map and /mapPath.

## Contents

[README.md](README.md) · [config](config) · [launch](launch) · [package.xml](package.xml) · [resource](resource) · [rover_slam](rover_slam) · [setup.cfg](setup.cfg) · [setup.py](setup.py) · [test](test)

## Integration limits

The standalone EKF expects /wheel/odom_raw. Using that default with Gazebo leaves it waiting. Static fallback frames can conflict with the robot description.

## Review step

Run local estimation in odom first. Enable global mapping once synchronized RGB, depth and CameraInfo arrive. Keep the same clock throughout.

[System architecture](../../ARCHITECTURE.md)
