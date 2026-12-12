# Estimator interfaces / launch

Launch descriptions select nodes, topic remaps, clock and optional stages. Check the declared defaults before composing them.

The master uses /odom from Gazebo. For wheel inputs enable the converter and choose /wheel/odom_raw. Slip publishes /wheel/odom_filtered. The 30 Hz EKF owns odom to base_link and publishes /odometry/filtered. RTAB-Map owns map to odom, /map and /mapPath.

## Contents

[costmap.launch.py](costmap.launch.py) · [ekf.launch.py](ekf.launch.py) · [ekf_validator.launch.py](ekf_validator.launch.py) · [encoder.launch.py](encoder.launch.py) · [rtabmap.launch.py](rtabmap.launch.py) · [rviz.launch.py](rviz.launch.py) · [slam_bringup.launch.py](slam_bringup.launch.py) · [slip.launch.py](slip.launch.py) · [static_transforms.launch.py](static_transforms.launch.py) · [vision_helper.launch.py](vision_helper.launch.py)

## Integration limits

The standalone EKF expects /wheel/odom_raw. Using that default with Gazebo leaves it waiting. Static fallback frames can conflict with the robot description.

## Review step

Run local estimation in odom first. Enable global mapping once synchronized RGB, depth and CameraInfo arrive. Keep the same clock throughout.

[System architecture](../../../ARCHITECTURE.md)
