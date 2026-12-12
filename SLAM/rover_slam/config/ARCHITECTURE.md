# Estimator interfaces / config

Parameter files control runtime behavior. Node names must match the YAML keys. Launch overrides take precedence.

The master uses /odom from Gazebo. For wheel inputs enable the converter and choose /wheel/odom_raw. Slip publishes /wheel/odom_filtered. The 30 Hz EKF owns odom to base_link and publishes /odometry/filtered. RTAB-Map owns map to odom, /map and /mapPath.

## Contents

[costmap_params.yaml](costmap_params.yaml) · [ekf.yaml](ekf.yaml) · [encoder.yaml](encoder.yaml) · [realsense_filters.yaml](realsense_filters.yaml) · [rtabmap.yaml](rtabmap.yaml) · [slam_local.rviz](slam_local.rviz) · [slam_visualization.rviz](slam_visualization.rviz) · [slip.yaml](slip.yaml)

## Integration limits

The standalone EKF expects /wheel/odom_raw. Using that default with Gazebo leaves it waiting. Static fallback frames can conflict with the robot description.

## Review step

Run local estimation in odom first. Enable global mapping once synchronized RGB, depth and CameraInfo arrive. Keep the same clock throughout.

[System architecture](../../../ARCHITECTURE.md)
