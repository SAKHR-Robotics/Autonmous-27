# Estimator interfaces / test

Regression cases exercise the package contracts independently of a complete mission. Read fixture inputs before interpreting results.

The master uses /odom from Gazebo. For wheel inputs enable the converter and choose /wheel/odom_raw. Slip publishes /wheel/odom_filtered. The 30 Hz EKF owns odom to base_link and publishes /odometry/filtered. RTAB-Map owns map to odom, /map and /mapPath.

## Contents

[test_camera_optical_frame.py](test_camera_optical_frame.py) · [test_covariance_contract.py](test_covariance_contract.py) · [test_encoder_ticks_to_odom.py](test_encoder_ticks_to_odom.py) · [test_live_clock_recovery.py](test_live_clock_recovery.py) · [test_rover_tf_contract.py](test_rover_tf_contract.py) · [test_slip_checker.py](test_slip_checker.py) · [test_static_transforms.py](test_static_transforms.py)

## Integration limits

The standalone EKF expects /wheel/odom_raw. Using that default with Gazebo leaves it waiting. Static fallback frames can conflict with the robot description.

## Review step

Run local estimation in odom first. Enable global mapping once synchronized RGB, depth and CameraInfo arrive. Keep the same clock throughout.

[System architecture](../../../ARCHITECTURE.md)
