# Model and sensors / test

Regression cases exercise the package contracts independently of a complete mission. Read fixture inputs before interpreting results.

The active launch builds MarsRover1 in memory with a 0.128 m wheel radius and 0.71044 m track. The generic RGB-D camera supplies 640 x 480 images, calibration and a depth cloud. The bridge exposes /imu/data and /odom to the estimator.

## Contents

[test_imu_complete.sh](test_imu_complete.sh) · [test_imu_property.py](test_imu_property.py) · [test_sim_description.py](test_sim_description.py) · [verify_imu.py](verify_imu.py)

## Integration limits

The IMU inertia and collisions are approximations. Mesh file URIs require RViz to see the same installed paths. Joint feedback is not physical encoder data.

## Review step

Compare camera and wheel frames against base_link. Check base_footprint at -0.4282915 m and leave bridge_sim_tf off with EKF.

[System architecture](../../../ARCHITECTURE.md)
