# Model and sensors / worlds

This directory groups the worlds files used by model and sensors.

The active launch builds MarsRover1 in memory with a 0.128 m wheel radius and 0.71044 m track. The generic RGB-D camera supplies 640 x 480 images, calibration and a depth cloud. The bridge exposes /imu/data and /odom to the estimator.

## Contents

[empty_with_sensors.sdf](empty_with_sensors.sdf)

## Integration limits

The IMU inertia and collisions are approximations. Mesh file URIs require RViz to see the same installed paths. Joint feedback is not physical encoder data.

## Review step

Compare camera and wheel frames against base_link. Check base_footprint at -0.4282915 m and leave bridge_sim_tf off with EKF.

[System architecture](../../../ARCHITECTURE.md)
