# Model and sensors / launch

Launch descriptions select nodes, topic remaps, clock and optional stages. Check the declared defaults before composing them.

The active launch builds MarsRover1 in memory with a 0.128 m wheel radius and 0.71044 m track. The generic RGB-D camera supplies 640 x 480 images, calibration and a depth cloud. The bridge exposes /imu/data and /odom to the estimator.

## Contents

[display.launch.py](display.launch.py) · [gazebo.launch.py](gazebo.launch.py) · [gazebo_with_teleop.launch.py](gazebo_with_teleop.launch.py) · [mars_rover1_description.py](mars_rover1_description.py) · [rviz_only.launch.py](rviz_only.launch.py) · [spawn_rover.launch.py](spawn_rover.launch.py)

## Integration limits

The IMU inertia and collisions are approximations. Mesh file URIs require RViz to see the same installed paths. Joint feedback is not physical encoder data.

## Review step

Compare camera and wheel frames against base_link. Check base_footprint at -0.4282915 m and leave bridge_sim_tf off with EKF.

[System architecture](../../../ARCHITECTURE.md)
