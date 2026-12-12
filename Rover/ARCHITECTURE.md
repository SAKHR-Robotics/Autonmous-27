# Rover simulation / Rover

MarsRover1 starts from a SolidWorks URDF. The runtime builder levels wheel contacts, simplifies collision geometry and adds sensors. Gazebo publishes joint feedback, RGB-D, IMU and odometry through ros_gz_bridge. Robot state publisher supplies the sensor mounts.

## Contents

[README.md](README.md) · [my_robot_description](my_robot_description)

## Integration limits

The locked drive accepts Twist. Independent steering only tests joint angles. Coordinated steering is available in manual simulation. A skid-steer trajectory cannot validate that controller.

## Review step

Inspect /joint_states_gz, /odom and /camera/image_raw together. Confirm that the model appears even when RViz opens after spawn.

[System architecture](../ARCHITECTURE.md)
