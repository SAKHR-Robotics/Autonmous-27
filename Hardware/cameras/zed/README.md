# ZED camera integration

Reserve this directory for Jetson camera configuration and launch files. The camera will connect to the Jetson through its own driver. It has no STM entry or micro-ROS agent.

Before enabling physical perception, match RGB, depth, camera info, point cloud, timestamps and optical transforms to the [shared launch](../../../Bringup/README.md). The current Jetson image has no ZED driver or live video service. Gazebo continues to supply simulated camera inputs.
