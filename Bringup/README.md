# Shared ROS bringup

[autonomy.launch.py](launch/autonomy.launch.py) configures the same SLAM, terrain and Nav2 launch files for two environments. Edit algorithms in their existing packages. Edit input routing, clock selection and output isolation here.

| Environment | Clock and domain | Odometry | Navigation |
|---|---|---|---|
| Supervised Gazebo | Simulation, 175 | Gazebo `/odom` | `/cmd_vel_auto` to simulation supervisor |
| USB monitor | Wall time, 0 | STM feedback through [wheel calibration](../Hardware/boards/hv_d/encoder_config.yaml) | Inactive Nav2 with isolated `/competition/velocity_preview` |

Use [simulation](../scripts/simulation/README.md) or [bench monitor](../scripts/bench/README.md) to build the appropriate overlay. [competition.launch.py](launch/competition.launch.py) selects the physical environment. In a sourced development shell, `ROS_DOMAIN_ID=0 ros2 launch ./Bringup/launch/competition.launch.py` runs monitoring alone. Supply live IMU, RGB-D, camera calibration, cloud and transforms. Avoid duplicating a managed session.

Jetson telemetry and manual bringup use [rover.sh](../scripts/jetson/README.md). Neither starts a physical autonomy supervisor. Physical mission execution still needs commissioned sensors and control arbitration.
