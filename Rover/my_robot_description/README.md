# Robot Description & Simulation (`my_robot_description`)

ROS 2 Jazzy / Gazebo Harmonic description and simulation package for the ERCMRV01 CAD V2 rover.

---

## 📌 Overview

This package defines the robot kinematics, URDF/Xacro models, sensor transforms, and Gazebo world spawning orchestration:

- **Robot Model**: the SolidWorks-exported ERCMRV01 V2 model, with four wheels, steering assemblies, RealSense D435i camera, and BNO055 IMU.
- **Simulation Bridge**: ROS-GZ parameter bridge routing `/cmd_vel`, `/odom`, `/camera/*`, and `/imu/data`.
- **TF Ownership**: Configured with `bridge_sim_tf:=false` in production so the EKF (`robot_localization`) holds sole transform authority over `odom ➔ base_link`.

The simulation description adds a `base_link` adapter that rotates CAD forward
(`-Y`) into ROS forward (`+X`), and a `base_footprint` about 0.446 m below the
CAD root. CAD sensor mounts remain attached to the chassis. Gazebo odometry uses
`base_link` as its child frame, and the IMU reports `imu_link`. In the current
skid-steer simulation, steering pivots are held at neutral while the four tire
joints are driven; the CAD source URDF retains the bounded steering joints.
Only one bridge publishes `/imu/data`. Leave
`publish_map_tf`, `publish_camera_tf` and `bridge_sim_tf` false with real SLAM.
The selected validation world is `final_world_R&A.world`; quote its launch
argument, for example `'world:=final_world_R&A.world'`.
See [SLAM validation evidence](../../SLAM/VALIDATION.md) for remaining gates.

---

## 🧪 Standalone Testing Guide (World + Rover + Teleop)

Test rover spawning, physics simulation, sensor data streams, and manual driving in isolation:

### Method A: Interactive Launcher (Recommended)
```bash
bash scripts/launch_sim.sh
# Select Option 1 for SLAM-compatible mode (bridge_sim_tf:=false)
# Select Option 2 for Standalone Teleop mode (bridge_sim_tf:=true, publish_map_tf:=true)
```

---

### Method B: Manual Step-by-Step Terminal Playbook

#### Step 1: Launch Mars Yard World & Spawn Rover
Open Terminal 1:
```bash
source install/setup.bash

# Standalone Teleop without SLAM:
ros2 launch my_robot_description gazebo.launch.py publish_map_tf:=true bridge_sim_tf:=true

# Or with custom world (e.g., empty world with sensors):
ros2 launch my_robot_description gazebo.launch.py world:=empty_with_sensors.sdf publish_map_tf:=true bridge_sim_tf:=true
```

#### Step 2: Launch Teleoperation GUI
Open Terminal 2:
```bash
source install/setup.bash
ros2 run my_robot_description teleop_gui.py
```
*(Provides interactive forward/reverse, turning sliders, and emergency stop buttons).*

#### Step 3: Sensor Verification
Open Terminal 3 to verify live sensor outputs as you drive:

```bash
# 1. Verify IMU publishes at 100 Hz
ros2 topic hz /imu/data

# 2. Verify RealSense RGB image stream
ros2 topic hz /camera/color/image_raw

# 3. Verify RealSense 3D point cloud stream
ros2 topic hz /camera/depth/color/points

# 4. Verify cmd_vel responsiveness
ros2 topic echo /cmd_vel
```

#### Step 4: Model Inspection in RViz2
To visualize kinematics and URDF frames without Gazebo physics:
```bash
ros2 launch my_robot_description display.launch.py
```

---

## ⚙️ Topic Contract

| Topic Name | Type | Direction | Purpose |
| :--- | :--- | :--- | :--- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Input | Motor velocity requests (linear $x$, angular $z$) |
| `/camera/color/image_raw` | `sensor_msgs/msg/Image` | Output | 640x480 RGB camera stream |
| `/camera/depth/color/points` | `sensor_msgs/msg/PointCloud2` | Output | RealSense 3D depth point cloud |
| `/imu/data` | `sensor_msgs/msg/Imu` | Output | 100 Hz linear acceleration & angular velocity |
| `/odom` | `nav_msgs/msg/Odometry` | Output | Wheel-integrated odometry, not independent Gazebo entity truth |
| `/tf` | `tf2_msgs/msg/TFMessage` | Output | Robot joint and body link transforms |

---

## 📐 Kinematic & Physical Specifications

- **Wheel Track**: $0.71044\text{ m}$ between left/right tire centers (from exported joint origins and mesh centers).
- **Wheelbase**: approximately $0.829\text{ m}$ between front/rear tire centers.
- **Wheel Size**: approximately $0.256\text{ m}$ diameter and $0.122\text{ m}$ width; simulation radius is $0.128\text{ m}$.
- **Drive Configuration**: 4-wheel skid-steer (differential drive plugin).
- **Camera and IMU Mounts**: CAD-exported fixed mount poses; verify their optical orientation against the physical assembly before using sensor data for navigation.
