# MarsRover1

MarsRover1 is the only rover model in this package. The ROS package name remains
`my_robot_description` so existing launch entry points keep working. The Gazebo
entity and URDF robot name are `MarsRover1`.

## Optional articulated rover

From Autonmous_Ws on the laptop, run `./scripts/launch_rover.sh simulation --rocker`. In the GUI, connect ROS 2, choose ROS Teleop and arm the simulated rover. Drive a curve to see coordinated front and rear steering. The empty sensor world is the default for this profile. Use `--world FILE` for another installed world.

This uses the [Khallaaf_Test model at a7bf04e](https://github.com/SAKHR-Robotics/Autonmous-27/tree/a7bf04eed4a72056b55dbe90c946aa099552f18e/Rover/my_robot_description). Its CAD URDF is identical to ours. The runtime builder selects separate chassis and arm meshes, two passive side pivots and four steerable wheels. There are no additional bogie joints. The original rigid mesh and launch defaults are retained.

In a sourced Jazzy overlay, the direct Gazebo arguments are `rocker_suspension:=true steering_mode:=coordinated`. Inspect `/joint_states_gz` for left_rocker_joint, right_rocker_joint and each corner's steering and wheel joints. The separate low-level `steering_mode:=per_wheel` exposes individual joint topics without the coordinated controller. Use the coordinated profile for guarded GUI driving.

## Model and simulation inventory

The SolidWorks CAD export has 11 links, 10 joints, and a total declared mass of
40.073 kg. It contains camera and IMU mounting geometry; Gazebo sensors and drive
systems are added by `launch/mars_rover1_description.py`.

| Component | CAD definition | Current simulation |
| --- | --- | --- |
| Front camera | One fixed `Camera` link | One generic RGB-D sensor: 640 × 480, configured 30 Hz, 1.5008 rad horizontal field of view, 0.1–10 m clipping range; RGB, depth, camera info, point cloud |
| IMU | One fixed `IMU` link | One IMU sensor configured at 100 Hz; `/imu/data` |
| Drive | Four continuous tire joints | Four wheels driven together through Gazebo DiffDrive using `/cmd_vel`; radius 0.128 m, track 0.71044 m |
| Steering | Four revolute joints, limits ±1.57 rad | Standalone teleop uses coordinated steering. Direct simulation defaults to locked. Independent mode checks steering at rest. |
| Wheel feedback | Four tire joints | Joint-state feedback on `/joint_states_gz`; no raw encoder tick publisher |
| Odometry | No CAD sensor | DiffDrive `/odom`, configured at 50 Hz; model-derived feedback |

The camera is **not yet a ZED2i stereo simulation**: no separate left/right
camera pair, stereo baseline, ZED topic interface, or ZED driver is defined.
The files do not establish a specific IMU hardware make/model. No LiDAR, GPS,
magnetometer sensor, arm, drill, or hardware motor driver is defined here.
Configured sensor rates have not been measured during this cleanup.

## Files

- `urdf/MarsRover1.urdf`: CAD mechanics; names/mesh URIs updated for this package.
- `urdf/MarsRover1.csv`: retained SolidWorks export metadata.
- `meshes/`: CAD component meshes; `meshes/sim/` contains lighter Gazebo visuals.
- `launch/mars_rover1_description.py`: adds sensors, ROS frames, simplified
  collisions, and differential drive without changing the CAD joint settings.
- `launch/gazebo.launch.py`: starts a world, spawns MarsRover1, publishes its
  transforms, and bridges sensor/control topics.

The generated description corrects the zero CAD IMU inertia using an
approximation, rotates CAD forward (-Y) to ROS forward (+X), levels the four
wheel assemblies, selects the steering mode, and uses simplified chassis/wheel
collisions. Camera/IMU mounting orientation,
contact stability, motion, and sensor output still require live validation.
The original chassis STL is an optional local CAD asset; the tracked
`meshes/sim/Rover.STL` supplies the simulation chassis visual.

## Build and launch

Run in the project's **ROS 2 Jazzy / Gazebo Harmonic environment**, from the
`Autonmous-27` directory. A host with only Humble is not the intended environment.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths Autonmous_Ws/Rover/my_robot_description Autonmous_Ws/worlds --packages-select my_robot_description worlds
source install/setup.bash
ros2 launch my_robot_description gazebo.launch.py world:=empty_with_sensors.sdf bridge_sim_tf:=true
```

For the existing terrain world containing rocks and ArUco markers:

```bash
ros2 launch my_robot_description gazebo.launch.py 'world:=final_world_R&A.world' bridge_sim_tf:=true
```

For an already running empty world, spawn the rover without starting another
Gazebo instance:

```bash
ros2 launch my_robot_description spawn_rover.launch.py world:=empty bridge_sim_tf:=true
```

Leave `bridge_sim_tf:=false` when an EKF owns `odom -> base_link`.
Rebuild after this cleanup; previously installed copies can retain obsolete
model files and package entries. The separate legacy model package and primitive
Xacro rover were removed from source. World consolidation and making the external
GUI the default are the next stages.

The existing external GUI entry point is
`bash Autonmous_Ws/Control/scripts/run_gui_docker.sh` from `Autonmous-27`;
its container build now obtains the model from this single package.

## MarsRover1 camera frames

Both rover launches keep `/camera/depth/color/points` on the main bridge in
`MarsRover1/camera_link/camera` (X forward, Y left, Z up). A second
`parameter_bridge` named `mars_rover1_optical_bridge` sets the header of
`/camera/image_raw`, `/camera/depth/image_raw` and `/camera/camera_info` to
`camera_color_optical_frame` (X right, Y down, Z forward). These streams
share one registered RGB-D projection. The override applies only to the
three image-related streams. It requires [ros_gz_bridge 1.0.20 or later](https://github.com/gazebosim/ros_gz/blob/jazzy/ros_gz_bridge/CHANGELOG.rst).
Robot state publisher supplies the existing fixed transforms. Leave extra
camera TF publishers disabled. Check [the live sensor procedure](../../Perception/RUNBOOK.md#52-start-the-world-and-rover-validate-sensors-first)
after rebuilding this package.

## Empty-world baseline — 10 December 2026

Built `my_robot_description` and `worlds` successfully inside the running
`autonomous27:gui` container (ROS 2 Jazzy, Gazebo Sim 8.15.0). Used a separate
`/tmp/marsrover1_validation` build, ROS domain 175, and Gazebo partition
`marsrover1_validation`; the operator GUI session was left running.

A headless empty-world run spawned MarsRover1 and delivered all four drive joint
positions/velocities, odometry, IMU, RGB, depth, camera calibration, and point
cloud messages. Removed the duplicate IMU system registration from this world;
the rover description supplies that system. Over approximately 12 seconds of
simulation time after the fix, the observer measured IMU 99.9 Hz, odometry
50.0 Hz, RGB 30.1 Hz, depth 30.2 Hz, and point cloud 30.1 Hz, with no repeated
consecutive timestamps on those streams. RGB was `rgb8`; depth was `32FC1`,
both 640 × 480. Wheel joint velocities and odometry speed were near zero at rest.

The world pose was unchanged between the observer's two samples, but the body
settled at z = 0.43704 m and approximately 1.2 degrees pitch. Applying that pose
to the generated cylinder collisions indicates Tire1/Tire3 at the ground plane
and Tire2/Tire4 approximately 17.4 mm above it. This is a geometry-based contact
estimate, not a contact-sensor measurement. All-four-wheel ground contact is
therefore not accepted yet. The CAD wheel mounting heights differ; a decision
on correcting the simulation geometry versus revising the CAD is needed before
motion/steering validation. No motor commands were sent during this baseline.

Gazebo reported Mesa/EGL initialization warnings but still produced the image
streams. GPU acceleration and visible GUI rendering were not validated in this
run. On timeout shutdown, `joint_state_publisher` emitted an rclpy message-take
exception; clean shutdown remains to be checked separately. All validation
processes exited, and the existing operator GUI/guard remained running.
Steering remains locked, and ZED2i output compatibility remains pending.

Use `bash scripts/launch_world_and_rover.sh --mode validate` inside Docker after rebuilding
and sourcing the overlay. See `../../docker/README.md` for the full entry/build
sequence; add `--headless` to omit the Gazebo window.

## Wheel contact and independent steering — 12 December 2026

The generated model now levels the steering/wheel assemblies at their average
CAD axle height, -0.3002915 m. The 0.128 m cylinder radius puts the ground frame
at -0.4282915 m. The source URDF, export metadata, and mesh files are unchanged.
This is a simulation geometry correction, not a mechanical revision or suspension.

The corrected locked model settled at z = 0.428290618 m with essentially zero
roll/pitch and unchanged position between samples about five simulated seconds
apart. All four calculated collision bottoms lie approximately 0.9 micrometres
below the plane (solver contact penetration). This is a collision-geometry check
using the measured world pose, not a contact-sensor force measurement.

### Step 1: check the level model

Inside the normal development container:

```bash
cd /workspace
bldpkg my_robot_description worlds
sros
bash scripts/launch_world_and_rover.sh --mode validate
```

Close this session with Ctrl+C before starting the next mode.

### Step 2: check one steering motor at a time

```bash
bash scripts/launch_world_and_rover.sh --mode validate --steering independent
```

Equivalent direct launch (also supported by `spawn_rover.launch.py`):

```bash
ros2 launch my_robot_description gazebo.launch.py world:=empty_with_sensors.sdf steering_mode:=independent
```

This mode enables four bounded revolute joints and Gazebo PID position
controllers. It removes DiffDrive and its propulsion/odometry bridges: wheels
may roll passively, but no `/cmd_vel` propulsion is supported in this stage.
Skid steering remains the default in normal launches. The Control Station is
not opened, and its steering controls have not been connected to this mode.

In a second terminal inside the same container, run `sros`, then command one
motor in radians (positive is a left turn around +Z):

```bash
ros2 topic pub --once /mars_rover1/left_front_steering_joint/command std_msgs/msg/Float64 '{data: 0.25}'
ros2 topic echo /joint_states_gz --once
```

Return that motor to zero:

```bash
ros2 topic pub --once /mars_rover1/left_front_steering_joint/command std_msgs/msg/Float64 '{data: 0.0}'
```

Substitute `right_front_steering_joint`, `left_rear_steering_joint`, or
`right_rear_steering_joint` in the topic for the other motors. All four measured
angles appear by joint name on `/joint_states_gz` and are forwarded to
`/joint_states`/TF. Target angles are not substituted for feedback.

Use angles within ±1.57 rad (about ±90 degrees). A target stays active until
replaced or the simulation stops. The controller gains are simulation tuning;
the original CAD steering limits remain 30 Nm effort and 5 rad/s velocity.
Physical Hall encoder conversion, steering zero calibration/homing, coordinated
wheel speeds, steering-aware odometry, and GUI steering are later integration
steps. There is no rocker/bogie change.

For RViz in independent mode, use fixed frame `base_link`; no odom-to-body
transform is generated by this steering-only configuration.

Validation of this change: both ROS packages built in a disposable Jazzy/Harmonic
container; the three simulation-description checks and two existing TF/launch
checks passed (5 total). Live steering commands tested each joint separately at
+0.25 rad, -0.25 rad, and zero, with 2.5 simulated seconds per target. All 12
readings were within 0.03 rad; the largest observed error was 0.018824 rad
(about 1.08 degrees). These checks cover small stationary movements, not full
travel, loaded driving, or hardware motor qualification. Source CAD bytes were
compared with Git and were identical. No Control Station was started.


## Coordinated driving in Docker

From /workspace inside the development container, build and start standalone teleop.

```bash
bldpkg my_robot_description worlds
sros
bash scripts/launch_world_and_rover.sh --mode test
```

Connect ROS 2, select ROS 2 Teleop and arm. Hold W/S with A/D to steer,
or Q/E for a pivot. Release to stop and recenter. The drive view shows
measured joint angles in degrees, positive left. Motor Test remains a preview.

The guard forwards /cmd_vel_manual to /cmd_vel. The coordinated controller
uses the CAD steering pivot locations and wheel radius. It waits for all
four pivots within 0.075 rad before driving and zeros drive targets after
0.3 seconds without a body command or 0.25 seconds without steering feedback.
Gazebo provides pose-based /odom in this mode. Independent steering stays
available for stationary checks. Navigation still uses locked steering.
