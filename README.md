# SAKHR rover · ROS 2 Jazzy

[Operator commands](scripts/README.md) · [Jetson commissioning](General_Docs/4-Hardware/README.md#jetson-migration) · [Hardware](Hardware/README.md) · [Docker setup](docker/README.md) · [Architecture](ARCHITECTURE.md)

Run `./scripts/launch_rover.sh` from the laptop in Autonmous_Ws to choose a session. Keep the GUI checkout beside Autonmous-27. The ROS workspace contains one copy of the autonomy packages for both environments.

| Goal | Laptop command | Where ROS runs |
|---|---|---|
| Articulated rover | `./scripts/launch_rover.sh simulation --rocker` | Laptop with coordinated steering |
| Drive or run missions in Gazebo | `./scripts/launch_rover.sh simulation` | Laptop with Jetson off |
| Connect directly by USB | `./scripts/launch_rover.sh bench manual` | Laptop with STM 1 |
| Preview physical navigation | `./scripts/launch_rover.sh bench monitor` | Laptop with live sensors. Motion stays manual |
| View Jetson telemetry | `./scripts/launch_rover.sh diagnostics` | Jetson with telemetry already running |
| Connect to active Jetson | `./scripts/launch_rover.sh jetson` | Jetson with telemetry or manual already running |
| Exercise a ROS module | `./scripts/launch_rover.sh test slam` | Laptop [validation profiles](scripts/testing/README.md) |

## Jetson Orin Nano

Run `./scripts/deployment/deploy.sh check` locally before connecting the Jetson. Run `./scripts/deployment/deploy.sh info` from the laptop first. [Installation](scripts/deployment/README.md) transfers the committed ROS snapshot to the Orin under `~/Desktop/SAKHR/Autonmous`. The GUI remains on the laptop. The current headless target runs the gateway, selected micro-ROS agents and optional manual drive bridge. Only STM 1 is enabled initially. Read the [bench checklist](General_Docs/4-Hardware/README.md#jetson-migration) before motion. Hardware commissioning, camera integration and physical autonomous motion remain pending.

## Where to edit

```text
SHAKHR/
├── GUI/                          Laptop control station, separate checkout
└── Autonmous-27/Autonmous_Ws/
    ├── Bringup/launch/           Shared simulation and physical monitor pipelines
    ├── Communication/            Jetson SSH gateway
    ├── Hardware/
    │   ├── boards/               hv_d, steering, imu
    │   ├── micro_ros/            Board inventory and per-device agent generation
    │   ├── diagnostics/          Feedback validation and status
    │   ├── launch/               Read-only ROS observer
    │   └── cameras/zed/          Camera integration notes
    ├── Control/                  Teleop and simulation guard
    ├── Supervisor/               Physical observer and simulation authority
    ├── SLAM/ Perception/ PathPlanning/
    ├── Rover/ worlds/            Simulated platform and environments
    ├── testing/                  Fixtures, benchmarks and validation launches
    ├── scripts/                  bench, common, deployment, jetson, simulation, testing
    ├── docker/                   Shared Jazzy base and role-specific runtimes
    └── General_Docs/             Reports and commissioning
```

[Bringup](Bringup/README.md) selects sensor inputs, clocks and navigation outputs. [Communication](Communication/README.md) connects the remote GUI. [Supervisor](Supervisor/doc/README.md) describes the current and proposed control paths. See [FastDeploy](Control/docs/FastDeploy.md) for laptop USB operation and the [master report](General_Docs/Autonomous_Architecture.pdf) for background.

## Data flow

```text
Gazebo /odom + /imu/data -> slip filter -> EKF -> /odometry/filtered
RGB-D + calibration + filtered pose -> RTAB-Map -> /map
depth cloud -> terrain -> /perception/obstacles_only -> /bridge/pointcloud
RGB + calibration -> marker poses -> targets and optional landmarks
map + marked obstacles + measured clearing rays -> Nav2 -> drive commands
```

The EKF owns odom to base_link. RTAB-Map owns map to odom. Keep manual control and autonomous commands in separate sessions. The default simulation uses locked steering. Older illustrations in General_Docs may show previous topic names.

## 📁 Repository Directory Structure

*   **[Rover/my_robot_description](Rover/my_robot_description)** - CAD URDF model description, sensor mount configurations, and Gazebo simulation launch files.
*   **[SLAM](SLAM/doc/README.md) · [rover_slam package](SLAM/rover_slam)** - State estimation (EKF `robot_localization`), RTAB-Map SLAM, visual odometry helper, slip checking, and TF broadcasting.
*   **[Perception/marker_detection](Perception/marker_detection)** - ArUco marker detection, 6-DoF pose estimation, marker mapping and target tracking.
*   **[PathPlanning/erc_path_planner](PathPlanning/erc_path_planner)** - Nav2 stack configuration (Smac Hybrid A*, MPPI), behavior trees, and costmap bridging.
*   **[Control](Control)** - Motor control architectures, teleoperation scripts, and control documentation.
*   **[testing/benchmarking/pathplanning](testing/benchmarking/pathplanning)** - Global path planning benchmarking suite, synthetic map scenarios, and performance reporting.
*   **[worlds](worlds)** - Gazebo simulation worlds (`world1.world`, `marsyard.world`), custom rock and ArUco marker models, and costmap generation tools.
*   **[General_Docs](General_Docs)** - Hardware specifications, migration guides, and system architectural diagrams.
