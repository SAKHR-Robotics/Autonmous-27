# SAKHR rover · ROS 2 Jazzy

[Operator commands](scripts/README.md) · [Jetson commissioning](General_Docs/4-Hardware/README.md#jetson-migration) · [Hardware](Hardware/README.md) · [Docker setup](docker/README.md) · [Architecture](ARCHITECTURE.md)

## Run the rover

Keep the two checkouts together as shown below. Start one backend, then open the GUI separately on the laptop. The commands assume a terminal in `Autonmous_Ws` on each host.

| Mode | Backend | Laptop GUI in a second terminal |
|---|---|---|
| Laptop Gazebo | `./scripts/launch_rover.sh simulation` on laptop | `../../GUI/launch_gui.sh local-simulation` |
| Physical rover | `./scripts/launch_rover.sh physical` on Orin | `../../GUI/launch_gui.sh jetson` |
| Local USB | `./scripts/launch_rover.sh physical` on laptop | `../../GUI/launch_gui.sh local-physical` |

Without arguments each launcher offers a menu. The default is disarmed manual control. Gazebo uses one articulated rover on the [local Mars Yard](worlds/README.md). The GUI offline preview is for reference only. Manual control does not require SLAM. Under **Modules → System**, inspect each module or choose a processing preset. Disarm in Manual before stopping processing. Autonomous motion is available only in simulation with live navigation inputs.

## Jetson Orin Nano

Follow the [installation and telemetry steps](scripts/deployment/README.md) before physical operation. From the laptop, `./scripts/deploy.sh info` checks Docker and USB. `./scripts/deploy.sh install` transfers the committed workspace to `~/Desktop/SAKHR/Autonmous` and builds on the Orin. The GUI stays on the laptop. Only the drive board is enabled initially. Follow the [commissioning checklist](General_Docs/4-Hardware/README.md#jetson-migration).

Disarm and close the GUI before running `./scripts/launch_rover.sh stop` on the backend host. Closing the window alone leaves the backend running.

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

The EKF owns odom to base_link. RTAB-Map owns map to odom. The simulation supervisor arbitrates between manual and autonomous commands. Older illustrations in General_Docs may show previous topic names.

## 📁 Repository Directory Structure

*   **[Rover/my_robot_description](Rover/my_robot_description)** - CAD URDF model description, sensor mount configurations, and Gazebo simulation launch files.
*   **[SLAM](SLAM/doc/README.md) · [rover_slam package](SLAM/rover_slam)** - State estimation (EKF `robot_localization`), RTAB-Map SLAM, visual odometry helper, slip checking, and TF broadcasting.
*   **[Perception/marker_detection](Perception/marker_detection)** - ArUco marker detection, 6-DoF pose estimation, marker mapping and target tracking.
*   **[PathPlanning/erc_path_planner](PathPlanning/erc_path_planner)** - Nav2 stack configuration (Smac Hybrid A*, MPPI), behavior trees, and costmap bridging.
*   **[Control](Control)** - Motor control architectures, teleoperation scripts, and control documentation.
*   **[testing/benchmarking/pathplanning](testing/benchmarking/pathplanning)** - Global path planning benchmarking suite, synthetic map scenarios, and performance reporting.
*   **[worlds](worlds)** - Gazebo simulation worlds (`world1.world`, `marsyard.world`), custom rock and ArUco marker models, and costmap generation tools.
*   **[General_Docs](General_Docs)** - Hardware specifications, migration guides, and system architectural diagrams.
