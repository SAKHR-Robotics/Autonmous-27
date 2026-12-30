# Autonomous rover simulation

[Master report](General_Docs/Autonomous_Architecture.pdf) · [Module review](ARCHITECTURE.md) · [Test sessions](testing/validation_bringup/README.md)

[Launchers](scripts/README.md) · [Supervisor proposal](Supervisor/doc/README.md) · [First manual deployment](Control/docs/FastDeploy.md)

## Jetson Orin Nano

Start with [the Jetson bench guide](General_Docs/4-Hardware/README.md#jetson-migration). From the laptop, run `./scripts/deployment/deploy.sh info` to inspect the Orin. The initial release supports read-only wheel telemetry and capped manual drive over SSH. Hardware commissioning is pending. Gazebo and local USB remain separate desktop modes.

## Desktop launchers

Run `./scripts/launch_rover.sh` for the selector. Use `./scripts/launch_rover.sh simulation` for supervised Gazebo or `./scripts/launch_rover.sh physical monitor` for local USB control with navigation preview. See the [launcher guide](scripts/README.md) for the shared ROS 2 pipeline and bench setup.

## First run

From this repository use `bash scripts/run_docker.sh` to enter the Jazzy environment. In the container run

```bash
cd /workspace
colcon build --symlink-install
source install/setup.bash
ROS_DOMAIN_ID=93 scripts/simulation/launch_system.sh perception
```

Choose an unused domain. Stop with Ctrl+C before changing profiles. Run `scripts/simulation/launch_system.sh --help` for options.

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

---


## 🔄 Git Workflow & Best Practices

1. **Always Pull Before Editing**:
   ```bash
   git pull origin main
   ```
2. **Stage and Commit Your Changes**:
   ```bash
   git add .
   git commit -m "feat(module): descriptive summary of changes"
   ```
3. **Push to Remote**:
   ```bash
   git push origin main
   ```

---
