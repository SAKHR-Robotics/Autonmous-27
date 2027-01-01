# Laptop simulation

From the laptop host in Autonmous_Ws run `./scripts/launch_rover.sh simulation`. Use `--world empty_with_sensors.sdf` for the empty environment. The default supervised session uses domain 175 and starts the GUI, Gazebo, [shared autonomy](../../Bringup/README.md) and the simulation supervisor. Select Manual or Autonomous in the dashboard. Close the session before changing profiles. No Jetson or USB is required.

[start.sh](start.sh) prepares Docker. [gui_session.sh](gui_session.sh) builds inside the container and runs the managed launch. The optional `--profile gazebo-teleop` and `--profile full-sim` shortcuts use domain 174 by default. The following commands are for a separate sourced [development shell](../../docker/README.md).

## Articulated rover on the laptop

Run `./scripts/launch_rover.sh simulation --rocker` for the [four-wheel steering model](../../Rover/my_robot_description/README.md#optional-articulated-rover). This selects standalone teleoperation on domain 174 by default. Connect ROS 2 in the GUI, select ROS Teleop and arm in simulation. The manual guard forwards body velocity to the coordinated steering controller. Close the session and run `./scripts/launch_rover.sh simulation` to return to supervised missions.

## Independent wheel controls

Choose **Gazebo · 4WS** or run `bash scripts/launch_rover.sh 4ws`. This selects standalone Gazebo teleop. Connect ROS 2 and arm in ROS Teleop. Q/E/Z/C select FL/FR/RL/RR. Left and right arrows change the selected angle, Down centers it. On Wheels hold to apply individual targets. Release stops drive and centers steering. Use A/D on Drive to resume coordinated curves.

The GUI sends `Float64MultiArray` on `/sim/wheels_manual` with four steering angles (±85°, positive left) followed by four signed speeds (±35 RPM), each in FL, FR, RL, RR order. The guard forwards valid targets on `/sim/wheels_guarded` only with a fresh zero body command. Empty arrays release the override. The coordinated driver waits for fresh steering alignment before applying drive speed. No STM commands are involved.

## Simulation · inside Docker

The launchers live in `scripts/simulation/`. Links at their previous paths keep older commands and Docker aliases working.

| Command | Purpose |
|---|---|
| `bash scripts/simulation/launch_world_and_rover.sh` | Mars Yard and MarsRover1 with TF left to SLAM. No world prompt. |
| `bash scripts/simulation/launch_world_and_rover.sh --mode test` | Empty sensor world with standalone GUI and manual guard. Run alone. |
| `bash scripts/simulation/launch_world_and_rover.sh --mode validate` | Empty sensor world with standalone TF. Supports `--steering independent`. |
| `bash scripts/simulation/launch_slam.sh --mode prod --use-sim-time true` | SLAM against live Gazebo sensors. |
| `bash scripts/simulation/launch_perception.sh --mode prod --use-sim-time true` | Perception against Gazebo images. |
| `bash scripts/simulation/launch_planning.sh --mode prod --use-sim-time true` | Navigation once map, transforms, odometry and obstacle data are ready. |
| `bash scripts/simulation/launch_system.sh full` | Separate integrated validation session in the empty fixture. See [profiles](../../testing/validation_bringup/README.md). |

The combined launcher replaces launch_sim, separate world and spawn wrappers, and the testing launcher. Stop sessions with Ctrl+C. Avoid starting the same module from both the GUI and terminal. Until arbitration is implemented, never run the manual guard alongside Nav2 in the same domain.
