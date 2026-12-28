# Rover launchers

Run host commands from Autonmous_Ws. Use one development container and one owner per module.

1. On the host run `bash scripts/run_docker.sh`.
2. Inside the container run `cd /workspace`, then `bld` and `sros` to build and source the overlay.
3. Start the GUI with `bash scripts/launch_new_gui.sh --rover` or run a launcher below.
4. For another terminal run `bash scripts/enter_docker.sh` on the host and `sros` inside it.

## Desktop manual drive

Run `bash scripts/launch_rover.sh` on the host for the [Gazebo or physical drive selector](../Control/docs/FastDeploy.md). Physical Connect manages the drive Agent. No separate development shell is required.

## Inside Docker

| Command | Purpose |
|---|---|
| `bash scripts/launch_world_and_rover.sh` | Mars Yard and MarsRover1 with TF left to SLAM. No world prompt. |
| `bash scripts/launch_world_and_rover.sh --mode test` | Empty sensor world with standalone GUI and manual guard. Run alone. |
| `bash scripts/launch_world_and_rover.sh --mode validate` | Empty sensor world with standalone TF. Supports `--steering independent`. |
| `bash scripts/launch_slam.sh --mode prod --use-sim-time true` | SLAM against live Gazebo sensors. |
| `bash scripts/launch_perception.sh --mode prod --use-sim-time true` | Perception against Gazebo images. |
| `bash scripts/launch_planning.sh --mode prod --use-sim-time true` | Navigation once map, transforms, odometry and obstacle data are ready. |
| `bash scripts/launch_system.sh full` | Separate integrated validation session in the empty fixture. See [profiles](../testing/validation_bringup/README.md). |

The combined launcher replaces launch_sim, separate world and spawn wrappers, and the testing launcher. Stop sessions with Ctrl+C. Avoid starting the same module from both the GUI and terminal. Until arbitration is implemented, never run the manual guard alongside Nav2 in the same domain.

## Deployment requirements

Simulation uses Gazebo time and simulated sensors. A module's `prod` flag selects its live pipeline and does not deploy hardware. The validation profiles are independent of the proposed supervisor.

First physical deployment follows [FastDeploy](../Control/docs/FastDeploy.md). The Jetson needs wall time, hardware drivers, USB CDC Agents and one manual command authority. Exclude Gazebo and Nav2. Connect the laptop GUI to the Jetson on the same ROS domain. There is no production launcher yet.

Later [supervised operation](../Supervisor/doc/README.md) adds runtime mode selection and lifecycle control. See the [GUI guide](../../../GUI/README.md).
