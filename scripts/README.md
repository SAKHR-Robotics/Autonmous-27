# Rover launchers

Run host commands from Autonmous_Ws. Use one development container and one owner per module.

1. On the host run `bash scripts/run_docker.sh`.
2. Inside the container run `cd /workspace`, then `bld` and `sros` to build and source the overlay.
3. Start the GUI with `bash scripts/launch_new_gui.sh --rover` or run a launcher below.
4. For another terminal run `bash scripts/enter_docker.sh` on the host and `sros` inside it.

## Desktop manual drive

Run `bash scripts/launch_rover.sh` on the host for the [Gazebo or physical drive selector](../Control/docs/FastDeploy.md). Physical Connect manages the drive Agent. No separate development shell is required.

Choose **Simulation · Manual + Autonomous** for the [supervised Gazebo stack](../Supervisor/doc/README.md) on domain 175. It starts the command selector, mapping, terrain perception and lifecycle-managed Nav2 together. Do not start a second guard or planning stack.

The standalone Gazebo and physical choices start a read-only supervisor automatically. See its badge in the footer or open **Sensors → ROS Diagnostics**. Use `bash scripts/launch_supervisor.sh physical` or `bash scripts/launch_supervisor.sh simulation` only for standalone monitoring.

## Deployment · laptop USB

The shared launcher calls both components automatically. Leave them under the GUI's control.

| File | Responsibility |
|---|---|
| [deployment/drive_session.py](deployment/drive_session.py) | Runs on the host. Opens the Docker GUI selector and waits for Connect. Starts or reuses a matching serial micro-ROS Agent on domain 0. Stops only its own Agent on disconnect or exit. |
| [deployment/blackpill_bridge.py](deployment/blackpill_bridge.py) | Imported by the physical GUI inside Docker. Checks feedback and command ownership, handles the arm acknowledgment, sends four RPM targets, and reports wheel feedback and faults. |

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
| `bash scripts/simulation/launch_system.sh full` | Separate integrated validation session in the empty fixture. See [profiles](../testing/validation_bringup/README.md). |

The combined launcher replaces launch_sim, separate world and spawn wrappers, and the testing launcher. Stop sessions with Ctrl+C. Avoid starting the same module from both the GUI and terminal. Until arbitration is implemented, never run the manual guard alongside Nav2 in the same domain.

## Deployment requirements

Simulation uses Gazebo time and simulated sensors. A module's `prod` flag selects its live pipeline and does not deploy hardware. The validation profiles are independent of the proposed supervisor.

First physical deployment follows [FastDeploy](../Control/docs/FastDeploy.md). The Jetson needs wall time, hardware drivers, USB CDC Agents and one manual command authority. Exclude Gazebo and Nav2. Connect the laptop GUI to the Jetson on the same ROS domain. There is no production launcher yet.

Runtime mode selection and lifecycle control are available in supervised simulation. See the [GUI guide](../../../GUI/README.md).
