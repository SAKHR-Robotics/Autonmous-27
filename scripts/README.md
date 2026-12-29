# Rover launchers

From the laptop desktop in Autonmous_Ws, run `bash scripts/launch_rover.sh`. The old `launch_new_gui.sh` shortcut forwards to the same selector. No development shell is required. Close the dashboard and relaunch to change modes.

| Mode | Automatic startup |
|---|---|
| Physical rover · Manual | Domain 0, USB micro-ROS Agent, physical observer, drive and drill bridge. Starts disarmed on Drive. |
| Physical rover · Autonomous | Domain 0, same physical session plus [competition modules](deployment/competition.launch.py). Opens Mission map with local waypoints and manual motor control. |
| Simulation · Gazebo | Domain 175, [supervised simulation](../Supervisor/doc/README.md), manual and autonomous operation. No USB session. |

Competition runs on the laptop with wall time. It builds and starts wheel odometry, slip detection, EKF, RTAB-Map, terrain perception, obstacle bridging and Nav2. Provide live IMU, RGB-D, camera calibration, point cloud and sensor transforms on domain 0. Confirm the [estimated wheel resolution](deployment/blackpill_encoder.yaml) before relying on distance. Nav2 starts inactive and its output is isolated on `/competition/velocity_preview`. The physical supervisor is read-only. Physical mission execution still requires a hardware motion supervisor and commissioning.

For individual development launchers, use `bash scripts/run_docker.sh` on the host, then `bld` and `sros` in /workspace. Use `bash scripts/enter_docker.sh` for additional shells. Avoid starting duplicates of managed modules.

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
