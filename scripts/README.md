# Rover launchers

From the laptop desktop in Autonmous_Ws, run `bash scripts/launch_rover.sh` for the selector or use a direct command below. The old `launch_new_gui.sh` shortcut still opens the selector. Close the dashboard and relaunch to change modes.

| Desktop command | Equivalent direct script |
|---|---|
| `./scripts/launch_rover.sh simulation` | `./scripts/simulation/start.sh` |
| `./scripts/launch_rover.sh physical manual` | `./scripts/deployment/start.sh manual` |
| `./scripts/launch_rover.sh physical monitor` | `./scripts/deployment/start.sh monitor` |

Both physical commands use the laptop USB port and connect automatically. They require the sibling GUI checkout with `--physical-mode` support. Follow the [bench procedure](../Control/docs/FastDeploy.md) before connecting. The selector calls monitoring “Physical rover · Autonomous”.

| Mode | Automatic startup |
|---|---|
| Physical rover · Manual | Domain 0, USB micro-ROS Agent, physical observer, drive and drill bridge. Starts disarmed on Drive. |
| Physical rover · Autonomous | Domain 0, same physical session plus [competition modules](deployment/competition.launch.py). Opens Mission map with local waypoints and manual motor control. |
| Simulation · Gazebo | Domain 175, [supervised simulation](../Supervisor/doc/README.md), manual and autonomous operation. No USB session. |

Competition runs on the laptop with wall time. It builds and starts wheel odometry, slip detection, EKF, RTAB-Map, terrain perception, obstacle bridging and Nav2. Provide live IMU, RGB-D, camera calibration, point cloud and sensor transforms on domain 0. Confirm the [estimated wheel resolution](deployment/blackpill_encoder.yaml) before relying on distance. Nav2 starts inactive and its output is isolated on `/competition/velocity_preview`. The physical supervisor is read-only. Physical mission execution still requires a hardware motion supervisor and commissioning.

For individual development launchers, use `bash scripts/run_docker.sh` on the host, then `bld` and `sros` in /workspace. Use `bash scripts/enter_docker.sh` for additional shells. Avoid starting duplicates of managed modules.

## Shared ROS 2 code

Supervised Gazebo and physical monitoring use the same [package list](common/build_overlay.sh) and [autonomy launch](common/autonomy.launch.py). Change shared algorithms in SLAM, Perception and PathPlanning once. Each container builds a private overlay. Only Gazebo builds the world and simulated rover packages.

| Setting | Supervised Gazebo | Physical monitor |
|---|---|---|
| Clock and domain | Simulation, 175 | Wall time, 0 |
| Odometry | Gazebo `/odom` | Wheel feedback → `/wheel/odom_raw` |
| Navigation output | `/cmd_vel_auto` to simulation supervisor | `/competition/velocity_preview` |
| Motor control | Simulation supervisor | Manual USB bridge |

The shared launch also works as the entry point for a prebuilt ROS overlay without a desktop. From Autonmous_Ws in a sourced environment, use `ROS_DOMAIN_ID=0 ros2 launch ./scripts/deployment/competition.launch.py` for monitoring alone. This requires live sensor inputs and starts no GUI, USB agent or motor bridge. Do not start it alongside the managed monitor session.

## Jetson over SSH

Run from the laptop in Autonmous_Ws. The default SSH destination is `orin`. Set `JETSON_HOST=user@address` in your shell for a different target. Follow the [commissioning checklist](../General_Docs/4-Hardware/README.md#jetson-migration) before enabling motion.

| Command | Effect |
|---|---|
| `./scripts/deployment/deploy.sh info` | Inspect the remote system, Docker and serial identities. |
| `./scripts/deployment/deploy.sh` | Install the clean Git HEAD snapshot, pull the agent and build on the Orin. Leaves services stopped. |
| `./scripts/deployment/deploy.sh telemetry` | Start the subscriber-only gateway and agent. |
| `./scripts/launch_rover.sh jetson` | Forward the private Unix socket over SSH and open the sibling GUI locally. Closing the GUI closes the tunnel. |
| `./scripts/deployment/deploy.sh stop` | Tear down only the Jetson Compose project after disarming. |
| `./scripts/deployment/deploy.sh manual` | Start a new disarmed session with the manual bridge and neutral drill. |
| `./scripts/deployment/deploy.sh status` | Show release, service state and recent gateway messages. |
| `./scripts/deployment/deploy.sh logs` | Show recent agent and drive logs. |
| `./scripts/deployment/deploy.sh enter` | Open a ROS shell in the running drive container. |

On the Jetson, `cd ~/Desktop/SAKHR/Autonmous` and use `./scripts/jetson/rover.sh status` or the same service actions. Switching from telemetry to manual requires a stop. The standalone selector still serves local sessions. Never use the local USB launcher to connect to the Jetson.

## Deployment · laptop USB

Both physical modes use these components automatically.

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

The Jetson manual release does not start cameras, navigation, a physical mission supervisor or automatic boot services.

Runtime mode selection and lifecycle control are available in supervised simulation. See the [GUI guide](../../../GUI/README.md).
