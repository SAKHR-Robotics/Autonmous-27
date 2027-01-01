# Operator commands

Use the laptop host terminal in `~/Desktop/PROJECTS/SHAKHR/Autonmous-27/Autonmous_Ws`. Run `./scripts/launch_rover.sh` to choose a session or `./scripts/launch_rover.sh --help` for shortcuts. Close the dashboard before switching. No connection failure selects a different environment.

| Laptop command | What starts |
|---|---|
| `./scripts/launch_rover.sh simulation --rocker` | Standalone [rocker and four-wheel steering](simulation/README.md#articulated-rover-on-the-laptop) on domain 174. |
| `./scripts/launch_rover.sh simulation` | [Gazebo, GUI and supervised autonomy](simulation/README.md) on laptop domain 175. Jetson can be off. |
| `./scripts/launch_rover.sh 4ws` | [Standalone wheel controls](simulation/README.md) in Gazebo on domain 174 by default. |
| `./scripts/launch_rover.sh bench manual` | [Laptop USB](bench/README.md) on domain 0. Manual drive and drill. |
| `./scripts/launch_rover.sh bench monitor` | Same USB session with mapping and inactive Nav2 preview. Motion remains manual. |
| `./scripts/launch_rover.sh diagnostics` | Read-only GUI for a Jetson telemetry session. Rejects manual mode. |
| `./scripts/launch_rover.sh jetson` | GUI for the active Jetson session over SSH. |
| `./scripts/launch_rover.sh test planning --headless` | [Validation profile](testing/README.md), default domain 93. |

## Jetson over SSH

Use [deployment](deployment/README.md) from the laptop. The [Jetson manager](jetson/README.md) runs remotely. Start with the [commissioning checklist](../General_Docs/4-Hardware/README.md#jetson-migration). Keep actuator power isolated during first telemetry.

| Laptop command | Effect |
|---|---|
| `./scripts/deployment/deploy.sh check` | Check laptop GUI, registry and Git release offline |
| `./scripts/deployment/deploy.sh info` | Check architecture, Docker access and USB identities |
| `./scripts/deployment/deploy.sh install` | Transfer the clean committed ROS workspace and build on the Orin. Leave services stopped |
| `./scripts/deployment/deploy.sh telemetry` | Read drive feedback. Add `--board NAME` for one board or `--all` for every enabled board |
| `./scripts/deployment/deploy.sh manual` | Start disarmed with only the drive agent, 20 RPM ceiling and neutral drill |
| `./scripts/deployment/deploy.sh status` | Inspect the release and containers. Use `logs` for output or `enter` for a ROS shell |
| `./scripts/deployment/deploy.sh stop` | Stop the Jetson project after disarming and closing the GUI |

## Shared ROS 2 code

[Common helpers](common/README.md) prepare the desktop and build private overlays. [Bringup](../Bringup/README.md) routes the same autonomy modules to simulated or real sensor inputs. The Jetson release currently runs hardware telemetry or manual drive. It does not start physical autonomy.

For [development](../docker/README.md), open `bash scripts/run_docker.sh` and join with `bash scripts/enter_docker.sh`. The optional `launch_supervisor.sh physical|simulation` runs the standalone observer on domain 0 or 174. Avoid duplicating the managed observer.

## Compatibility

`launch_new_gui.sh` forwards to the selector. `physical manual|monitor` still means laptop USB. Older deployment paths for USB scripts, bridge and calibration, the former common autonomy launch, the old Jetson gateway path and top-level simulation shortcuts are links. Edit the canonical files in bench, Hardware, Bringup, Communication and simulation.
