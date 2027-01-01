# Operator commands

Run commands from `Autonmous_Ws`. Launch the GUI in another laptop terminal. Use explicit targets when more than one backend is present.

| Command | Purpose |
|---|---|
| `./scripts/launch_rover.sh simulation` | Laptop [Mars Yard and one articulated rover](simulation/README.md), domain 175. The old 4ws and --rocker shortcuts select the same backend. |
| `./scripts/launch_rover.sh physical` | On the hardware host, start enabled agents, disarmed drive and the processing manager. |
| `../../GUI/launch_gui.sh local-simulation` | Connect to local Gazebo. Use `local-physical` for local USB or `jetson` for the remote rover. |
| `./scripts/launch_rover.sh status` | Inspect backend containers on this host. |
| `./scripts/launch_rover.sh stop simulation` | Stop after disarming. Use `stop physical` on the hardware host. |
| `./scripts/test.sh --help` | List [module tests](testing/README.md), telemetry and [USB bench](bench/README.md) options. |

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

[Common helpers](common/README.md) prepare the desktop and build private overlays. [Bringup](../Bringup/README.md) routes the same autonomy modules to simulated or real sensor inputs. The physical backend runs optional processing on demand. Motion remains manual.

For [development](../docker/README.md), open `bash scripts/run_docker.sh` and join with `bash scripts/enter_docker.sh`. The optional `launch_supervisor.sh physical|simulation` runs the standalone observer on domain 0 or 174. Avoid duplicating the managed observer.

## Compatibility

`launch_new_gui.sh` forwards to the selector. `physical manual|monitor` still means laptop USB. Older deployment paths for USB scripts, bridge and calibration, the former common autonomy launch, the old Jetson gateway path and top-level simulation shortcuts are links. Edit the canonical files in bench, Hardware, Bringup, Communication and simulation.
