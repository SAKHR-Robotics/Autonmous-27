# Laptop USB bench

Connect STM 1 to the laptop. Read [FastDeploy](../../Control/docs/FastDeploy.md) first. Prepare the [desktop images](../../docker/README.md) and pull `microros/micro-ros-agent:jazzy`. Override the local drive identity with `ROVER_DRIVE_DEVICE` only after checking its by-id path.

| Command from Autonmous_Ws | Session |
|---|---|
| `./scripts/launch_rover.sh bench manual` | Local manual drive and drill |
| `./scripts/launch_rover.sh bench monitor` | Manual plus [physical navigation preview](../../Bringup/README.md) |

[start.sh](start.sh) prepares domain 0. [drive_session.py](drive_session.py) starts the GUI container, starts or borrows a matching drive agent on Connect and stops only agents it owns. [competition.sh](competition.sh) builds and starts monitoring inside that container. The [drive bridge](../../Hardware/boards/hv_d/README.md) stays on the laptop in both modes. Disarm and confirm standstill before closing or moving USB.
