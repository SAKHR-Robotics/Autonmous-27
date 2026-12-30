# Rover hardware on the ROS side

Start with [boards.yaml](micro_ros/boards.yaml) for device identities and [the commissioning guide](../General_Docs/4-Hardware/README.md#jetson-migration) for first connection. This directory contains the ROS side of each interface. Firmware stays in the sibling Embedded projects. PCB designs stay in HardWare.

| STM | Firmware node | Feedback | Current support |
|---|---|---|---|
| 1 · [Drive and drill](boards/hv_d/README.md) | `/T_DBlackPill` | `/wheel_state` | Enabled. Jetson telemetry or manual wheels. Drill control stays on laptop USB. |
| 2 · [Steering](boards/steering/README.md) | `/steering_node` | `/steer_state` | Disabled until USB identity is verified. Read-only decoder. |
| 3 · [IMU](boards/imu/README.md) | `/imu_node` | `/imu/data` | Disabled until USB identity is verified. Read-only monitor. |

## How the bridge works

```text
Laptop GUI  <-- SSH -->  Jetson gateway
                              | manual only
                         BlackPillBridge  --> ROS commands --> drive agent --> STM 1
                              ^
STM 1 / 2 / 3 --> one micro-ROS agent each --> ROS feedback --> BoardHealth --> GUI
```

The **agent** carries micro-ROS messages between one USB device and ROS 2. The **gateway** carries operator input and status between the two computers. A **board bridge** knows what a particular command or measurement means. The drive bridge checks ownership and acknowledgments and sends wheel commands. It never handles steering or IMU data.

## When a board is ready

1. Confirm firmware node, topic, type, units, field order, update rate and unique serial identity.
2. Follow [agent setup](micro_ros/README.md) to enable that entry. A flashed board alone changes no configuration.
3. Install the committed change and select just that board in telemetry. Inspect the Hardware tab and compare with raw ROS feedback.
4. Stop that session before trying `telemetry --all`. An enabled device missing from the host blocks the all-board launch.

For these three boards the telemetry code is already present. A standard sensor can feed ROS consumers directly. Add a decoder under `boards/` for packed fields or custom validation. A new actuator needs its own command handling, limits, feedback checks and supervisor integration before it can move. A genuinely new board also needs a GUI entry in `GUI/rover_boards.py` to receive a card. Keep the drive bridge unchanged unless its firmware contract changes.

## Diagnostics

[BoardHealth](diagnostics/board_health.py) checks publisher identity, type and sample age. Disabled means excluded by configuration. Inactive means enabled but outside this session. Offline means no publisher. Waiting means no sample yet. Stale, invalid, conflicting publishers and reported faults require investigation. A live topic alone cannot confirm wiring or calibration.

In the ROS shell opened with `./scripts/deployment/deploy.sh enter`, run one of these observers. They never open USB, start agents or publish actuator commands.

```bash
ros2 launch /workspace/Hardware/launch/hardware.launch.py
ros2 launch /workspace/Hardware/launch/hardware.launch.py board:=drive
```

Use `board:=steering` or `board:=imu` in the corresponding telemetry session. Ctrl+C stops only the observer. The [ZED camera](cameras/zed/README.md) has its own future driver path.
