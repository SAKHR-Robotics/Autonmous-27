# ⚙️ Hardware, Electrical & Actuation Architecture (`General_Docs/4-Hardware/`)

This directory contains the electrical schematics, power distribution diagrams, computing architecture graphs, and hardware component specifications for the Autonomous-27 rover.

---

**Start here for the [Jetson migration](#jetson-migration).** The guide covers inventory, live telemetry, remote manual driving, commissioning and recovery.

## 📸 Diagram Gallery

### 1. Master Hardware Architecture
![Master Hardware Architecture](00_hardware_master_architecture.png)

---

### 2. Power Distribution Board (PDB) & Voltage Regulators
![Power Distribution](01_power_distribution_block.png)

---

### 3. Master Compute (Jetson Orin Nano) & ECU (STM32 Blackpill) Bridge
![Compute Bridge](02_master_compute_and_microcontroller_bridge.png)

---

### 4. 4WD Skid-Steer Drivetrain, Drivers & Quadrature Encoders
![Drivetrain Actuators](03_drivetrain_and_actuators_block.png)

---

### 5. Sensor Suite & Communication Hardware Buses
![Sensors and Buses](04_sensor_suite_and_buses_block.png)

---

### 6. REP-105 Rover Coordinate Transform Tree (TF Hierarchy)
![TF Tree Hierarchy](05_rep105_coordinate_tf_tree.png)

---

## 📄 Engineering Documentation
* [`hardware_specs.md`](hardware_specs.md): Electrical schematics, motor specifications, battery sizing, and mechanical limits.
* [`index.html`](index.html): Interactive Hardware Dashboard & Component Visualizer.

## Jetson migration

**Uncommissioned bench release.** Keep the rover on a secured stand with the wheels clear, an independent power cutoff and an observer. Start with actuator power isolated. Use wired Ethernet for initial commissioning. The Jetson runs ROS 2, micro-ROS and the drive bridge. The laptop runs the local GUI and OpenSSH. The embedded board remains responsible for low-level control. No ground driving until the checks below pass.

| Session | Laptop | Jetson | Black Pill |
|---|---|---|---|
| Existing simulation | GUI, Gazebo, ROS 2 and simulation supervisor, domain 175 | Off | Disconnected |
| Existing bench | GUI, local ROS 2 bridge and agent, domain 0 | Off | Laptop USB |
| First remote release | GUI and authenticated network connection | Gateway, manual authorization, ROS 2 bridge and agent | Jetson USB |
| Later autonomy | Same GUI with video, map and missions | Add sensors, shared autonomy and physical supervisor | Jetson USB |

### 1. Preserve the baseline

1. Record the current ROS, GUI and firmware revisions, local modifications, installed firmware identity, board serial and Docker image IDs.
2. Keep [Gazebo and USB commands](../../scripts/README.md) unchanged. Confirm the simulation launches, drives and stops with the Jetson off. Separately confirm disarmed laptop feedback following [FastDeploy](../../Control/docs/FastDeploy.md).
3. Work on a separate feature branch in each affected repository. Keep the current images and local USB workflow available. Do not move package directories, modify firmware or remove existing USB shortcuts during the first release.

**Exit when** both baselines are recorded and any failures are understood. Repeat them after each integration that touches shared code.

### 2. Prepare the two machines

1. On the laptop, use the matching ROS and GUI revisions. Install the GUI Python dependencies in the sibling GUI virtual environment if missing. The launcher uses `GUI/.venv/bin/python` when available, otherwise `python3`. Set `ROVER_GUI_DIR` to an alternate GUI checkout if needed.
2. The Orin requires ARM64 Linux, a reachable SSH server with Unix socket forwarding enabled, Python 3, tar, flock, Docker Engine with the Docker Compose plugin and access to pull images. The SSH account must be authorized to run Docker without an interactive sudo prompt. Keep the host key check enabled.
3. Stop local drive sessions. With actuator power isolated, connect the Black Pill to the Jetson. Check the USB identity against the board you intend to use.

From the laptop run the following. The default SSH alias is `orin`. If needed, export `JETSON_HOST=user@address` before running the commands and in any new terminal.

```bash
cd ~/Desktop/PROJECTS/SHAKHR/Autonmous-27/Autonmous_Ws
./scripts/deployment/deploy.sh info
```

For installation confirm `aarch64`, Docker client and server, the Docker Compose plugin and free space. If `docker version` reports permission denied on `/var/run/docker.sock`, check the SSH account's groups and socket ownership in the output. When the socket belongs to the docker group, an administrator can grant a trusted account access following [Docker's Linux instructions](https://docs.docker.com/engine/install/linux-postinstall/). Membership grants root-level privileges. Disconnect and reconnect before checking again.

The board can be absent during installation. Before telemetry or manual operation, verify the path under `/dev/serial/by-id/`. If missing, check the data cable, USB host port and board firmware, then inspect `lsusb` and `/dev/ttyACM*` on the Jetson. The launcher expects serial `366735643133`. For a replacement, put the single verified absolute by-id path in `~/.shakhr/drive-device` on the Jetson after installation. Do not choose a port by order.

### 3. Install and start read-only telemetry

Run these commands on the laptop, one at a time. Stop on errors.

```bash
./scripts/deployment/deploy.sh install
./scripts/deployment/deploy.sh telemetry
./scripts/deployment/deploy.sh status
./scripts/launch_rover.sh diagnostics
```

Installation streams the entire tracked ROS snapshot from the clean local Git HEAD over SSH. It excludes Git history, ignored datasets and local build products. No push or credentials on the Jetson are needed for Git. Releases live in `~/Desktop/SAKHR/.Autonmous-releases/<commit>`. The installer builds the [headless target](../../docker/Dockerfile) on the Jetson and points the `~/Desktop/SAKHR/Autonmous` symlink to the selected release after a successful build. Leave that path free on first install. An existing directory or unrelated link is preserved and blocks installation. Existing release directories are reused. Keep them unchanged. Stop active services before updating.

The [service manager](../../scripts/jetson/rover.sh) maps each selected USB device to its own agent at 115200 baud. The [gateway](../../Communication/gateway.py) subscribes to feedback without creating motor publishers in telemetry mode. The [connection launcher](../../scripts/deployment/connect.sh) forwards its private Unix socket via [OpenSSH](https://man.openbsd.org/ssh#L). The GUI exchanges newline-delimited JSON over that socket. There is no public command port. The authenticated SSH account controls access. One operator can connect at a time.

**Confirm before manual mode** — The title says Read only and identifies the intended board. Verify fresh, repeating samples, zero measured wheel speeds, STM DISARMED and no available ARM control. Missing data means unknown. A socket or running container alone cannot prove board health.

The Hardware tab reports STM 1 drive and drill, STM 2 steering and STM 3 IMU. Only drive is enabled initially. See [device setup](../../Hardware/micro_ros/README.md) before using `telemetry --board steering`, `telemetry --board imu` or `telemetry --all`. Manual mode always selects only drive.

For diagnosis, use a second laptop terminal in Autonmous_Ws. Run `./scripts/deployment/deploy.sh logs` or `./scripts/deployment/deploy.sh enter`. In the latter ROS shell inspect the graph.

```bash
ros2 node info /T_DBlackPill
ros2 topic info /wheel_state --verbose
ros2 topic echo /wheel_state --once --qos-reliability best_effort
ros2 topic info /wheel_cmd --verbose
ros2 topic info /drive/arm --verbose
```

Check for the expected STM, a single feedback publisher, `/wheel_state[22]` equal to zero and no arm or wheel command publishers. Verify the drill endpoints too. Compare the feedback against the GUI. Exit the ROS shell before changing mode.

### 4. Switch to manual on the stand

Close the read-only GUI. With the rover secured and power isolated, run these commands on the laptop.

```bash
./scripts/deployment/deploy.sh stop
./scripts/deployment/deploy.sh manual
./scripts/launch_rover.sh jetson
```

Confirm the intended serial, Manual mode, disarmed state and zero feedback again. The remote GUI bypasses the laptop agent, ROS observer and simulation. Speed starts at 5% (10 RPM command) and is capped at 10% (20 RPM). The Jetson enforces the ceiling independently. Use the Drive tab with keyboard enabled. W/S request forward/reverse and A/D request skid turns. Space or Esc latches a software stop. DISARM revokes authorization. A GUI stop cannot replace the independent cutoff.

**Normal shutdown** — Disarm, confirm STM DISARMED and measured standstill, close the GUI and run `./scripts/deployment/deploy.sh stop`. The GUI does not shut down the Jetson containers. No automatic start is installed.

### 5. Commission manual control

Keep the [bridge](../../Hardware/boards/hv_d/blackpill_bridge.py) as the sole publisher of `/drive/arm`, `/wheel_cmd`, `/DrillHub` and `/DrillOgar`. Run its tick loop locally on the Jetson, independent of socket and video processing. Replace the read-only observer with the manual worker. No Nav2 motor output in this release.

| Boundary | Required behavior |
|---|---|
| Operator input | Send normalized drive, yaw and speed request plus explicit ARM, disarm and stop events. Validate ranges and cap speed on the Jetson. Reuse the existing wheel mixing and FL/FR/RL/RR order. Keep remote drilling disabled and preserve neutral drill output and endpoint checks. |
| Freshness | Use fresh sessions, increasing authorization generations and short-lived Jetson-issued challenges to reject delayed input. Only fresh operator input renews motion. Never replay a queue, compare clocks across machines or refresh an old target on a heartbeat. |
| Local timing | The bridge uses a 20 ms send period and 300 ms stale threshold. The checked-in STM source sets 200 ms after the first speed command and a separate 5 s first-command window. Verify the flashed firmware. Send neutral immediately on ARM confirmation. Never rely on link timeout alone. |
| Authorization | Start disarmed. Preserve neutral controls, endpoint ownership checks, board reset/acknowledgement and reversal protection. Use fresh measured state to confirm ARM. Reject competing controllers. |
| Faults | Invalidate the session on link loss, inhibit motion and request zero, neutral drill and disarm. Never resume on reconnect. If USB or the worker dies, verify independent embedded protection. Never infer a physical stop from a sent command. |

**Acceptance sequence** — Use a secured stand with all wheels clear, an independent power cutoff and an observer. Keep people clear. Start with actuator power isolated.

1. Exercise invalid messages, stale input, duplicate sessions, missing feedback and reconnects against a mock. Confirm no unintended ARM or output.
2. Confirm neutral startup, authorization and deliberate disarm on the board. A held ARM request must not rearm after a fault.
3. With the bench secured, verify direction and release at the lowest practical limited speed. Check all four measured RPMs and the independent stop.
4. Separately interrupt the GUI, network, gateway, drive worker and USB. Record the last fresh input, authorization loss, measured wheel stop and any firmware command gap. Use independent observation when feedback is unavailable.
5. Reconnect and reboot. Require a fresh session, neutral input and explicit ARM. Compare measured results with documented acceptance limits before any ground trial.

**Exit when** each case is recorded and accepted. A timeout is a software limit, not a guaranteed physical stopping time. Keep ground driving blocked if behavior or timing remains unknown.

### 6. Expand after manual acceptance

| Order | Work | Required evidence before advancing |
|---|---|---|
| 1 | Add camera, IMU, calibration, transforms, wheel odometry and live video. | Correct units, timestamps, direction and frames. Video load must not starve control. |
| 2 | Use the [shared launch](../../Bringup/launch/autonomy.launch.py) for EKF, RTAB-Map, terrain and Nav2 preview. Add marker detection explicitly if required. | Wheel calibration, map and obstacles agree with the measured scene. Nav2 stays inactive or preview-only. Record CPU, memory, thermals and command gaps. |
| 3 | Introduce a small rover_bringup package around the working launch paths and extract shared supervisor logic. Keep separate physical and simulation adapters. | Gazebo still drives locally. One motion authority, confirmed stops during handover, verified limits and a commissioned velocity-to-wheel conversion precede physical navigation. |
| 4 | Add missions, then optional Wi-Fi and a shared simulation gateway on a distinct local port. | Wrong-environment connections rejected. Loss of operator control stops and disarms both modes initially. Validate each transport independently. |
| 5 | Add systemd startup, logs and pinned releases. | Cold boot stays disarmed without the GUI. Rehearse rollback. Only promote a revision after the matching GUI and firmware have been recorded. |

### Recovery

1. Stop movement, isolate actuator power and verify standstill. If the link is lost, use the independent physical cutoff.
2. Run `./scripts/deployment/deploy.sh stop` or, directly on the Orin, `~/Desktop/SAKHR/Autonmous/scripts/jetson/rover.sh stop` before moving USB. Verify no agent or controller still owns the device.
3. Reconnect the board to the laptop and use the original [USB bench procedure](../../Control/docs/FastDeploy.md). Check fresh disarmed feedback first.
4. For a software regression, restore the last accepted image digests and matching configuration, GUI and firmware identities. Recheck telemetry and fault handling before motion.

Record each run with date, operator, revisions, image digests, USB identity, network, test condition, expected limit, observed result and pass/fail. Keep logs outside the source tree.
