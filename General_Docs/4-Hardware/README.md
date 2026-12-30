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

**Plan only.** The first release should let the laptop GUI drive the Black Pill over a wired network, with ROS 2, the drive bridge and the serial agent on the Orin Nano. Today both physical modes use laptop USB. No Jetson service or remote GUI profile exists yet. Follow the stages in order. Stop at the first unmet exit condition.

| Session | Laptop | Jetson | Black Pill |
|---|---|---|---|
| Existing simulation | GUI, Gazebo, ROS 2 and simulation supervisor, domain 175 | Off | Disconnected |
| Existing bench | GUI, local ROS 2 bridge and agent, domain 0 | Off | Laptop USB |
| First remote release | GUI and authenticated network connection | Gateway, manual authorization, ROS 2 bridge and agent | Jetson USB |
| Later autonomy | Same GUI with video, map and missions | Add sensors, shared autonomy and physical supervisor | Jetson USB |

### 1. Preserve the baseline

1. Record the current ROS, GUI and firmware revisions, local modifications, installed firmware identity, board serial and Docker image IDs. The script migration used ROS `db54347` and GUI `fe5a393`. Those identify source revisions, not hardware acceptance.
2. Keep [Gazebo and USB commands](../../scripts/README.md) unchanged. Confirm the simulation launches, drives and stops with the Jetson off. Separately confirm disarmed laptop feedback following [FastDeploy](../../Control/docs/FastDeploy.md).
3. Work on a separate feature branch in each affected repository. Keep the current images and local USB workflow available. Do not move package directories, modify firmware or replace the existing selector during the first release.

**Exit when** both baselines are recorded and any failures are understood. Repeat them after each integration that touches shared code.

### 2. Inventory the Jetson

Run these read-only checks on the Jetson. Record missing commands and the actual device name. With the local session closed, use the board identification check only after transferring USB with actuator power isolated.

```bash
uname -m
cat /etc/nv_tegra_release
cat /etc/os-release
dpkg-query -W nvidia-jetpack nvidia-l4t-core
free -h
df -h /
ip -br address
docker version
docker compose version
ls -l /dev/serial/by-id/
```

A missing JetPack meta-package alone does not identify the installed release. Record L4T and OS details too. If Docker Buildx is available and the registry is reachable, [inspect the candidate manifests](https://docs.docker.com/reference/cli/docker/buildx/imagetools/inspect/).

```bash
docker buildx imagetools inspect ros:jazzy-ros-base
docker buildx imagetools inspect microros/micro-ros-agent:jazzy
```

**Exit when** the hardware, OS, Docker/Compose, storage, USB identity and wired SSH connection are known. Confirm Linux ARM64 support for each image and pin working digests. If the agent tag lacks ARM64, build the matching Jazzy agent from source on ARM64 before continuing. Leave the laptop image and Jetson OS intact.

### 3. Bring up telemetry only

Add the following incrementally. These are proposed files, not installed commands.

```text
Autonmous_Ws/
  docker/jetson/
    Dockerfile                  headless Jazzy, rclpy and std_msgs
    compose.yaml                serial agent and ROS service, separate processes
  scripts/jetson/
    start.sh                    explicit telemetry or manual profile
    stop.sh                     disarm and stop only this project
    status.sh                   USB identity, services, board and feedback age
    manual_node.py              local BlackPillBridge worker and authorization
    gateway.py                  restricted operator interface
  scripts/deployment/
    blackpill_bridge.py         existing shared drive implementation
  scripts/common/
    autonomy.launch.py          existing launch, used later for monitoring
GUI/
  rover_remote.py               network worker for the existing dashboard
  control_station.py            explicit Jetson selection
  rover_dashboard.py            bind remote controls and status
```

1. Start a separate Jetson Compose project. Map just the verified serial device into the agent. Use the existing serial settings from [drive_session.py](../../scripts/deployment/drive_session.py), including 115200 baud and domain 0. Do not run that laptop launcher on the Jetson.
2. Keep the agent and ROS service on the same private Docker network. Confirm DDS discovery there. Keep ROS traffic off the operator LAN. No desktop, Gazebo, GUI source mount, Docker socket or motor publishers belong in this stage.
3. Use a subscriber-only observer. From the sourced Jetson ROS container, inspect the board with the commands below.

```bash
ros2 node info /T_DBlackPill
ros2 topic info /wheel_state --verbose
ros2 topic echo /wheel_state --once --qos-reliability best_effort
ros2 topic info /wheel_cmd --verbose
ros2 topic info /drive/arm --verbose
```

**Exit when** fresh, valid samples repeat, wheel RPM is zero, `/wheel_state[22]` is zero, the expected STM is present and no process publishes motor or arm commands. Check the drill endpoints too. Missing feedback means unknown state. Investigate before continuing.

### 4. Connect the laptop GUI

Start with telemetry over an authenticated SSH tunnel on wired Ethernet. For example, once a gateway exists on Jetson loopback port 8765, replace JETSON_USER and JETSON_IP in this [local forwarding command](https://man.openbsd.org/ssh#L). Verify the SSH host key.

```bash
ssh -N -o ExitOnForwardFailure=yes -L 127.0.0.1:18765:127.0.0.1:8765 JETSON_USER@JETSON_IP
```

Use a loopback-only host port and verify firewall isolation from the LAN. Check the [Docker port publishing caveat for older engines](https://docs.docker.com/engine/network/port-publishing/). Never expose an unauthenticated command port. Authenticate the operator session, keep secrets out of Git and allow one controlling client.

The proposed GUI remote link uses WebSocket on `127.0.0.1:18765`. Show board identity, measured RPM, voltage, faults, ARM confirmation, sample age and link state. Use a versioned handshake that confirms the expected rover and environment. On stale data show unknown and disable ARM. This path never opens the USB socket, imports ROS for the connection or launches a local supervisor.

**Exit when** GUI values agree with Jetson samples, disconnects are visible, and a failed connection cannot fall back to another rover, simulation or USB.

### 5. Enable manual control on the bench

Keep the [bridge](../../scripts/deployment/blackpill_bridge.py) as the sole publisher of `/drive/arm`, `/wheel_cmd`, `/DrillHub` and `/DrillOgar`. Run its tick loop locally on the Jetson, independent of socket and video processing. Replace the read-only observer with the manual worker. No Nav2 motor output in this release.

| Boundary | Required behavior |
|---|---|
| Operator input | Send normalized drive, yaw and speed request plus explicit ARM, disarm and stop events. Validate ranges and cap speed on the Jetson. Reuse the existing wheel mixing and FL/FR/RL/RR order. Keep remote drilling disabled and preserve neutral drill output and endpoint checks. |
| Freshness | Use unique sessions, increasing sequences and short-lived Jetson-issued challenges or leases to reject delayed input. Only fresh operator input renews motion. Never replay a queue, compare clocks across machines or refresh an old target on a heartbeat. |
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
| 2 | Use the [shared launch](../../scripts/common/autonomy.launch.py) for EKF, RTAB-Map, terrain and Nav2 preview. Add marker detection explicitly if required. | Wheel calibration, map and obstacles agree with the measured scene. Nav2 stays inactive or preview-only. Record CPU, memory, thermals and command gaps. |
| 3 | Introduce a small rover_bringup package around the working launch paths and extract shared supervisor logic. Keep separate physical and simulation adapters. | Gazebo still drives locally. One motion authority, confirmed stops during handover, verified limits and a commissioned velocity-to-wheel conversion precede physical navigation. |
| 4 | Add missions, then optional Wi-Fi and a shared simulation gateway on a distinct local port. | Wrong-environment connections rejected. Loss of operator control stops and disarms both modes initially. Validate each transport independently. |
| 5 | Add systemd startup, logs and pinned releases. | Cold boot stays disarmed without the GUI. Rehearse rollback. Only promote a revision after the matching GUI and firmware have been recorded. |

### Recovery

1. Stop movement, isolate actuator power and verify standstill. If the link is lost, use the independent physical cutoff.
2. Stop the Jetson project and prevent automatic restart before moving USB. Verify no agent or controller still owns the device.
3. Reconnect the board to the laptop and use the original [USB bench procedure](../../Control/docs/FastDeploy.md). Check fresh disarmed feedback first.
4. For a software regression, restore the last accepted image digests and matching configuration, GUI and firmware identities. Recheck telemetry and fault handling before motion.

Record each run with date, operator, revisions, image digests, USB identity, network, test condition, expected limit, observed result and pass/fail. Keep logs outside the source tree.
