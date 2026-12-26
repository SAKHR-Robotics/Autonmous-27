# FastDeploy — SAKHR manual drive and telemetry

**First deployment goal** — Drive four wheels from the laptop GUI through the Jetson, see measured RPM for every wheel and read the BNO055 IMU. Add the two drill motors after the first controlled ground drive.

**Start here** — Agree on the ROS 2 interfaces below with the embedded teammate. While firmware is in progress, the Jetson and GUI team can exercise the full manual control path with simulated feedback and no hardware connected.

## Laptop first — no Jetson or STM32

1. Confirm the proposed handoff below with the firmware teammate. In particular, settle explicit rearming after a fault.
2. Use the [standalone STM32 mock](../../testing/mocks/control/mock_stm32.py) for both boards. Keep Gazebo, Nav2, Agents and other mock publishers off this domain.
3. Next, add a manual launch file under `Control/launch` using the existing source-file launch pattern. There is no `rover_control` package. Keep the mock in testing and exclude it from physical launches.
4. Connect the GUI and guard as described below. The current simulation guard only publishes `/cmd_vel` and cannot enable this mock by itself.
5. Before hardware arrives, check wheel signs, RPM display, yaw, release, stale commands, controller failure and IMU dropout. Repeat with actual hardware before ground trials.

Start only the fixture from `Autonmous_Ws` on the Humble laptop. Use the same isolated environment in each participating terminal.

```bash
source /opt/ros/humble/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=175
python3 testing/mocks/control/mock_stm32.py
```

The mock starts idle. Both command and true enable must refresh within 250 ms. Mock status values are 0 idle, 1 enabled and 2 controller fault. Toggle `controller_fault` or `drop_imu` with `ros2 param set /mock_stm32 controller_fault true` or the equivalent parameter name. Set back to false to clear.

The fixture computes ideal wheel speeds and yaw from commands using simulation geometry. It resumes on fresh inputs and cannot validate physical feedback, independent stopping, a latched rearm policy or micro-ROS transport.

## Ownership and hardware

| Owner | First deployment | Later |
|---|---|---|
| Embedded teammate · STM #1 (HV_D) | Two dual-channel hoverboard controllers over USART1 and USART2, four measured wheel speeds, local watchdog | Two drill motors and encoders via Cytron MDD10A |
| Embedded teammate · STM #3 (Sensors) | BNO055 over I2C1 on PB8/PB9 at `0x28` | Load cells, pH and servos |
| Embedded teammate · STM #2 (Steering) | Deferred if steering can be mechanically secured straight | Four steering motors and encoders |
| Jetson and GUI team | micro-ROS Agents, manual guard, launch configuration and dashboard | Drill controls and feedback |

The [hardware pin map](../../../../HardWare/planning/master_pinouts_and_interfaces.md) assigns drive and drill to STM #1. Keep drill outputs inhibited throughout drive bring-up. Confirm which physical wheels connect to each controller before assigning signs or positions.

## Proposed ROS 2 handoff

| Topic | Type | Publisher → subscriber | Target |
|---|---|---|---|
| `/cmd_vel_manual` | `geometry_msgs/msg/Twist` | GUI → Jetson guard | 20 Hz |
| `/drive/cmd_vel` | `geometry_msgs/msg/Twist` | Jetson guard → STM #1 | 20 Hz |
| `/drive/enable` | `std_msgs/msg/Bool` | Jetson guard → STM #1 | 20 Hz |
| `/joint_states` | `sensor_msgs/msg/JointState` | STM #1 → GUI | 20 Hz |
| `/drive/status` | `std_msgs/msg/UInt32` | STM #1 → Jetson | 5 Hz |
| `/imu/data` | `sensor_msgs/msg/Imu` | STM #3 → GUI | 50 Hz |

- Use forward `linear.x` in m/s and yaw `angular.z` in rad/s. STM #1 mixes wheel commands using measured track width and wheel radius.
- Send measured joint velocities in rad/s for `front_left_wheel_joint`, `front_right_wheel_joint`, `rear_left_wheel_joint` and `rear_right_wheel_joint`. The GUI converts to RPM.
- Agree on status bits, QoS, timestamps, command expiry and how GUI arming reaches the guard before connecting motors. Zero velocity alone does not establish authorization.
- Require fresh commands and enable at STM #1. Start disarmed, stop both controllers on link failure and require explicit rearming after recovery.

## Work in parallel

### 1. Jetson and GUI team

- [ ] Confirm the Jetson ROS 2 distribution and matching micro-ROS Agent version. Use separate USB CDC Agents for `/dev/rover_drive` and `/dev/rover_sensors` with stable device names.
- [ ] Add `hardware_manual.launch.py` alongside the [existing manual launch](../launch/gui_teleop.launch.py). Exclude Gazebo, simulation time and autonomous publishers.
- [ ] Adapt the [manual guard](../scripts/teleop_guard.py) for hardware limits, enable handling and stale inputs. Make it the sole publisher of guarded drive commands.
- [ ] Set the hardware GUI to publish only to `/cmd_vel_manual` and select **Joint states** for RPM. Check saved settings for a direct `/cmd_vel` override.
- [ ] In an isolated ROS domain, use mock wheel and IMU publishers to check the dashboard, command limits, key release, disarming and timeout behavior.

### 2. Embedded teammate

- [ ] Identify both hoverboard MCU and PCB revisions. Confirm [USART firmware compatibility](https://github.com/EFeru/hoverboard-firmware-hack-FOC/wiki/Variant-USART), signal levels and connector pinouts. Leave sideboard 15 V disconnected.
- [ ] With wheels elevated, validate one controller first, then both. Record each channel's wheel, direction and measured RPM against an independent reference.
- [ ] Bring up STM #1 over USB CDC with local command expiry and controller feedback monitoring independent of the micro-ROS executor.
- [ ] Bring up STM #3 independently. Verify BNO055 mounting axes, calibration, quaternion, angular velocity in rad/s and acceleration in m/s².

### 3. Joint deployment checks

- [ ] With propulsion inhibited, remove mock publishers, verify topic ownership, confirm both Agents reconnect disarmed and check the independent emergency stop.
- [ ] With wheels elevated, verify forward, reverse, turning, release and four independent RPM readings. Rotate the IMU to confirm live orientation.
- [ ] Exercise GUI, network, Agent, USB and individual controller loss on a controlled fixture. Record actual stopping times and verify no automatic restart.
- [ ] Proceed to a supervised low-speed ground trial only with verified steering alignment, electrical protection, independent stopping and approved operating limits. Record stopping distance and telemetry using [system test guide sections H and I](../../../../SYSTEM_TEST_GUIDE.md).

### 4. After first drive

- [ ] Extend STM #1 with two drill PWM/direction channels and quadrature encoder feedback. Agree on drill commands, feedback and independent arming with the embedded teammate.
- [ ] Validate drill interlocks on a guarded fixture and confirm drive timing and watchdogs remain effective.

## Schedule estimate

Allow **4–6 working days** for first deployment if the controllers are compatible, the Jetson environment is ready and both teams work in parallel. Allow another **1–2 days** for initial drill integration. Revisit the estimate once the first controller returns measured RPM and the first Agent connects.
