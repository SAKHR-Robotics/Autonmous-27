# FastDeploy — laptop manual drive

Use the existing Jazzy GUI image with **Simulation** or **Physical rover**. Physical is a bench session for the four drive wheels. No mock, Nav2, steering, drill or supervisor runs in this path. The operator reported all four motors turning from the GUI. Direction and stopping checks remain separate.

## Start a session

Run on the laptop desktop with Docker access and the existing `autonomous27:gui`, `autonomous27:jazzy` and `microros/micro-ros-agent:jazzy` images. Close terminal command publishers first. Keep all wheels secured clear of the ground, maintain clearance and provide an independent emergency power stop. KEY and GUI stop are software controls.

```bash
cd ~/Desktop/PROJECTS/SHAKHR/Autonmous-27/Autonmous_Ws
bash scripts/launch_rover.sh
```

1. Choose **Simulation** for the existing Gazebo teleop session on domain 174, or **Physical rover** for the USB dashboard on domain 0. Close and relaunch to switch.
2. For physical operation, connect the Black Pill via USB-C and click **CONNECT DRIVE**. The host starts the serial Agent or borrows a matching running `rover_drive_agent`. No motor commands are needed to see feedback.
3. Wait for fresh feedback. Check **Drive live**, **STM DISARMED**, no fault message and four stopped wheels. Use **Wheel RPM** and **Encoder ticks** to switch each reading on or off beside all four wheels. A dash means the reading is unavailable. Check supply voltages separately. Do not rely on ROS topic discovery alone.
4. Confirm direction individually. Start with **Front left**, **1 RPM** and **Forward (W)** set to **Positive RPM**. Press **ARM** with controls released. Wait for **STM ARMED**. Briefly hold W or the forward pad, release and compare the speed limit with measured RPM and check ticks. Use DISARM before changing wheel, speed or sign. A small target may be below the motor deadband.
5. Repeat for FR, RL and RR. Select **All wheels** only if all four signs agree. W/S drive, A/D or Q/E request differential turning. **Space**, **Esc** or **E-STOP** latches a software stop. Resetting the latch does not arm.

The keyboard and on-screen pad use a 1–10 RPM target limit. The initial sign is provisional. The single sign selector reverses every channel. If signs differ, stay in individual mode until the mapping is corrected. Physical joystick input is disabled. There is no wheel-radius conversion or autonomous command input in this bench version.

## What Connect starts

The desktop [session manager](../../scripts/deployment/drive_session.py) owns a private socket for this GUI instance. It opens the mapped serial device only on Connect. Disconnect and exit stop only the Agent this session created. A borrowed Agent remains running. If a manually launched Agent lost its serial connection, close that Agent in its own terminal before reconnecting. The GUI never mounts the Docker socket.

The drive board defaults to the previously observed USB serial `366735643133`. On a replacement board, identify its unique symlink with `ls -l /dev/serial/by-id/` and set `ROVER_DRIVE_DEVICE` to that full path before launching. Avoid selecting by port order when multiple boards are connected.

The [manual bridge](../../scripts/deployment/blackpill_bridge.py) runs on the GUI ROS worker as `/manual_drive_bridge`. It receives local requests and reports acknowledged state. The existing simulation guard stays on the Gazebo path.

| Topic | Direction at STM #1 | Payload |
|---|---|---|
| `/drive/arm` | Input, reliable | `std_msgs/msg/Bool` false resets, true requests ARM |
| `/wheel_cmd` | Input, best effort | `std_msgs/msg/Float32MultiArray` FL, FR, RL, RR in RPM at about 20 Hz while armed |
| `/wheel_state` | Output, best effort | `std_msgs/msg/Float32MultiArray` 23 fields at about 10 Hz |

Feedback uses indices 0–3 RPM, 4–5 volts, 6–9 errors, 10–11 online, 12–13 °C, 14–17 Hall ticks, 18–21 amperes and 22 ARM acknowledgment. The drive view shows measured RPM and ticks. Controller faults and the STM arm acknowledgment remain visible even when both readings are hidden.

An operator ARM click requests false, waits for fresh disarmed feedback, then requests true once. Only hardware acknowledgment enables movement. Idle while armed sends zero RPM. Releasing the controls requests zero. The firmware allows five seconds to the first packet and disarms after 200 ms without subsequent commands. No continuous ARM heartbeat is required by this firmware.

## Bench acceptance checklist

- [ ] Verify simulation starts without requesting a hardware Agent. Verify missing USB, an incompatible Agent or conflicting publishers cannot enable drive.
- [ ] Verify the GUI starts disarmed, accepts 23-field feedback and shows measured RPM independently of the speed limit. Confirm KEY and rejected ARM leave controls inhibited.
- [ ] Confirm individual wheel mapping, direction and release before combined movement. Holding a nonzero command for 2.5 seconds requests a disarm. This software limit does not guarantee a physical stop within three seconds.
- [ ] Verify focus loss, invalid feedback, lost Agent, stale UI or feedback (300 ms), E-STOP and reconnect require a new ARM action. Confirm actual time to rest using the [system test guide](../../../../SYSTEM_TEST_GUIDE.md).
- [ ] Keep ground operation pending independent stopping checks, measured geometry, verified steering, direction and operating limits.

## Next boards and supervisor

Follow the [hardware pin map](../../../../HardWare/planning/master_pinouts_and_interfaces.md). Add STM #3 for BNO055 and STM #2 for steering with independent USB identities, Agent names and node names. The drill stays on STM #1. Move authorization into the [planned supervisor](../../Supervisor/doc/README.md) before sharing control with navigation. Keep one writer for the STM drive topics.
