# FastDeploy — laptop manual drive

Use the existing Jazzy GUI image with **Simulation** or **Physical rover**. Physical is a bench session for the four drive wheels. The [read-only supervisor](../../Supervisor/doc/README.md) starts automatically. No mock, Nav2, steering or drill runs in this path. The operator reported all four motors turning from the GUI. Direction and stopping checks remain separate.

## Start a session

Run on the laptop desktop with Docker access and the existing `autonomous27:gui`, `autonomous27:jazzy` and `microros/micro-ros-agent:jazzy` images. Close terminal command publishers first. Keep all wheels secured clear of the ground, maintain clearance and provide an independent emergency power stop. KEY and GUI stop are software controls.

```bash
cd ~/Desktop/PROJECTS/SHAKHR/Autonmous-27/Autonmous_Ws
bash scripts/launch_rover.sh
```

1. Choose **Simulation** for the existing Gazebo teleop session on domain 174, or **Physical rover** for the USB dashboard on domain 0. Close and relaunch to switch.
2. For physical operation, connect the Black Pill via USB-C and click **CONNECT DRIVE**. The host starts the serial Agent or borrows a matching running `rover_drive_agent`. No motor commands are needed to see feedback.
3. Check **Supervisor · Drive OK** in the footer, **Drive live**, **STM DISARMED** and four stopped wheels under **Motors**. Check **Sensors → Drive Encoders** for ticks. Check supply voltages separately.
4. Return to **Drive**. Speed starts at **10%** (20 RPM). Arm with the controls released. Wait for **STM ARMED** before briefly holding W with all wheels elevated. Release and verify each wheel's direction and stop. The positive RPM convention still needs confirmation on the mounted rover.
5. Disarm after the check. **Space**, **Esc** or **E-STOP** latches a software stop. Resetting the latch does not arm.

### Physical controls

| Input | Effect |
|---|---|
| W / S | All four wheels forward / reverse |
| A / D | Skid steer left / right. At rest the two sides turn in opposite directions. |
| Speed slider | 0–100% of 200 RPM. Zero requests zero RPM and leaves the arm state unchanged. |
| T / G | Increase / decrease speed by five percentage points per press with keyboard controls enabled. |
| Leave Drive | Command immediate zero and stay armed. Focus loss and minimize do the same. Press a direction again after returning. |

The slider selects a target. Full scale matches the STM command mapping, and actual loaded speed remains unverified. Commands ramp up at 100 RPM/s and down at 400 RPM/s. Release from full scale takes about 0.5 s to command zero. Physical stopping time can differ. Reversal waits for a fresh zero RPM reading per wheel. Disarm, faults and E-STOP bypass the ramp. Mixed commands stay within the selected limit. Use CSV recording to capture readings during motion. The physical PS4 page monitors input only.

**Map** and **Modules** monitor existing perception, SLAM, planning and control topics. Waypoint edits stay local. **Camera & ROS** exposes camera and telemetry settings. Reconnect to apply topic changes. The read-only observer runs separately from the drive worker and does not start autonomy, send goals or publish drive commands.

## What Connect starts

The desktop [session manager](../../scripts/deployment/drive_session.py) owns a private socket for this GUI instance. It opens the mapped serial device only on Connect. Disconnect and exit stop only the Agent this session created. A borrowed Agent remains running. If a manually launched Agent lost its serial connection, close that Agent in its own terminal before reconnecting. The GUI never mounts the Docker socket.

The three STM indicators track fresh ROS feedback from the expected clients in [boards.json](../../Supervisor/rover_supervisor/boards.json). Steering and Sensors are not configured yet. Connect starts only the drive Agent.

The drive board defaults to the previously observed USB serial `366735643133`. On a replacement board, identify its unique symlink with `ls -l /dev/serial/by-id/` and set `ROVER_DRIVE_DEVICE` to that full path before launching. Avoid selecting by port order when multiple boards are connected.

The [manual bridge](../../scripts/deployment/blackpill_bridge.py) runs on the GUI ROS worker as `/manual_drive_bridge`. It receives local requests and reports acknowledged state. The existing simulation guard stays on the Gazebo path.

| Topic | Direction at STM #1 | Payload |
|---|---|---|
| `/drive/arm` | Input, reliable | `std_msgs/msg/Bool` false resets, true requests ARM |
| `/wheel_cmd` | Input, best effort | `std_msgs/msg/Float32MultiArray` FL, FR, RL, RR in RPM at about 50 Hz while armed |
| `/wheel_state` | Output, best effort | `std_msgs/msg/Float32MultiArray` 24 fields at about 10 Hz (legacy 23 accepted) |
| `/DrillHub` | Input, best effort | `std_msgs/msg/Int16` signed lift duty from −100 to +100 |
| `/DrillOgar` | Input, best effort | `std_msgs/msg/Bool` full duty or off |
| `/HubEncoder` | Output, best effort | `std_msgs/msg/Int32` signed lift counts since boot at 10 Hz |

Use the combined `/T_DBlackPill` firmware with front UART on PA9/PA10. ARM checks all six endpoints. In **Drill**, keep wheels stationary and hold I/K for up/down or J for the auger. Release to stop. The bridge streams neutral when idle. A fresh encoder is required for drill motion. Counts do not enforce travel limits.

Feedback uses indices 0–3 RPM, 4–5 volts, 6–9 errors, 10–11 online, 12–13 °C, 14–17 Hall ticks, 18–21 amperes and 22 ARM acknowledgment and 23 peak command gap in milliseconds at the STM. The peak resets on ARM, excludes the wait for the first command and includes silence at disarm. Update the GUI, bridge and supervisor before flashing the 24-field firmware. Older firmware lacks the gap measurement. Motors shows measured RPM. Sensors shows RPM and ticks. Controller faults and the STM arm acknowledgment remain visible in the header.

An operator ARM click requests false, waits for fresh disarmed feedback, then requests true once. Only hardware acknowledgment enables movement. Idle while armed sends zero RPM. Releasing the controls requests zero. The firmware allows five seconds to the first packet and disarms after 200 ms without subsequent commands. No continuous ARM heartbeat is required by this firmware.

## Bench acceptance checklist

- [ ] Verify simulation starts without requesting a hardware Agent. Verify missing USB, an incompatible Agent or conflicting publishers cannot enable drive.
- [ ] Verify the GUI starts disarmed, accepts both feedback formats and shows measured RPM independently of the speed limit. Confirm KEY and rejected ARM leave controls inhibited.
- [ ] Confirm each wheel’s mapping, direction and release on the elevated rover before ground operation. Check continued motion beyond 2.5 seconds while held, zero feedback before reversal and the STM peak gap against the 200 ms watchdog.
- [ ] Verify tab changes and focus loss command zero without disarming or resuming automatically. Confirm invalid feedback, lost Agent, stale UI or feedback (300 ms), E-STOP and reconnect require a new ARM action. Confirm actual time to rest using the [system test guide](../../../../SYSTEM_TEST_GUIDE.md).
- [ ] Keep ground operation pending independent stopping checks, measured geometry, verified steering, direction and operating limits.

## Next boards and supervisor

Follow the [hardware pin map](../../../../HardWare/planning/master_pinouts_and_interfaces.md). Add STM #3 for BNO055 and STM #2 for steering with independent USB identities, Agent names and node names. The drill stays on STM #1. Move authorization into the [supervisor](../../Supervisor/doc/README.md) before sharing control with navigation. Keep one writer for the STM drive topics.
