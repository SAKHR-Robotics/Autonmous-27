# Rover supervisor specification

## Supervised Gazebo operation

From Autonmous_Ws run `bash scripts/launch_rover.sh` and choose **Simulation · Gazebo**. To skip the selector run `bash Control/scripts/run_gui_docker.sh --profile supervised-sim`. This session uses domain 175, Gazebo time and the locked steering model. The desktop starts SLAM, terrain perception, the obstacle bridge, Nav2 with autostart disabled, the [simulation supervisor](../rover_supervisor/simulation.py) and the GUI. It opens no STM connections. The old manual simulator on 174 and USB on 0 still use the observer described below.

1. Wait for **DISARMED** and an enabled ARM button. The status line explains missing inputs.
2. Select **Manual** and arm with controls released. Use the Drive tab. Leaving Drive clears manual input.
3. Select **Autonomous**. The supervisor sends zero, waits for fresh stationary odometry and checks the map, filtered odometry, obstacle cloud and map-to-base transform. It starts or resumes the Nav2 group and checks each managed node.
4. Arm again. In **AUTO READY**, send a map goal or choose **Run Queue**. The supervisor snapshots the queue, sends one NavigateToPose action at a time and reports progress. Only a successful result followed by a confirmed stop advances the queue.
5. Select **Manual**, cancel or disarm to inhibit velocity immediately, cancel the current action, pause Nav2 and wait for a confirmed stop. Completion also returns to disarmed Manual. Faults and E-STOP require reset, then a new ARM. Restart the simulation if lifecycle or action state cannot be confirmed.

### Simulation interfaces

| Channel | Owner and behavior |
|---|---|
| `/control/request` | GUI sends ordered JSON String requests for manual, autonomous, arm, disarm, mission, cancel, estop or reset. A mission carries map-frame [x metres, y metres, yaw radians] triples. Enabling requests carry the current supervisor session, transition number, operator ID and same-host monotonic timestamp. |
| `/control/heartbeat` | The GUI worker sends the operator ID while the input loop and supervisor reports are fresh. Loss for 500 ms inhibits movement. |
| `/control/state` | The supervisor reports the acknowledged mode, phase, readiness, reason, Nav2 lifecycle, waypoint and remaining distance at about 10 Hz. |
| `/cmd_vel_manual`, `/cmd_vel_auto` | The dashboard and navigation guard supply independent Twist inputs. Only the supervisor publishes `/cmd_vel` at 20 Hz. Limits are 0.5 m/s and 1 rad/s. Commands expire after 300 ms. |
| `/lifecycle_manager_pathplanning/manage_nodes`, `/navigate_to_pose` | [Nav2 integration](../rover_supervisor/navigation.py) uses asynchronous STARTUP, PAUSE and RESUME operations and tracks action acceptance, feedback, cancellation and terminal results. |

This profile uses local same-host time and an ordered request topic. The proposed Jetson services below remain separate deployment work. The simulation does not commission physical control. Live acceptance is pending.

## Stage 0 · automatic observer

Start the GUI with `bash scripts/launch_rover.sh` and choose either physical view. The standalone domain 174 simulator remains available with `bash Control/scripts/run_gui_docker.sh --profile gazebo-teleop`. The [GUI session](../rover_supervisor/gui_session.py) opens inside the existing container on the selected domain. It listens to `/supervisor/state` independently of the drive and camera links. After one second of discovery with no publisher it starts the [supervisor node](../rover_supervisor/node.py). If a publisher is already present, the GUI follows its status and flags conflicting or incompatible reports.

### Physical session

1. Choose **Physical rover**. The footer should show **Supervisor · Starting** and then **Waiting for drive** on domain 0.
2. Wait for the automatic connection and stay disarmed. Expect **Drive OK** once feedback and command endpoints are valid.
3. Hover over the badge or open **Sensors → ROS Diagnostics** for board health, measured motion, ARM acknowledgment and endpoint warnings.
4. Disconnect while disarmed. The supervisor keeps listening for a reconnect. Closing the dashboard stops the GUI-owned session and leaves an external supervisor running.

**No status** means no initial report in six seconds or a gap of 1.5 seconds after reception. **Offline** indicates the session process exited. The existing manual controls and startup of the USB Agent are independent of this observer. See [FastDeploy](../../Control/docs/FastDeploy.md).

### Standalone operation

Use `bash scripts/launch_supervisor.sh physical` or `bash scripts/launch_supervisor.sh simulation` for independent diagnostics without a dashboard. Starting a second supervisor while the dashboard already owns one can cause a conflict. For a sourced development workspace, use `ros2 run rover_supervisor supervisor --ros-args -p environment:=physical` after `colcon build --symlink-install --packages-select rover_supervisor` and sourcing the overlay.

### Status contract

The node publishes reliable `std_msgs/msg/String` JSON on `/supervisor/state` at 10 Hz and logs changes. A listener can run `ROS_DOMAIN_ID=0 ros2 topic echo /supervisor/state --once --field data` in a sourced ROS terminal. Treat missing or expired status as unknown. No status field grants permission to move.

- `boards.drive` tracks the single expected `/T_DBlackPill` publisher, 23 finite values plus an optional nonnegative STM peak command gap in ms, ARM acknowledgment, both controller links, per-wheel faults and zero measured RPM. The 300 ms expiry uses monotonic receipt time. Missing ARM information means unknown.
- `graph_issues` reports missing or competing command endpoints. The observer queries graph metadata for `/drive/arm`, `/wheel_cmd`, `/DrillHub` and `/DrillOgar`. Subscribing to any of these would break the bridge's ownership check.
- `drive_link_ok` combines valid, fresh drive feedback and the expected endpoints. It cannot verify a physical stop, operator heartbeat, battery safety or USB identity.

### Adding a board

Edit [boards.json](../rover_supervisor/boards.json) after the embedded team confirms each interface. Drive is STM #1. Steering (STM #2) and sensors (STM #3) start disabled. Give each board a unique expected Agent name, absolute client node name and dedicated feedback topic. Supply the ROS message type and a positive timeout in seconds, then enable that entry and restart the observer. The message package must be installed in the image.

The registry describes expectations. The observer detects client traffic, not the USB cable or Agent process itself. Extra boards report freshness independently and cannot block today's manual path. Each future host-managed Agent needs its own stable USB by-id mapping. The existing drive session still starts and stops only its own Agent.

### Simulation preview

For standalone Gazebo teleop, the observer uses domain 174, opens no hardware subscriptions and observes `/cmd_vel_manual` by default. In a sourced ROS terminal, change the observed source with

```bash
ROS_DOMAIN_ID=174 ros2 service call /supervisor/preview_auto std_srvs/srv/SetBool "{data: true}"
```

Use `false` to return to manual observation. Switching clears the previous sample. The preview waits for a fresh selected input, reports conflicts or expiry, and never falls back. Autonomous preview expects the future guarded `/cmd_vel_auto` stream. The raw Nav2 `/cmd_vel_nav` stream does not qualify. An offline autonomous source is expected in standalone Gazebo. The service changes only the observer and leaves the simulation guard in charge.

## First remote milestone

Follow the [Jetson manual commissioning plan](../../General_Docs/4-Hardware/README.md#jetson-migration) before sharing autonomous motion authority. Keep the observer read-only. The Jetson must reject stale or replayed inputs, invalidate lost operator sessions and require a deliberate new ARM. The laptop and Jetson have different monotonic clock origins. A heartbeat alone cannot keep a wheel target active.

## Proposed Jetson control authority

Validate the simulation handover and lifecycle checks before moving control to the Jetson. The service contracts below are deployment proposals.

## Handoff from the laptop bench

The current physical GUI owns a single [manual bridge](../../scripts/deployment/blackpill_bridge.py) on its ROS worker thread. The host starts the drive Agent on demand. Keep this boundary when migrating to the Jetson. Replace local button requests with supervisor-approved requests and a monitored operator heartbeat. The bridge remains the only publisher of `/drive/arm`, `/wheel_cmd`, `/DrillHub` and `/DrillOgar`. Confirm authorization from `/wheel_state[22]` and require deliberate rearming after faults. Move USB management to the Jetson with separate device identities and independent readiness for drive, steering and sensors. These are future changes.

## Ownership and deployment boundary

ROS launch starts processes. One Jetson supervisor decides who can move the rover and when navigation is active. Control translates approved motion for the configured backend. The GUI requests changes and displays acknowledged state. Embedded watchdogs and the independent physical stop remain effective without ROS.

```mermaid
flowchart LR
    GUI -->|/cmd_vel_manual| S[Supervisor]
    GUI -->|mode, arm, stop, heartbeat| S
    S -->|/control/state| GUI
    S -->|lifecycle and goals| Nav2
    Nav2 --> Guard[Navigation guard]
    Guard -->|/cmd_vel_auto| S
    S -->|/cmd_vel| B{Launch profile}
    B -->|sim| Gazebo
    B -->|hardware| C[Drive controller]
    C --> Agent[USB micro-ROS Agent]
    Agent --> HV[Drive Black Pill]
    HV -->|USART1| A[Controller 1]
    HV -->|USART2| D[Controller 2]
```

Select the environment at startup. Simulation uses Gazebo time, simulated sensors and no motor USB access. Preview also computes wheel targets on an isolated preview topic. Hardware uses wall time, real measurements and dedicated USB CDC Agents. STM #1 handles drive, STM #2 steering and STM #3 sensors. Steering and drill control are outside the first drive.

**Current drive contract.** FastDeploy uses explicit ARM, four signed RPM targets and acknowledged feedback. The integrated proposal below still needs an adapter for that contract. Never run two authorities on the same drive output.

## Responsibilities by delivery stage

| ID | Responsibility | Required behavior |
|---|---|---|
| 01 | Mode management | Report confirmed state and reject invalid transitions. |
| 02 | Command ownership | Forward only the active source. Ignore inactive input even if newer. |
| 03 | Handover | Block motion, clear old input and require fresh commands after switching. |
| 04 | Arming | Start disarmed and require explicit authorization after recovery. |
| 05 | Emergency stop | Latch from any state. Reset returns to disarmed. |
| 06 | Command watchdog | Reject stale, nonfinite and unsupported movement. Never fall back to the other source. |
| 07 | Operator link | Monitor GUI heartbeat and acknowledge mode requests. |
| 08 | Environment | Report the fixed backend and reject runtime backend changes. |
| 09 | Node lifecycle | Start, pause and resume the Nav2 group through its existing lifecycle manager. |
| 10 | Readiness | Verify required inputs continuously and report missing dependencies. |
| 11 | Navigation | Own goal acceptance, progress, completion and cancellation. |
| 12 | Localization | Monitor filtered odometry, map availability and map-to-base transforms. |
| 13 | Perception | Require current obstacle data for autonomous operation. |
| 14 | Fault handling | Block affected modes, record reasons and require recovery acknowledgement. |
| 15 | Hardware health | Monitor drive feedback, controller faults and both UART links. |
| 16 | Communication | Detect Agent, USB and operator loss independently. |
| 17 | Motion limits | Enforce commissioned velocity and yaw limits before forwarding. |
| 18 | Shutdown | Inhibit motion before cancelling goals and stopping managed nodes. |
| 19 | Power | Later enforce battery limits using validated telemetry. |
| 20 | Missions | Later sequence waypoints using action results. |
| 21 | Payloads | Later coordinate independent arm, steering, science and drill permissions. |
| 22 | Resources | Later track CPU, GPU and memory pressure and shed optional workloads. |
| 23 | Recovery | Later supervise bounded restarts without automatic rearming. |
| 24 | Events | Log transitions, faults and rejected requests from the first supervisor release. |
| 25 | Competition | Later support approved mission-specific link policies. |

Implement 01–08 and 24 together for simulation, 09–14 for navigation integration and 15–18 before supervised hardware. Defer the rest.

## State transitions and lifecycle

```mermaid
stateDiagram-v2
    [*] --> INITIALIZING
    INITIALIZING --> DISARMED : core ready
    DISARMED --> MANUAL : selected, neutral and armed
    DISARMED --> PREPARING_AUTO : auto requested
    PREPARING_AUTO --> AUTONOMOUS : ready, armed and goal accepted
    PREPARING_AUTO --> DISARMED : cancelled or timed out
    AUTONOMOUS --> STOPPING : takeover or goal ended
    MANUAL --> STOPPING : disarm or mode change
    STOPPING --> DISARMED : stationary and handover complete
    FAULT --> DISARMED : healthy and acknowledged
    ESTOP --> DISARMED : stop cleared and reset
```

From every state, emergency stop overrides faults and critical faults override movement. All states except armed MANUAL and AUTONOMOUS inhibit motion. A missing stop confirmation keeps movement inhibited.

| Group | Integrated manual | Autonomous |
|---|---|---|
| Supervisor, drive feedback, operator monitoring | Active | Active |
| Localization, mapping, obstacle perception | Keep warm if installed | Required |
| Planner, controller, behavior server, smoother, BT navigator | Inactive | Active |
| GUI direction buttons | Enabled when armed | Disabled |
| Emergency stop and disarm | Available | Available |

Start Nav2 with autostart disabled. Use STARTUP on first activation, PAUSE on exit and RESUME on subsequent activation. Keep a saved-map server separate if needed during manual driving. The standalone navigation guard is outside lifecycle management. Remap its output to /cmd_vel_auto and gate it independently.

```mermaid
sequenceDiagram
    participant G as GUI
    participant S as Supervisor
    participant N as Nav2
    participant D as Drive
    S->>D: Inhibit at startup
    G->>S: Select manual, neutral, arm
    S->>D: Forward fresh manual input
    G->>S: Request autonomy
    S->>D: Stop and confirm stationary
    S->>N: Activate after input checks
    G->>S: Arm and start a new goal
    S->>N: Submit goal
    S->>D: Forward guarded autonomous input
    G->>S: Manual takeover
    S->>D: Block immediately and command stop
    S->>N: Cancel goal and pause
    S->>G: Disarmed after stop and cancellation confirmed
    G->>S: Emergency stop from any state
    S->>D: Inhibit and latch
```

## Proposed ROS 2 interfaces and fault behavior

| Interface | Contract |
|---|---|
| /cmd_vel_manual, /cmd_vel_auto | geometry_msgs/Twist, forward m/s and yaw rad/s. Keep latest only, volatile. |
| /cmd_vel | Sole integrated publisher is the supervisor. Publish zero on expired input. |
| /control/set_mode, /control/arm | Mode request with accepted flag and reason, and SetBool for arm/disarm. |
| /control/estop, /control/reset_estop | Trigger services. Reset requires the stop condition to clear. |
| /control/heartbeat | GUI heartbeat at 10 Hz independent of movement. |
| /control/state | Reliable status at 10 Hz with environment, mode, source, armed, readiness and blocking reason. |
| /drive/command, /drive/feedback | Later wheel-based option only. Sequence, enable, stop and four signed RPM targets at 50 Hz. Measured RPM, acknowledged sequence, controller health and faults at 20 Hz. |
| /drive/preview_command | Preview only. No Agent or physical output. |

Use a steady clock for watchdogs, including paused simulation. Proposed initial limits are 300 ms without a fresh movement command, 500 ms without GUI heartbeat and 200 ms without an embedded drive refresh. Validate actual stop timing on hardware. Never refresh an expired nonzero target.

- On GUI loss stop, cancel the mission and require rearming. Losing an unused gamepad during autonomy does not transfer control.
- On Nav2, localization or perception loss during autonomy stop and cancel. Require fresh readiness before a new mission.
- On drive feedback, USB or either controller loss inhibit both sides. Local expiry must work if the supervisor dies.
- On emergency stop inhibit first, then cancel navigation. Reconnect and reset never resume a previous goal.

## Acceptance scenarios

Check simultaneous publishers, stale commands, held controls during takeover and failed cancellation. Confirm a paused simulator cannot preserve motion authorization. Check missing transforms, controller disconnects, GUI loss, restart while armed and independent stop operation. Verify no hardware messages in simulation. Record observed timing before approving hardware use.

[Launchers](../../scripts/README.md) · [Operator GUI](../../../../GUI/README.md)
