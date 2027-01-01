# Laptop simulation

From `Autonmous_Ws` on the laptop, with the [desktop image](../../docker/README.md) available, use two terminals.

1. Start `./scripts/launch_rover.sh simulation` and wait for Gazebo and the supervisor.
2. Open `../../GUI/launch_gui.sh local-simulation` in the other terminal.
3. Check live odometry and the disarmed state. Select Manual for driving.
4. Disarm and close the GUI when finished.
5. Run `./scripts/launch_rover.sh stop simulation`.

## Articulated rover on the laptop

The backend uses domain 175 and [final_world_R&A.world](../../worlds/worlds/final_world_R&A.world). Use `--world empty_with_sensors.sdf` for a blank sensor environment. The GUI reads the active world at connection time. A missing map preview leaves manual control available. Legacy `--profile` sessions use a separate combined launcher.

## Independent wheel controls

Manual mode allows coordinated body velocity or individual wheels. Q/E/Z/C select FL/FR/RL/RR. Use the arrows to change steering. The Wheels tab requires hold to apply. The supervisor forwards only fresh valid wheel targets alongside neutral body input. No USB board is used.

In **Modules → System**, start Mapping, Perception or Full autonomy as needed. A preset never arms the rover. Wait for the actual map and sensors before selecting Autonomous. The offline image cannot make navigation ready.

## Simulation · inside Docker

The launchers live in `scripts/simulation/`. Links at their previous paths keep older commands and Docker aliases working.

| Command | Purpose |
|---|---|
| `bash scripts/simulation/launch_world_and_rover.sh` | Mars Yard and MarsRover1 with TF left to SLAM. No world prompt. |
| `bash scripts/simulation/launch_world_and_rover.sh --mode test` | Empty sensor world with standalone GUI and manual guard. Run alone. |
| `bash scripts/simulation/launch_world_and_rover.sh --mode validate` | Empty sensor world with standalone TF. Supports `--steering independent`. |
| `bash scripts/simulation/launch_slam.sh --mode prod --use-sim-time true` | SLAM against live Gazebo sensors. |
| `bash scripts/simulation/launch_perception.sh --mode prod --use-sim-time true` | Perception against Gazebo images. |
| `bash scripts/simulation/launch_planning.sh --mode prod --use-sim-time true` | Navigation once map, transforms, odometry and obstacle data are ready. |
| `bash scripts/simulation/launch_system.sh full` | Separate integrated validation session in the empty fixture. See [profiles](../../testing/validation_bringup/README.md). |

The combined launcher replaces launch_sim, separate world and spawn wrappers, and the testing launcher. Stop sessions with Ctrl+C. Avoid starting the same module from both the GUI and terminal. Until arbitration is implemented, never run the manual guard alongside Nav2 in the same domain.
