# Five test sessions

Start in Autonmous_Ws with a sourced ROS 2 Jazzy overlay. Use one session at a time on an unused ROS domain away from hardware. The scripts start no goals.

| Command | Inputs and clock | Inspect in RViz |
|---|---|---|
| `scripts/launch_system.sh rover` | Gazebo time, simulated TF and static map anchor | base_footprint, rover meshes, RGB and depth |
| `scripts/launch_system.sh slam` | Wall time, synthetic wheels and IMU | odom, wheel and EKF arrows. No global map |
| `scripts/launch_system.sh perception` | Wall time, synthetic rocks and marker | base_link, expected geometry, debug images and boxes |
| `scripts/launch_system.sh planning` | Wall time, synthetic map, rover and obstacles | map, costmaps, mock body and footprint. Path requires a goal |
| `scripts/launch_system.sh full` | Gazebo time, EKF and RTAB-Map own TF | map, occupancy, local and global costs, bridge points |

Add `--headless` to skip windows or `--dry-run` to print the invocation. Rover and full default to `empty_with_sensors.sdf`. Select Mars Yard with `--world 'final_world_R&A.world'`. Press Ctrl+C in the launching terminal to end the session.

The full session creates a fresh database in ~/.ros. It waits up to 90 wall seconds for a clock sample, filtered pose, obstacle array, retained map and map-to-body transform. On timeout inspect the last missing input. Activation still requires the Nav2 lifecycle manager to report active nodes. Never run the manual guard alongside navigation.

See [review findings](../../ARCHITECTURE.md). Verify the current planner build before planning or full sessions. For a targeted perception build use `colcon build --symlink-install --packages-up-to perception_test_tools` and source the overlay again.
