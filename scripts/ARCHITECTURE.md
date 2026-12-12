# Operator launchers / scripts

Source utilities and entry points support operation outside the core algorithm.

launch_system.sh selects a single supervised profile. ROS launch owns child processes. The full profile waits for the clock, map, filtered odometry, boxes and a connected map to base_link transform before starting Nav2.

## Contents

[README.md](README.md) · [enter_docker.sh](enter_docker.sh) · [enter_gui_docker.sh](enter_gui_docker.sh) · [generate_all_diagrams.py](generate_all_diagrams.py) · [launch_new_gui.sh](launch_new_gui.sh) · [launch_perception.sh](launch_perception.sh) · [launch_planning.sh](launch_planning.sh) · [launch_sim.sh](launch_sim.sh) · [launch_slam.sh](launch_slam.sh) · [launch_system.sh](launch_system.sh) · [launch_world.sh](launch_world.sh) · [run_docker.sh](run_docker.sh) · [run_gui_docker.sh](run_gui_docker.sh) · [spawn_rover.sh](spawn_rover.sh)

## Integration limits

The gate observes initial messages only. It cannot detect subsequent loss or establish localization accuracy. Each full run creates a separate database under ~/.ros.

## Review step

Run --dry-run first, inspect the selected world and domain, then stop with Ctrl+C. Check disk space between long mapping sessions.

[System architecture](../ARCHITECTURE.md)
