# Test supervision / validation_bringup

launch_system.sh selects a single supervised profile. ROS launch owns child processes. The full profile waits for the clock, map, filtered odometry, boxes and a connected map to base_link transform before starting Nav2.

## Contents

[README.md](README.md) · [session.launch.py](session.launch.py) · [wait_for_inputs.py](wait_for_inputs.py)

## Integration limits

The gate observes initial messages only. It cannot detect subsequent loss or establish localization accuracy. Each full run creates a separate database under ~/.ros.

## Review step

Run --dry-run first, inspect the selected world and domain, then stop with Ctrl+C. Check disk space between long mapping sessions.

[System architecture](../../ARCHITECTURE.md)
