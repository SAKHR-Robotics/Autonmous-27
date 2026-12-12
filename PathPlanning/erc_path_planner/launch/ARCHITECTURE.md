# Planning and control / launch

Launch descriptions select nodes, topic remaps, clock and optional stages. Check the declared defaults before composing them.

The C++ bridge samples boxes at 0.05 m spacing into /bridge/pointcloud. Both costmaps mark from this cloud and clear with measured depth. The bounded Smac wrapper checks the rotated footprint against map limits. Behavior trees coordinate replanning and recovery.

## Contents

[controller.launch.py](controller.launch.py) · [navigation.launch.py](navigation.launch.py) · [obstacle_bridge.launch.py](obstacle_bridge.launch.py) · [path_planning.launch.py](path_planning.launch.py) · [planner.launch.py](planner.launch.py) · [rviz.launch.py](rviz.launch.py)

## Integration limits

Boundary rejection does not check every physical collision. The 1.12 x 0.84 m configured rectangle and 0.8 m turn radius require verification against the selected drive mode.

## Review step

Verify planner activation and map coverage. Compare /plan, /local_costmap/published_footprint, /cmd_vel_nav and /cmd_vel. Test removal with real depth rays.

[System architecture](../../../ARCHITECTURE.md)
