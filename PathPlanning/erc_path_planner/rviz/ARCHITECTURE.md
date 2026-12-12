# Planning and control / rviz

RViz presets select a fixed frame, message subscriptions and display policies. A blank view can indicate missing transforms or incompatible QoS.

The C++ bridge samples boxes at 0.05 m spacing into /bridge/pointcloud. Both costmaps mark from this cloud and clear with measured depth. The bounded Smac wrapper checks the rotated footprint against map limits. Behavior trees coordinate replanning and recovery.

## Contents

[nav2_default_view.rviz](nav2_default_view.rviz)

## Integration limits

Boundary rejection does not check every physical collision. The 1.12 x 0.84 m configured rectangle and 0.8 m turn radius require verification against the selected drive mode.

## Review step

Verify planner activation and map coverage. Compare /plan, /local_costmap/published_footprint, /cmd_vel_nav and /cmd_vel. Test removal with real depth rays.

[System architecture](../../../ARCHITECTURE.md)
