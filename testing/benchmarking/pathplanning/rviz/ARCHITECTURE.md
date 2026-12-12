# Navigation experiments / rviz

RViz presets select a fixed frame, message subscriptions and display policies. A blank view can indicate missing transforms or incompatible QoS.

Scenario runners and probes record path, action and velocity evidence. Reports summarize independent geometric checks.

## Contents

[live_path_tracking.rviz](live_path_tracking.rviz)

## Integration limits

An action result does not capture out-of-bounds footprints or stopping after a dropout.

## Review step

Re-score with the current footprint and retain rejected trajectories.

[System architecture](../../../../ARCHITECTURE.md)
