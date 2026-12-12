# Marker estimation / launch

Launch descriptions select nodes, topic remaps, clock and optional stages. Check the declared defaults before composing them.

ArUco corners and calibration support PnP pose estimation. Aligned depth adds range evidence. Tracking stabilizes observations and the action interface checks freshness and transforms into the body frame before publishing /marker_detection/targets.

## Contents

[landmark_adapter.launch.py](landmark_adapter.launch.py) · [marker_action_interface.launch.py](marker_action_interface.launch.py) · [marker_branch.launch.py](marker_branch.launch.py) · [marker_detection.launch.py](marker_detection.launch.py) · [marker_mapping.launch.py](marker_mapping.launch.py) · [marker_tf.launch.py](marker_tf.launch.py) · [rviz.launch.py](rviz.launch.py)

## Integration limits

Size or calibration errors bias range. /perception/aruco_pose loses ID and covariance. The native landmark adapter is optional and requires suitable observations.

## Review step

Test a known-size marker at measured range, then occlude it and verify that stale targets become unusable.

[System architecture](../../../ARCHITECTURE.md)
