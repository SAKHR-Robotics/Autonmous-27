# Marker estimation / config

Parameter files control runtime behavior. Node names must match the YAML keys. Launch overrides take precedence.

ArUco corners and calibration support PnP pose estimation. Aligned depth adds range evidence. Tracking stabilizes observations and the action interface checks freshness and transforms into the body frame before publishing /marker_detection/targets.

## Contents

[landmark_adapter.yaml](landmark_adapter.yaml) · [marker_action_interface.yaml](marker_action_interface.yaml) · [marker_detection.yaml](marker_detection.yaml) · [marker_detection_competition.yaml](marker_detection_competition.yaml) · [marker_mapping.yaml](marker_mapping.yaml) · [marker_tf.yaml](marker_tf.yaml)

## Integration limits

Size or calibration errors bias range. /perception/aruco_pose loses ID and covariance. The native landmark adapter is optional and requires suitable observations.

## Review step

Test a known-size marker at measured range, then occlude it and verify that stale targets become unusable.

[System architecture](../../../ARCHITECTURE.md)
