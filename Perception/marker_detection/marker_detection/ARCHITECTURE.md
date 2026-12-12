# Marker estimation / marker_detection

This directory groups the marker detection files used by marker estimation.

ArUco corners and calibration support PnP pose estimation. Aligned depth adds range evidence. Tracking stabilizes observations and the action interface checks freshness and transforms into the body frame before publishing /marker_detection/targets.

## Contents

[__init__.py](__init__.py) · [action_target_builder.py](action_target_builder.py) · [aruco_detector.py](aruco_detector.py) · [camera_model.py](camera_model.py) · [depth_processor.py](depth_processor.py) · [detection_validator.py](detection_validator.py) · [diagnostics.py](diagnostics.py) · [frame_transform.py](frame_transform.py) · [image_processor.py](image_processor.py) · [image_quality.py](image_quality.py) · [landmark_adapter.py](landmark_adapter.py) · [marker_action_interface_node.py](marker_action_interface_node.py) · [marker_detection_node.py](marker_detection_node.py) · [marker_map_manager.py](marker_map_manager.py) · [marker_map_node.py](marker_map_node.py) · [marker_tf_broadcaster.py](marker_tf_broadcaster.py) · [pose_estimator.py](pose_estimator.py) · [position_kalman.py](position_kalman.py) · [quality_flags.py](quality_flags.py) · [quaternion_filter.py](quaternion_filter.py) · [sync_buffer.py](sync_buffer.py) · [tracker_manager.py](tracker_manager.py)

## Integration limits

Size or calibration errors bias range. /perception/aruco_pose loses ID and covariance. The native landmark adapter is optional and requires suitable observations.

## Review step

Test a known-size marker at measured range, then occlude it and verify that stale targets become unusable.

[System architecture](../../../ARCHITECTURE.md)
