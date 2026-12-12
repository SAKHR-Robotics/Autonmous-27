# Marker estimation / test

Regression cases exercise the package contracts independently of a complete mission. Read fixture inputs before interpreting results.

ArUco corners and calibration support PnP pose estimation. Aligned depth adds range evidence. Tracking stabilizes observations and the action interface checks freshness and transforms into the body frame before publishing /marker_detection/targets.

## Contents

[test_action_freshness.py](test_action_freshness.py) · [test_action_interface_integration.py](test_action_interface_integration.py) · [test_action_target_builder.py](test_action_target_builder.py) · [test_aruco_detector.py](test_aruco_detector.py) · [test_camera_model.py](test_camera_model.py) · [test_depth_processor.py](test_depth_processor.py) · [test_detection_validator.py](test_detection_validator.py) · [test_diagnostics.py](test_diagnostics.py) · [test_frame_transform.py](test_frame_transform.py) · [test_image_processor.py](test_image_processor.py) · [test_image_quality.py](test_image_quality.py) · [test_landmark_adapter.py](test_landmark_adapter.py) · [test_landmark_ros_contract.py](test_landmark_ros_contract.py) · [test_marker_input_health.py](test_marker_input_health.py) · [test_marker_map_composition.py](test_marker_map_composition.py) · [test_marker_map_manager.py](test_marker_map_manager.py) · [test_marker_tf_broadcaster.py](test_marker_tf_broadcaster.py) · [test_pose_estimator.py](test_pose_estimator.py) · [test_position_kalman.py](test_position_kalman.py) · [test_quality_flags.py](test_quality_flags.py) · [test_quaternion_filter.py](test_quaternion_filter.py) · [test_sync_buffer.py](test_sync_buffer.py) · [test_tracking.py](test_tracking.py)

## Integration limits

Size or calibration errors bias range. /perception/aruco_pose loses ID and covariance. The native landmark adapter is optional and requires suitable observations.

## Review step

Test a known-size marker at measured range, then occlude it and verify that stale targets become unusable.

[System architecture](../../../ARCHITECTURE.md)
