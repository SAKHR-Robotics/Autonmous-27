# Marker estimation / marker_detection

ArUco corners and calibration support PnP pose estimation. Aligned depth adds range evidence. Tracking stabilizes observations and the action interface checks freshness and transforms into the body frame before publishing /marker_detection/targets.

## Contents

[CMakeLists.txt](CMakeLists.txt) · [README.md](README.md) · [config](config) · [launch](launch) · [marker_detection](marker_detection) · [package.xml](package.xml) · [rviz](rviz) · [scripts](scripts) · [test](test)

## Integration limits

Size or calibration errors bias range. /perception/aruco_pose loses ID and covariance. The native landmark adapter is optional and requires suitable observations.

## Review step

Test a known-size marker at measured range, then occlude it and verify that stale targets become unusable.

[System architecture](../../ARCHITECTURE.md)
