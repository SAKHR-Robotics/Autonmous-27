# Marker data contracts / msg

ROS interface definitions generate typed bindings shared across producer and consumer packages.

Message pairs distinguish 2D detections, 3D observations, raw poses, tracks, map entries and action targets. Consumers must select the stage matching their frame and quality requirements.

## Contents

[Marker3DDetection.msg](Marker3DDetection.msg) · [Marker3DDetectionArray.msg](Marker3DDetectionArray.msg) · [MarkerActionTarget.msg](MarkerActionTarget.msg) · [MarkerActionTargetArray.msg](MarkerActionTargetArray.msg) · [MarkerDetection.msg](MarkerDetection.msg) · [MarkerDetectionArray.msg](MarkerDetectionArray.msg) · [MarkerMap.msg](MarkerMap.msg) · [MarkerMapEntry.msg](MarkerMapEntry.msg) · [MarkerPose.msg](MarkerPose.msg) · [MarkerPoseArray.msg](MarkerPoseArray.msg) · [MarkerTrackedPose.msg](MarkerTrackedPose.msg) · [MarkerTrackedPoseArray.msg](MarkerTrackedPoseArray.msg)

## Integration limits

A tracked observation may persist beyond the last visible frame. Reading position alone discards validity information.

## Review step

Check timestamps, IDs and quality flags before comparing tracks with action targets. Rebuild dependents after schema changes.

[System architecture](../../../ARCHITECTURE.md)
