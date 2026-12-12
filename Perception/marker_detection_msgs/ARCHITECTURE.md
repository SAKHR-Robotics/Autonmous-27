# Marker data contracts / marker_detection_msgs

Message pairs distinguish 2D detections, 3D observations, raw poses, tracks, map entries and action targets. Consumers must select the stage matching their frame and quality requirements.

## Contents

[CMakeLists.txt](CMakeLists.txt) · [README.md](README.md) · [msg](msg) · [package.xml](package.xml)

## Integration limits

A tracked observation may persist beyond the last visible frame. Reading position alone discards validity information.

## Review step

Check timestamps, IDs and quality flags before comparing tracks with action targets. Rebuild dependents after schema changes.

[System architecture](../../ARCHITECTURE.md)
