# Obstacle features / terrain_geometry_msgs

ObstacleFeature and ObstacleFeatureArray describe terrain observations for consumers needing richer geometry. Nav2 instead receives Detection3DArray through the bridge.

## Contents

[CMakeLists.txt](CMakeLists.txt) · [README.md](README.md) · [msg](msg) · [package.xml](package.xml)

## Integration limits

Feature and risk fields do not automatically survive conversion to XYZ samples.

## Review step

Compare the message definitions to the terrain publisher and inspect what the bridge actually retains.

[System architecture](../../ARCHITECTURE.md)
