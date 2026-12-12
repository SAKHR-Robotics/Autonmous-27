# Obstacle features / msg

ROS interface definitions generate typed bindings shared across producer and consumer packages.

ObstacleFeature and ObstacleFeatureArray describe terrain observations for consumers needing richer geometry. Nav2 instead receives Detection3DArray through the bridge.

## Contents

[ObstacleFeature.msg](ObstacleFeature.msg) · [ObstacleFeatureArray.msg](ObstacleFeatureArray.msg)

## Integration limits

Feature and risk fields do not automatically survive conversion to XYZ samples.

## Review step

Compare the message definitions to the terrain publisher and inspect what the bridge actually retains.

[System architecture](../../../ARCHITECTURE.md)
