# Perception pipelines / Perception

Terrain and marker processing share camera time and TF. Terrain supplies obstacle boxes. Marker observations become tracked poses, usable targets and optionally native RTAB-Map landmarks. The planner consumes obstacle geometry independently of marker recognition.

## Contents

[INTEGRATION_REVIEW.md](INTEGRATION_REVIEW.md) · [PerPro&Solu.md](PerPro%26Solu.md) · [README.md](README.md) · [RUNBOOK.md](RUNBOOK.md) · [TESTING_GUIDE.md](TESTING_GUIDE.md) · [docs](docs) · [info.md](info.md) · [marker_detection](marker_detection) · [marker_detection_msgs](marker_detection_msgs) · [perception_bringup](perception_bringup) · [terrain_geometry](terrain_geometry) · [terrain_geometry_msgs](terrain_geometry_msgs)

## Integration limits

A displayed box cannot establish ground accuracy. A detected ID alone cannot establish a reliable navigation target.

## Review step

Compare synthetic ground truth with terrain markers and inspect target quality flags against the raw image.

[System architecture](../ARCHITECTURE.md)
