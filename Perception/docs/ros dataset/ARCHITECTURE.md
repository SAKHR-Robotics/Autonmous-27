# Perception pipelines / ros dataset

This directory groups the ros dataset files used by perception pipelines.

Terrain and marker processing share camera time and TF. Terrain supplies obstacle boxes. Marker observations become tracked poses, usable targets and optionally native RTAB-Map landmarks. The planner consumes obstacle geometry independently of marker recognition.

## Contents

[d435i_walk_around_ros2](d435i_walk_around_ros2) · [prompt.txt](prompt.txt)

## Integration limits

A displayed box cannot establish ground accuracy. A detected ID alone cannot establish a reliable navigation target.

## Review step

Compare synthetic ground truth with terrain markers and inspect target quality flags against the raw image.

[System architecture](../../../ARCHITECTURE.md)
