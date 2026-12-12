# Planner fixtures / custom_maps

This directory groups the custom maps files used by planner fixtures.

A mock rover integrates Twist, supplies localization and draws markers. A synthetic map and detections exercise production Nav2.

## Contents

[dead_end.pgm](dead_end.pgm) · [dead_end.yaml](dead_end.yaml) · [dummy_map.pgm](dummy_map.pgm) · [dummy_map.yaml](dummy_map.yaml) · [narrow_corridor.pgm](narrow_corridor.pgm) · [narrow_corridor.yaml](narrow_corridor.yaml) · [rock_field.pgm](rock_field.pgm) · [rock_field.yaml](rock_field.yaml)

## Integration limits

Marking-only fixtures lack camera rays for clearing.

## Review step

Compare mock truth with controller odometry and repeat clearing checks in Gazebo.

[System architecture](../../../../../ARCHITECTURE.md)
