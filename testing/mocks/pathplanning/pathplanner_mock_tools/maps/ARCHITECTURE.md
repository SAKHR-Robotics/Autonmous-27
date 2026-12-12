# Planner fixtures / maps

This directory groups the maps files used by planner fixtures.

A mock rover integrates Twist, supplies localization and draws markers. A synthetic map and detections exercise production Nav2.

## Contents

[canyon_gate.png](canyon_gate.png) · [crater_field.png](crater_field.png) · [crater_yard.npy](crater_yard.npy) · [dead_end_trap.png](dead_end_trap.png) · [empty_world.png](empty_world.png) · [marsyard_labyrinth.png](marsyard_labyrinth.png) · [marsyard_slopes.png](marsyard_slopes.png) · [scattered_rocks.png](scattered_rocks.png) · [snake_passage.png](snake_passage.png)

## Integration limits

Marking-only fixtures lack camera rays for clearing.

## Review step

Compare mock truth with controller odometry and repeat clearing checks in Gazebo.

[System architecture](../../../../../ARCHITECTURE.md)
