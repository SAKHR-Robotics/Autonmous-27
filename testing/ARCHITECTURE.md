# Validation strategy / testing

Mocks supply dependencies. Production nodes process inputs and observers record results. Local EKF, perception and planner sessions use wall time. Gazebo sessions use /clock. A synthetic success establishes only the exercised interface.

## Contents

[LunchWorld&Rover](LunchWorld%26Rover) · [LunchWorld&Rover.sh](LunchWorld%26Rover.sh) · [README.md](README.md) · [TESTING_PLAN.md](TESTING_PLAN.md) · [benchmarking](benchmarking) · [launch_world_and_rover.sh](launch_world_and_rover.sh) · [map_vs_odom_tf_explained.md](map_vs_odom_tf_explained.md) · [mocks](mocks) · [validation_bringup](validation_bringup)

## Integration limits

A shared model can reproduce the same error in both truth and estimate. Saved reports may refer to earlier dimensions.

## Review step

Record the revision, world, clock, seed, footprint and topic ownership. Compare against independent measurements before drawing conclusions.

[System architecture](../ARCHITECTURE.md)
