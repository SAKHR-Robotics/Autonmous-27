# Laptop validation

From Autonmous_Ws run `./scripts/launch_rover.sh test PROFILE`. Choose one profile at a time. Add `--dry-run` to print the launch command without launching ROS or Docker. Add `--headless` to omit graphical tools. Stop with Ctrl+C.

| Profile | Scenario |
|---|---|
| rover | Gazebo rover and standalone transforms |
| slam | Synthetic wheels and IMU feeding the local EKF |
| perception | Synthetic RGB-D and perception |
| planning | Mock map and obstacles with Nav2 |
| full | Integrated Gazebo validation |

[run.sh](run.sh) defaults to ROS domain 93. Override with an unused `ROVER_TEST_DOMAIN_ID` outside 0, 174 and 175. In a sourced Jazzy shell, prepare the workspace overlay first. Otherwise build the [desktop images](../../docker/README.md) first. [container.sh](container.sh) builds a temporary overlay in a disposable container with read-only sources. See [validation details](../../testing/validation_bringup/README.md). These profiles do not start Jetson or USB services.
