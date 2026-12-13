# Autonomous rover architecture

[Master PDF](General_Docs/Autonomous_Architecture.pdf) · [Launch profiles](testing/validation_bringup/README.md)

The full simulation follows a closed loop. Gazebo produces wheel, inertial and camera measurements. The EKF supplies local motion. RTAB-Map supplies the global map. Perception converts camera observations into boxes. Nav2 combines map and obstacle evidence to command the simulated drive.

## Validation record · 12 December 2026

An isolated Jazzy container with software rendering built 15 packages. The locked empty-world run observed clock, filtered odometry, obstacle arrays, map and connected TF before Nav2 activated. No goal was sent. Concurrent changes to the planner and coordinated steering require a fresh build before reusing this result.

All ten RViz files were opened. The rover mesh failure was corrected with file URIs. Map views logged an indexed-image GLSL error on Mesa. One timed RViz shutdown threw a system error. Mock planning activation failed during a plugin rebuild. These displays require another check. No physical hardware or mission completion was validated.

## [Rover simulation](Rover/ARCHITECTURE.md)

MarsRover1 starts from a SolidWorks URDF. The runtime builder levels wheel contacts, simplifies collision geometry and adds sensors. Gazebo publishes joint feedback, RGB-D, IMU and odometry through ros_gz_bridge. Robot state publisher supplies the sensor mounts.

**Limit.** The locked drive accepts Twist. Independent steering only tests joint angles. Coordinated steering is available in manual simulation. A skid-steer trajectory cannot validate that controller.

**Check.** Inspect /joint_states_gz, /odom and /camera/image_raw together. Confirm that the model appears even when RViz opens after spawn.

## [Model and sensors](Rover/my_robot_description/ARCHITECTURE.md)

The active launch builds MarsRover1 in memory with a 0.128 m wheel radius and 0.71044 m track. The generic RGB-D camera supplies 640 x 480 images, calibration and a depth cloud. The bridge exposes /imu/data and /odom to the estimator.

**Limit.** The IMU inertia and collisions are approximations. Mesh file URIs require RViz to see the same installed paths. Joint feedback is not physical encoder data.

**Check.** Compare camera and wheel frames against base_link. Check base_footprint at -0.4282915 m and leave bridge_sim_tf off with EKF.

## [Simulation environments](worlds/ARCHITECTURE.md)

Gazebo resolves the selected world, terrain, marker boards and rocks. Camera rays and contact physics create sensor observations. The height and traversal grids are offline products. RTAB-Map builds the live /map independently.

**Limit.** World filenames and internal SDF names can differ. An incorrect name breaks scoped camera bridges. Offline costs do not enter Nav2 automatically.

**Check.** Start with empty_with_sensors.sdf from the rover package. Then select the quoted Mars Yard file and confirm all camera streams before comparing maps.

## [Localization and mapping](SLAM/doc/ARCHITECTURE.md)

The slip filter changes wheel uncertainty using IMU evidence. A planar extended Kalman filter (EKF) fuses velocity and inertial observations in odom. RTAB-Map combines filtered odometry, RGB, depth and calibration for graph updates and global mapping.

**Limit.** A locally smooth pose can still drift. Global corrections move map relative to odom. Planar estimation cannot describe all pitch and roll effects on slopes.

**Check.** Compare stationary and turning trajectories to independent truth. Inspect raw, slip-adjusted and fused velocity before attributing drift to loop closure.

## [Estimator interfaces](SLAM/doc/ARCHITECTURE.md#estimator-interfaces)

The master uses /odom from Gazebo. For wheel inputs enable the converter and choose /wheel/odom_raw. Slip publishes /wheel/odom_filtered. The 30 Hz EKF owns odom to base_link and publishes /odometry/filtered. RTAB-Map owns map to odom, /map and /mapPath.

**Limit.** The standalone EKF expects /wheel/odom_raw. Using that default with Gazebo leaves it waiting. Static fallback frames can conflict with the robot description.

**Check.** Run local estimation in odom first. Enable global mapping once synchronized RGB, depth and CameraInfo arrive. Keep the same clock throughout.

## [Perception pipelines](Perception/ARCHITECTURE.md)

Terrain and marker processing share camera time and TF. Terrain supplies obstacle boxes. Marker observations become tracked poses, usable targets and optionally native RTAB-Map landmarks. The planner consumes obstacle geometry independently of marker recognition.

**Limit.** A displayed box cannot establish ground accuracy. A detected ID alone cannot establish a reliable navigation target.

**Check.** Compare synthetic ground truth with terrain markers and inspect target quality flags against the raw image.

## [Combined startup](Perception/perception_bringup/ARCHITECTURE.md)

perception.launch.py passes one clock and the camera topics to both branches. Optional memory replaces the direct obstacle publisher. Risk, memory, global marker mapping and landmark adaptation are off by default.

**Limit.** Changing the perception input cloud does not rewrite Nav2 clearing_depth. A remapped camera must reach both consumers.

**Check.** Confirm one publisher on /perception/obstacles_only and verify the clearing cloud separately.

## [Terrain geometry](Perception/terrain_geometry/ARCHITECTURE.md)

The node transforms finite points into base_link, crops the region, splits ground, downsamples, removes outliers and clusters with DBSCAN. It publishes boxes and markers. Optional memory associates local observations across frames using odometry.

**Limit.** Controlled ground tests in INTEGRATION_REVIEW.md found classification errors. False ground obstacles can block valid paths. Missing TF is different from observed free space.

**Check.** Use ground_only and a known box at matching floor height. Inspect ground and clustered clouds before tuning Nav2 inflation.

## [Obstacle features](Perception/terrain_geometry_msgs/ARCHITECTURE.md)

ObstacleFeature and ObstacleFeatureArray describe terrain observations for consumers needing richer geometry. Nav2 instead receives Detection3DArray through the bridge.

**Limit.** Feature and risk fields do not automatically survive conversion to XYZ samples.

**Check.** Compare the message definitions to the terrain publisher and inspect what the bridge actually retains.

## [Marker estimation](Perception/marker_detection/ARCHITECTURE.md)

ArUco corners and calibration support PnP pose estimation. Aligned depth adds range evidence. Tracking stabilizes observations and the action interface checks freshness and transforms into the body frame before publishing /marker_detection/targets.

**Limit.** Size or calibration errors bias range. /perception/aruco_pose loses ID and covariance. The native landmark adapter is optional and requires suitable observations.

**Check.** Test a known-size marker at measured range, then occlude it and verify that stale targets become unusable.

## [Marker data contracts](Perception/marker_detection_msgs/ARCHITECTURE.md)

Message pairs distinguish 2D detections, 3D observations, raw poses, tracks, map entries and action targets. Consumers must select the stage matching their frame and quality requirements.

**Limit.** A tracked observation may persist beyond the last visible frame. Reading position alone discards validity information.

**Check.** Check timestamps, IDs and quality flags before comparing tracks with action targets. Rebuild dependents after schema changes.

## [Navigation](PathPlanning/ARCHITECTURE.md)

The global costmap combines the occupancy map with live obstacles. The local rolling costmap follows odom. Hybrid A* supplies a path and MPPI evaluates control samples. The reviewed run used smoothed Twist. A later launch adds navigation_guard after smoothing and requires revalidation.

**Limit.** Earlier boundary and stale-input checks failed. A new bounded planner was visible during review. Activation alone cannot close those failures.

**Check.** Repeat narrow corridors, map edges and observation dropout with independent swept-footprint and stop-distance checks.

## [Planning and control](PathPlanning/erc_path_planner/ARCHITECTURE.md)

The C++ bridge samples boxes at 0.05 m spacing into /bridge/pointcloud. Both costmaps mark from this cloud and clear with measured depth. The bounded Smac wrapper checks the rotated footprint against map limits. Behavior trees coordinate replanning and recovery.

**Limit.** Boundary rejection does not check every physical collision. The 1.12 x 0.84 m configured rectangle and 0.8 m turn radius require verification against the selected drive mode.

**Check.** Verify planner activation and map coverage. Compare /plan, /local_costmap/published_footprint, /cmd_vel_nav and /cmd_vel. Test removal with real depth rays.

## [Manual control](Control/ARCHITECTURE.md)

The external dashboard publishes /cmd_vel_manual. The source-run guard accepts forward and yaw commands, caps them at 0.5 m/s and 1 rad/s, and sends zero after 0.3 s without a fresh command. It publishes every 0.05 s.

**Limit.** The manual guard and autonomous command chain both target /cmd_vel. There is no shared command selector here. Running both can interleave motion and stop commands. Hardware feedback remains outside this stack.

**Check.** Keep manual simulation separate. Inspect publisher ownership and observe zero on release, invalid input and timeout.

## [Operator launchers](scripts/ARCHITECTURE.md)

launch_system.sh selects a single supervised profile. ROS launch owns child processes. The full profile waits for the clock, map, filtered odometry, boxes and a connected map to base_link transform before starting Nav2.

**Limit.** The gate observes initial messages only. It cannot detect subsequent loss or establish localization accuracy. Each full run creates a separate database under ~/.ros.

**Check.** Run --dry-run first, inspect the selected world and domain, then stop with Ctrl+C. Check disk space between long mapping sessions.

## [Runtime environment](docker/ARCHITECTURE.md)

The base image supplies Jazzy, Nav2, Gazebo, RTAB-Map and perception dependencies. The GUI layer adds operator libraries. Development mounts /workspace and the external GUI. One-shot GUI sessions use a separate build.

**Limit.** Host Humble and container Jazzy overlays are incompatible. Host networking can expose other publishers. A shared display does not imply shared mesh paths.

**Check.** Use a fresh Jazzy overlay, an unused ROS domain and a distinct Gazebo partition. Check DISPLAY and package prefixes before opening views.

## [Validation strategy](testing/ARCHITECTURE.md)

Mocks supply dependencies. Production nodes process inputs and observers record results. Local EKF, perception and planner sessions use wall time. Gazebo sessions use /clock. A synthetic success establishes only the exercised interface.

**Limit.** A shared model can reproduce the same error in both truth and estimate. Saved reports may refer to earlier dimensions.

**Check.** Record the revision, world, clock, seed, footprint and topic ownership. Compare against independent measurements before drawing conclusions.

## [Test supervision](testing/validation_bringup/ARCHITECTURE.md)

launch_system.sh selects a single supervised profile. ROS launch owns child processes. The full profile waits for the clock, map, filtered odometry, boxes and a connected map to base_link transform before starting Nav2.

**Limit.** The gate observes initial messages only. It cannot detect subsequent loss or establish localization accuracy. Each full run creates a separate database under ~/.ros.

**Check.** Run --dry-run first, inspect the selected world and domain, then stop with Ctrl+C. Check disk space between long mapping sessions.

## [Observers and evidence](testing/benchmarking/ARCHITECTURE.md)

Benchmarks separate scenario generation, observations and scoring. Planning uses action results and geometry. SLAM probes compare odometry streams. Perception timing isolates helper costs.

**Limit.** These measurements have different units and test boundaries. A timing result cannot establish classification accuracy.

**Check.** Keep raw observations with each report and label synthetic versus simulated inputs.

## [Synthetic dependencies](testing/mocks/ARCHITECTURE.md)

The fixtures provide simulated rover motion, synthetic camera observations or adapted wheel and IMU messages. They enable isolated tests without a running world.

**Limit.** Some mocks publish production topic names and TF. Combining fixtures with real publishers invalidates the comparison.

**Check.** Use a separate domain for each session. Check topic publisher counts before recording.

## [Estimator probe](testing/benchmarking/slam/slam_test_tools/ARCHITECTURE.md)

The local fixture adapts mock side joints into four wheel signals. The probe commands stationary, straight and turning phases followed by sensor loss and recovery.

**Limit.** Eight interface checks passed while the largest matched position error reached 0.330 m.

**Check.** Investigate the turn phase with time-aligned truth, raw wheels and EKF output.

## [Navigation experiments](testing/benchmarking/pathplanning/ARCHITECTURE.md)

Scenario runners and probes record path, action and velocity evidence. Reports summarize independent geometric checks.

**Limit.** An action result does not capture out-of-bounds footprints or stopping after a dropout.

**Check.** Re-score with the current footprint and retain rejected trajectories.

## [Terrain benchmark](testing/benchmarking/perception/perception_benchmark_tools/ARCHITECTURE.md)

Synthetic XYZ frames exercise terrain helpers and measure processing cost outside the ROS graph.

**Limit.** This excludes camera transport, TF waits and downstream response.

**Check.** Compare timing with live frame latency and labeled terrain errors.

## [Planner fixtures](testing/mocks/pathplanning/pathplanner_mock_tools/ARCHITECTURE.md)

A mock rover integrates Twist, supplies localization and draws markers. A synthetic map and detections exercise production Nav2.

**Limit.** Marking-only fixtures lack camera rays for clearing.

**Check.** Compare mock truth with controller odometry and repeat clearing checks in Gazebo.

## [Camera fixtures](testing/mocks/perception/perception_test_tools/ARCHITECTURE.md)

The feeder projects known geometry and publishes synthetic images, depth, calibration, clouds and expected markers. RViz remaps sensor inputs into /testing/perception.

**Limit.** The default flat floor at zero differs from the current base-relative ground plane.

**Check.** Repeat with ground_z_offset:=-0.4282915 and compare expected versus detected obstacles.

## [Sensor fixtures](testing/mocks/slam/slam_mock_tools/ARCHITECTURE.md)

The adapter converts side-joint motion into wheel and IMU observations, with selectable dropout.

**Limit.** The shared kinematic source limits independence and cannot reproduce real terrain slip.

**Check.** Compare loss and recovery phases against /testing/slam/truth.

## [Engineering references](General_Docs/ARCHITECTURE.md)

Earlier diagrams and guides illustrate design intent. Current launch files, configuration and live observations define the implemented interfaces.

**Limit.** Older diagrams use earlier topic aliases, estimator rates or planned devices.

**Check.** Use the master report and verify labels against the package launch files before reusing figures.
