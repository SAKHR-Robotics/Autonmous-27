# ERCMRV01 V2 Gazebo test (ROS 2 Jazzy / Gazebo Harmonic)

The V2 CAD model is now the model used by `my_robot_description`. This package keeps the exported URDF and meshes as the mechanical source; launches generate a simulation-specific description without editing its CAD joint settings.

## Build and launch

From the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select ercmrv01_v2_sim my_robot_description
source install/setup.bash
ros2 launch my_robot_description gazebo_with_teleop.launch.py world:=empty_with_sensors.sdf
```

The integrated launch starts Gazebo Harmonic, spawns the V2 rover, bridges `/cmd_vel`, `/odom`, camera, IMU, and joint states, and opens the existing teleoperation GUI. The lower-level `ercmrv01_v2_sim test_gazebo.launch.py` remains available for model-only checks.

Use the arrow keys or GUI buttons to drive. Press Space or Escape to stop.

## Test-only simulation adaptations

The CAD URDF remains the source of the visual model and physical joint data. The launch creates a temporary Gazebo description in memory that:

- Holds the four steering joints at zero, because the current GUI sends velocity commands but has no steering-angle controls.
- Keeps the four wheel joints continuous and drives them with Gazebo's differential-drive system.
- Reverses the wheel axes only in the generated simulation description so positive ROS velocity commands match rover-forward; the CAD URDF axes remain unchanged.
- Uses simple cylindrical wheel collision geometry instead of the high-detail tire STL collision meshes.
- Adds a `base_link` frame rotated from the CAD model's forward `-Y` axis into ROS `+X` forward. This does not change the mesh or CAD link data.
- Adds the expected `base_footprint`, `camera_link`, `imu_link`, optical frames, and legacy wheel-joint names needed by the existing ROS 2 / SLAM interfaces.

The exported wheel meshes measure approximately 0.256 m in diameter and 0.122 m in width. After applying the exported wheel-joint origins, the test uses a 0.128 m wheel radius, a 0.71044 m left-right track, and approximately 0.829 m front-rear wheelbase.
The integrated launch adds Gazebo camera and IMU sensors at the CAD-mounted links. Their orientation should be confirmed against the physical assembly before using the feeds for navigation. The mesh visuals are high-polygon CAD exports, so Gazebo rendering may be slow on some systems.

## Simulation visual optimization

The original `meshes/Rover.STL` is retained unchanged for CAD fidelity. Gazebo uses `meshes/sim/Rover.STL` when that generated low-polygon visual is present, and falls back to the original otherwise. Regenerate it after changing the CAD export with:

```bash
/usr/bin/python3 URDF\ V2/ERCMRV01.SLDASM/tools/generate_sim_meshes.py
```

The generator requires the Ubuntu system VTK Python module (`python3-vtk9`). It writes only the separate simulation visual.
