# SLAM architecture

[System architecture](../../ARCHITECTURE.md) · [SLAM documentation](README.md) · [Topics, frames and parameters](info.md)

## Estimator interfaces

The master launch reads Gazebo wheel odometry on `/odom`. For encoder
inputs, enable the converter and select `/wheel/odom_raw`. The standalone
EKF launch defaults to the latter topic. Set `odom_topic:=/odom` when
running it directly with Gazebo.

The slip filter uses IMU evidence to adjust wheel measurement uncertainty
and publishes `/wheel/odom_filtered`. The planar EKF fuses wheel and IMU
measurements at 30 Hz. It publishes `/odometry/filtered` and owns the
`odom → base_link` transform.

RTAB-Map combines filtered odometry, RGB, depth and camera calibration.
It owns `map → odom` and publishes `/map` and `/mapPath`. Rover supplies
the sensor mounts. Leave fallback transforms off when Rover is running.

## Source map

| Location | What to check |
| --- | --- |
| [Package](../rover_slam/) | [Dependencies](../rover_slam/package.xml), [installed files and executables](../rover_slam/setup.py), [script paths](../rover_slam/setup.cfg) and [ament marker](../rover_slam/resource/rover_slam) |
| [Node code](../rover_slam/rover_slam/) | [Encoder inputs](../rover_slam/rover_slam/encoder_ticks_to_odom.py), [wheel integration](../rover_slam/rover_slam/wheel_odometry.py) and [slip handling](../rover_slam/rover_slam/heuristic_slip_checker.py) |
| [Configuration](../rover_slam/config/) | YAML node names, profiles and RViz views. Launch overrides take precedence. |
| [Launch files](../rover_slam/launch/) | [Combined bringup](../rover_slam/launch/slam_bringup.launch.py), individual stages, remaps and clock selection |
| [Regression tests](../rover_slam/test/) | Sensor timing, covariance, wheel geometry, slip and TF contracts |

## Review sequence

Check local estimation in `odom` against independent truth while parked,
driving straight and turning. Compare raw wheels, filtered wheels and EKF
velocity. Planar estimation cannot represent all pitch and roll effects
on slopes. Check synchronized RGB, depth and calibration on the same clock
before evaluating global corrections or loop closure. See the
[validation record](VALIDATION.md) for measured limits.
