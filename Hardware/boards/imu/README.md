# STM 3 · IMU

Disabled by default. The firmware already publishes sensor_msgs/Imu on `/imu/data` at 50 Hz in `imu_link`. [imu_monitor.py](imu_monitor.py) checks the frame and finite values and displays yaw rate in rad/s. Acceleration includes gravity.

After [USB setup](../../micro_ros/README.md) use `telemetry --board imu`. The Hardware tab also shows recent calibration levels from `/imu/calibration` in system, gyro, accelerometer, magnetometer order (0–3). Confirm mounting transform, timestamps, units and calibration before using the stream for estimation. Avoid publishing a second copy of `/imu/data`.
