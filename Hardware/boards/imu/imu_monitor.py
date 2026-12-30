"""Inspect the existing sensor_msgs/Imu stream without republishing it."""

import math


def describe(msg):
    v, q = msg.angular_velocity, msg.orientation
    a = msg.linear_acceleration
    if (msg.header.frame_id != 'imu_link'
            or not all(map(math.isfinite, (v.x, v.y, v.z, q.x, q.y, q.z, q.w, a.x, a.y, a.z)))):
        return {'status': 'invalid'}
    return {'status': 'fresh', 'detail': f'imu_link · yaw rate {v.z:.3f} rad/s'}
