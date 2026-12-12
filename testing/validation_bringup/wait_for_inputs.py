"""Bound the simulated startup wait in wall time, even if Gazebo is paused."""
import time

import rclpy
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from tf2_ros import Buffer, TransformListener
from vision_msgs.msg import Detection3DArray


def main():
    rclpy.init()
    node = rclpy.create_node('wait_for_navigation_inputs')
    frames = Buffer()
    listener = TransformListener(frames, node)
    pending = set()

    def watch(topic, message_type, qos=qos_profile_sensor_data):
        pending.add(topic)
        node.create_subscription(message_type, topic, lambda msg: pending.discard(topic), qos)

    watch('/clock', Clock)
    watch('/odometry/filtered', Odometry)
    watch('/map', OccupancyGrid, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    watch('/perception/obstacles_only', Detection3DArray)
    deadline = time.monotonic() + 90
    previous = None
    try:
        while rclpy.ok():
            missing = sorted(pending)
            if not frames.can_transform('map', 'base_link', rclpy.time.Time()):
                missing.append('map -> base_link')
            if not missing:
                node.get_logger().info('Startup inputs observed. Starting Nav2.')
                return 0
            if missing != previous:
                node.get_logger().info('Waiting for ' + ', '.join(missing))
                previous = missing
            if time.monotonic() >= deadline:
                node.get_logger().error('Timed out waiting for ' + ', '.join(missing))
                return 1
            rclpy.spin_once(node, timeout_sec=0.25)
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
