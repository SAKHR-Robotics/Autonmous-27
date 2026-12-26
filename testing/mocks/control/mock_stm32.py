"""Laptop-only STM #1 and #3 ROS interface fixture. No serial or hardware I/O."""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Bool, UInt32


class MockSTM32(Node):
    def __init__(self):
        super().__init__('mock_stm32')
        # Gazebo dimensions, for synthetic telemetry only.
        self.radius = 0.128
        self.track = 0.71044
        self.yaw = 0.0
        self.last_tick = time.monotonic()
        self.enabled_at = self.command_at = -math.inf
        self.command = Twist()
        self.declare_parameter('controller_fault', False)
        self.declare_parameter('drop_imu', False)
        self.create_subscription(Bool, '/drive/enable', self.enable, 1)
        self.create_subscription(Twist, '/drive/cmd_vel', self.receive, 1)
        self.joints = self.create_publisher(JointState, '/joint_states', 1)
        self.imu = self.create_publisher(Imu, '/imu/data', 1)
        self.status = self.create_publisher(UInt32, '/drive/status', 1)
        self.create_timer(0.05, self.publish_joints)
        self.create_timer(0.02, self.publish_imu)
        self.create_timer(0.2, self.publish_status)
        self.get_logger().warning('MOCK ONLY: synthetic wheel and IMU data')

    def enable(self, msg):
        if not msg.data:
            self.enabled_at = self.command_at = -math.inf
        elif not self.get_parameter('controller_fault').value:
            self.enabled_at = time.monotonic()

    def receive(self, msg):
        values = (msg.linear.x, msg.angular.z)
        if (not all(math.isfinite(v) for v in values)
                or any((msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y))):
            self.command_at = -math.inf
            return
        self.command = msg
        self.command_at = time.monotonic()

    def state(self):
        if self.get_parameter('controller_fault').value:
            self.enabled_at = self.command_at = -math.inf
            return 2
        return int(time.monotonic() - min(self.enabled_at, self.command_at) < 0.25)

    def motion(self):
        if self.state() == 1:
            return self.command.linear.x, self.command.angular.z
        return 0.0, 0.0

    def publish_status(self):
        self.status.publish(UInt32(data=self.state()))

    def publish_joints(self):
        speed, rate = self.motion()
        offset = rate * self.track / 2
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = ['front_left_wheel_joint', 'front_right_wheel_joint',
                    'rear_left_wheel_joint', 'rear_right_wheel_joint']
        msg.velocity = [(speed - offset) / self.radius, (speed + offset) / self.radius] * 2
        self.joints.publish(msg)

    def publish_imu(self):
        now = time.monotonic()
        _, rate = self.motion()
        self.yaw += rate * (now - self.last_tick)
        self.last_tick = now
        if self.get_parameter('drop_imu').value:
            return
        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'imu_link'
        msg.orientation.z = math.sin(self.yaw / 2)
        msg.orientation.w = math.cos(self.yaw / 2)
        msg.angular_velocity.z = rate
        msg.linear_acceleration.z = 9.80665
        self.imu.publish(msg)


def main():
    rclpy.init()
    node = MockSTM32()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
