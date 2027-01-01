#!/usr/bin/env python3
"""Translate guarded body velocity into MarsRover1 steering and wheel targets."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray


def wheel_target(v, yaw, x, y, radius):
    # The rolling direction is equivalent modulo pi when drive can reverse.
    dx, dy = v - yaw * y, yaw * x
    angle = math.atan2(dy, dx)
    speed = math.hypot(dx, dy) / radius
    if abs(angle) > math.pi / 2:
        angle -= math.copysign(math.pi, angle)
        speed = -speed
    return max(-1.57, min(1.57, angle)), speed


class CoordinatedDrive(Node):
    def __init__(self):
        super().__init__('coordinated_drive')
        self.radius = self.declare_parameter('radius', 0.128).value
        self.wheels = {}
        for corner in ('left_front', 'right_front', 'left_rear', 'right_rear'):
            xy = self.declare_parameter(corner, [0., 0.]).value
            self.wheels[corner] = (xy, self.output(corner, 'steering'), self.output(corner, 'wheel'))
        self.command = (0., 0.)
        self.angles = {}
        self.command_time = self.feedback_time = -math.inf
        self.override = ()
        self.override_time = -math.inf
        self.create_subscription(Float64MultiArray, '/sim/wheels_guarded', self.receive_wheels, 1)
        self.create_subscription(Twist, '/cmd_vel', self.receive, 1)
        self.create_subscription(JointState, '/joint_states_gz', self.feedback, qos_profile_sensor_data)
        self.create_timer(0.02, self.update)

    def output(self, corner, kind):
        return self.create_publisher(Float64, f'/mars_rover1/{corner}_{kind}_joint/command', 1)

    def receive(self, msg):
        v, yaw = msg.linear.x, msg.angular.z
        if not (math.isfinite(v) and math.isfinite(yaw)) or msg.linear.y != 0:
            v = yaw = 0.
        self.command = (max(-.5, min(.5, v)), max(-1., min(1., yaw)))
        self.command_time = time.monotonic()

    def receive_wheels(self, msg):
        self.override = ()
        if len(msg.data) == 8 and all(math.isfinite(v) and abs(v) <= (85 if i < 4 else 35)
                                     for i, v in enumerate(msg.data)):
            self.override = tuple(msg.data)
            self.override_time = time.monotonic()

    def feedback(self, msg):
        positions = dict(zip(msg.name, msg.position))
        self.angles = {k: positions.get(k + '_steering_joint', math.nan) for k in self.wheels}
        self.feedback_time = time.monotonic()

    def update(self):
        now = time.monotonic()
        v, yaw = self.command if now - self.command_time < .3 else (0., 0.)
        ready = now - self.feedback_time < .25
        speeds = []
        independent = (self.override and now - self.override_time < .2
                       and now - self.command_time < .3 and not v and not yaw)
        for i, (corner, ((x, y), steer, drive)) in enumerate(self.wheels.items()):
            if independent:
                angle = math.radians(self.override[i])
                speed = self.override[i + 4] * math.tau / 60
            else:
                angle, speed = wheel_target(v, yaw, x, y, self.radius)
            steer.publish(Float64(data=angle))
            ready &= abs(self.angles.get(corner, math.nan) - angle) < .075
            speeds.append((drive, speed))
        for drive, speed in speeds:
            drive.publish(Float64(data=speed if ready else 0.))


if __name__ == '__main__':
    rclpy.init()
    node = CoordinatedDrive()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
