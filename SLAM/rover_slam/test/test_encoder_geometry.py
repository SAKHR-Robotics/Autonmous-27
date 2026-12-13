"""Compare the production JointState conversion against Rover's drive geometry."""
import math
from pathlib import Path
import runpy
from unittest.mock import Mock
import xml.etree.ElementTree as ET

import pytest
import rclpy
from sensor_msgs.msg import JointState

from rover_slam.encoder_ticks_to_odom import EncoderTicksToOdomNode


@pytest.fixture(params=['node_defaults', 'production_profile'])
def drive(request):
    package = Path(__file__).resolve().parents[1]
    rover = package.parents[1] / 'Rover/my_robot_description'
    builder = runpy.run_path(str(rover / 'launch/mars_rover1_description.py'))
    robot = ET.fromstring(builder['build_description'](
        str(rover / 'urdf/MarsRover1.urdf'), str(rover), steering_mode='locked'))
    plugin = robot.find("gazebo/plugin[@name='gz::sim::systems::DiffDrive']")
    assert plugin is not None
    radius = float(plugin.findtext('wheel_radius'))
    track = float(plugin.findtext('wheel_separation'))
    left = [joint.text for joint in plugin.findall('left_joint')]
    right = [joint.text for joint in plugin.findall('right_joint')]
    assert len(left) == len(right) == 2

    args = ['--ros-args', '--params-file', str(package / 'config/encoder.yaml')]
    rclpy.init(args=args if request.param == 'production_profile' else [])
    node = EncoderTicksToOdomNode()
    try:
        node.pub_odom = Mock()

        def send(step, left_angle, right_angle):
            message = JointState()
            message.header.stamp.sec = 10 + step // 10
            message.header.stamp.nanosec = (step % 10) * 100_000_000
            # Grouped by side to check joint names independently of array order.
            message.name = left + right
            message.position = [left_angle] * 2 + [right_angle] * 2
            node._now = lambda: 10.01 + step / 10
            node._joint_states_callback(message)

        send(0, 0., 0.)
        node.pub_odom.publish.assert_not_called()
        yield send, node.pub_odom.publish, radius, track
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


@pytest.mark.parametrize('direction', [-1, 1])
def test_one_revolution_in_one_second(drive, direction):
    send, publish, radius, _ = drive
    for step in range(1, 11):
        angle = direction * math.tau * step / 10
        send(step, angle, angle)
    assert publish.call_count == 10
    output = publish.call_args.args[0]
    assert (output.header.frame_id, output.child_frame_id) == ('odom', 'base_link')
    assert (output.header.stamp.sec, output.header.stamp.nanosec) == (11, 0)
    distance = direction * math.tau * radius
    assert output.pose.pose.position.x == pytest.approx(distance)
    assert output.pose.pose.position.y == pytest.approx(0.)
    assert output.twist.twist.linear.x == pytest.approx(distance)
    assert output.twist.twist.angular.z == pytest.approx(0.)


@pytest.mark.parametrize('direction', [-1, 1])
def test_quarter_circle_in_two_seconds(drive, direction):
    send, publish, radius, track = drive
    # Inner and outer wheels trace quarter circles about the same turn centre.
    turn_radius = 1.
    for step in range(1, 21):
        angle = math.pi / 2 * step / 20
        send(step, angle * (turn_radius - direction * track / 2) / radius,
             angle * (turn_radius + direction * track / 2) / radius)
    assert publish.call_count == 20
    output = publish.call_args.args[0]
    pose = output.pose.pose
    assert pose.position.x == pytest.approx(turn_radius)
    assert pose.position.y == pytest.approx(direction * turn_radius)
    yaw = 2 * math.atan2(pose.orientation.z, pose.orientation.w)
    assert yaw == pytest.approx(direction * math.pi / 2)
    assert output.twist.twist.angular.z == pytest.approx(direction * math.pi / 4)
