"""Real DDS input/output through production preprocessing across a ROS clock reset."""
import time

import pytest
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.time import Time
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from nav_msgs.msg import Odometry
from tf2_ros import StaticTransformBroadcaster

from rover_slam.encoder_ticks_to_odom import EncoderTicksToOdomNode
from rover_slam.heuristic_slip_checker import HeuristicSlipCheckerNode


@pytest.mark.parametrize('imu_frame', ['base_link', 'imu_link'])
def test_preprocessors_recover_from_missing_inputs_and_clock_reset(imu_frame):
    rclpy.init(args=[])
    encoder, slip = EncoderTicksToOdomNode(), HeuristicSlipCheckerNode()
    inputs = rclpy.create_node('slam_clock_contract_inputs')
    executor = SingleThreadedExecutor()
    for node in (encoder, slip):
        node.set_parameters([Parameter('use_sim_time', value=True)])
    for node in (encoder, slip, inputs):
        executor.add_node(node)
    clock = inputs.create_publisher(Clock, '/clock', QoSProfile(
        depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    joints = inputs.create_publisher(JointState, '/joint_states', 10)
    imu = inputs.create_publisher(Imu, '/imu/data', 10)
    if imu_frame == 'imu_link':
        # A 90 degree roll puts body-up along sensor +Y. Publish only once,
        # so recovery requires the static mount to remain usable after rewind.
        broadcaster = StaticTransformBroadcaster(inputs)
        mount = TransformStamped()
        mount.header.frame_id, mount.child_frame_id = 'base_link', imu_frame
        mount.transform.rotation.x = mount.transform.rotation.w = 2 ** -.5
        broadcaster.sendTransform(mount)
    outputs = []
    inputs.create_subscription(Odometry, '/wheel/odom_filtered', outputs.append, 10)

    def spin(seconds=.08):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=.005)

    def advance(seconds):
        message = Clock()
        message.clock.sec = int(seconds)
        message.clock.nanosec = round((seconds-int(seconds))*1e9)
        clock.publish(message)
        spin()
        return message.clock

    def observe(seconds, position, include_imu=True):
        stamp = advance(seconds)
        if include_imu:
            message = Imu()
            message.header.stamp, message.header.frame_id = stamp, imu_frame
            if imu_frame == 'imu_link':
                message.orientation = mount.transform.rotation
                message.linear_acceleration.y = 9.81
            else:
                message.orientation.w = 1.
                message.linear_acceleration.z = 9.81
            imu.publish(message)
            spin()
        message = JointState()
        message.header.stamp = stamp
        message.name = ['left_front_wheel_joint', 'right_front_wheel_joint',
                        'left_rear_wheel_joint', 'right_rear_wheel_joint']
        message.position = [position] * 4
        joints.publish(message)
        spin()

    try:
        spin(.3)
        observe(10., 0.)
        observe(10.02, .1)
        assert outputs and outputs[-1].twist.twist.linear.x > 0
        assert slip.health == 'healthy'
        # Delayed, duplicate and future IMU samples must not replace a fresh
        # reading or renew its receipt time.
        accepted = slip.latest_imu
        receipt = slip._imu_receipt
        advance(10.04)
        for seconds, nanos in [(10, 0), (10, 20_000_000), (9, 0), (11, 0)]:
            invalid = Imu()
            invalid.header.stamp.sec = seconds
            invalid.header.stamp.nanosec = nanos
            slip._imu_callback(invalid)
            assert slip.latest_imu is accepted
            assert slip._imu_receipt == receipt
        prior = TransformStamped()
        prior.header.frame_id, prior.child_frame_id = 'odom', 'base_link'
        prior.header.stamp.sec = 10
        prior.transform.rotation.w = 1.
        slip.buffer.set_transform(prior, 'test')
        assert slip.buffer.can_transform('odom', 'base_link', Time())
        count = len(outputs)
        advance(11.)
        assert len(outputs) == count, 'Input loss must not manufacture wheel odometry'
        assert slip.health == 'wheel odometry unavailable or stale'
        observe(1., 0., include_imu=False)
        assert not slip.buffer.can_transform('odom', 'base_link', Time())
        assert len(outputs) == count, 'Clock reset requires a new wheel baseline'
        observe(1.02, .1, include_imu=False)
        assert len(outputs) == count + 1
        assert outputs[-1].header.stamp.sec == 1
        assert outputs[-1].twist.covariance[0] >= 2., 'Old IMU must not survive clock reset'
        assert 'degraded' in slip.health
        observe(1.04, .2)
        assert len(outputs) == count + 2
        assert outputs[-1].header.stamp.nanosec == 40_000_000
        assert slip.health == 'healthy'
        assert outputs[-1].twist.covariance[0] < 2.
        _, acceleration, orientation = slip._body_imu('base_link', 1.04, 1.04)
        assert acceleration == pytest.approx((0., 0., 9.81))
        assert orientation == pytest.approx((0., 0., 0., 1.))
    finally:
        executor.shutdown()
        for node in (encoder, slip, inputs):
            node.destroy_node()
        rclpy.try_shutdown()
