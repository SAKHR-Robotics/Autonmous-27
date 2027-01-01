"""Single velocity authority for the isolated, integrated Gazebo launch."""

import json
import math
import os
import time
import uuid

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Float64MultiArray, String
from tf2_ros import Buffer, TransformException, TransformListener

from .navigation import Navigation

TOPICS = {'manual': '/cmd_vel_manual', 'autonomous': '/cmd_vel_auto'}
NEVER = -math.inf


class SimulationSupervisor(Node):
    def __init__(self):
        super().__init__('simulation_supervisor')
        if os.environ.get('ROS_DOMAIN_ID') != '175' or not self.get_parameter('use_sim_time').value:
            raise RuntimeError('Requires the supervised Gazebo domain 175 and simulation time')
        self.velocity = self.create_publisher(Twist, '/cmd_vel', 1)
        self.wheel_output = self.create_publisher(Float64MultiArray, '/sim/wheels_guarded', 1)
        self.wheel_sample = None
        self.create_subscription(Float64MultiArray, '/sim/wheels_manual', self.wheel_request, 1)
        self.status = self.create_publisher(String, '/control/state', 1)
        self.nav = Navigation(self)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.mode = 'manual'
        self.phase = 'INITIALIZING'
        self.reason = ''
        self.session = uuid.uuid4().hex
        self.epoch = 0
        self.operator = ''
        self.beat = self.last_clock = self.last_odom = NEVER
        self.clock_ns = 0
        self.stationary = False
        self.map_ok = False
        self.samples = {}
        self.commands = {}
        self.points = []
        self.index = 0
        self.moving_since = NEVER
        self.stop_since = NEVER
        self.last_event = ''
        self.last_report = NEVER
        self.create_subscription(String, '/control/heartbeat', self.heartbeat, 1)
        self.create_subscription(String, '/control/request', self.request, 10)
        self.create_subscription(Odometry, '/odom', self.odometry, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry/filtered', self.filtered, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, '/bridge/pointcloud', self.cloud, qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, '/map', self.map_update,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for name, topic in TOPICS.items():
            self.create_subscription(Twist, topic, lambda msg, key=name: self.command(key, msg), 1)
        self.create_timer(.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def transition(self, phase, reason=''):
        self.phase, self.reason = phase, reason
        self.last_event = ''
        self.epoch += 1
        self.commands.clear()
        self.wheel_sample = None
        self.last_report = NEVER
        self.get_logger().info(f'{phase} {self.mode} {reason}')

    def stop(self, reason, phase='STOPPING'):
        self.velocity.publish(Twist())
        if self.phase == 'ESTOP' or (self.phase == 'FAULT' and phase != 'ESTOP'):
            return
        self.stop_since = time.monotonic()
        self.points.clear()
        self.transition(phase, reason)

    def heartbeat(self, msg):
        if msg.data != self.operator:
            if self.operator and self.phase not in ('INITIALIZING', 'DISARMED', 'FAULT', 'ESTOP'):
                self.stop('Operator changed', 'FAULT')
            self.operator = msg.data
        self.beat = time.monotonic()

    def odometry(self, msg):
        v = msg.twist.twist
        if (msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link'
                and all(math.isfinite(a) for a in (v.linear.x, v.linear.y, v.angular.z))):
            self.stationary = math.hypot(v.linear.x, v.linear.y) < .02 and abs(v.angular.z) < .03
            self.last_odom = time.monotonic()
        else:
            self.stationary = False
            self.last_odom = NEVER

    def filtered(self, msg):
        if msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link':
            self.samples['filtered odometry'] = (Time.from_msg(msg.header.stamp).nanoseconds, time.monotonic())

    def cloud(self, msg):
        if msg.header.frame_id:
            self.samples['obstacle cloud'] = (Time.from_msg(msg.header.stamp).nanoseconds, time.monotonic())

    def map_update(self, msg):
        self.map_ok = (msg.header.frame_id == 'map' and msg.info.resolution > 0
                       and len(msg.data) == msg.info.width * msg.info.height > 0)

    def command(self, source, msg):
        v, w = msg.linear, msg.angular
        valid = not any((v.y, v.z, w.x, w.y)) and math.isfinite(v.x) and math.isfinite(w.z)
        self.commands[source] = (time.monotonic(), (v.x, w.z) if valid else None)

    def link_issue(self, now):
        if now - self.last_clock > .5 or now - self.last_odom > .5:
            return 'Waiting for advancing Gazebo clock and odometry'
        if now - self.beat > .5 or not self.operator:
            return 'Operator heartbeat lost'
        for topic in ('/control/heartbeat', '/control/request', '/control/state', '/cmd_vel', '/clock', '/odom'):
            if self.count_publishers(topic) != 1:
                return f'Expected one publisher on {topic}'
        return ''

    def auto_issue(self, now):
        clock_ns = self.get_clock().now().nanoseconds
        if not self.map_ok or self.count_publishers('/map') != 1:
            return 'Waiting for SLAM map'
        for topic in ('/odometry/filtered', '/bridge/pointcloud'):
            if self.count_publishers(topic) != 1:
                return f'Expected one publisher on {topic}'
        for name in ('filtered odometry', 'obstacle cloud'):
            stamp, received = self.samples.get(name, (0, NEVER))
            if not stamp or now - received >= 1 or not 0 <= clock_ns - stamp < 1_000_000_000:
                return f'Waiting for current {name}'
        try:
            tf = self.tf.lookup_transform('map', 'base_link', Time())
            age = clock_ns - Time.from_msg(tf.header.stamp).nanoseconds
            if not 0 <= age < 1_000_000_000:
                return 'Stale map transform'
        except TransformException:
            return 'Waiting for map to base_link transform'
        return ''

    def source_issue(self, source):
        peers = self.get_publishers_info_by_topic(TOPICS[source])
        expected = 'navigation_guard' if source == 'autonomous' else 'meseket_gui_telemetry'
        if len(peers) != 1 or peers[0].node_name != expected or peers[0].node_namespace != '/':
            return f'Expected only {expected} on {TOPICS[source]}'
        return ''

    def arm_issue(self, now):
        issue = self.link_issue(now) or self.source_issue(self.mode)
        if issue:
            return issue
        if not self.stationary:
            return 'Waiting for stationary rover'
        if self.mode == 'autonomous':
            issue = self.auto_issue(now) or self.nav.ready(now)
            if issue:
                return issue
        stamp, values = self.commands.get(self.mode, (NEVER, None))
        if now - stamp > .3 or values != (0., 0.):
            return 'Release controls and wait for neutral input'
        return ''

    def request(self, msg):
        now = time.monotonic()
        try:
            data = json.loads(msg.data)
            action = data['action']
            if action == 'estop':
                self.stop('Emergency stop', 'ESTOP')
                return
            if action in ('disarm', 'cancel') or (action == 'manual' and self.mode == 'autonomous'):
                self.mode = 'manual'
                self.stop('Operator ' + action)
                return
            if (data['session'] != self.session or data['epoch'] != self.epoch
                    or data['operator'] != self.operator or not 0 <= now - data['sent'] <= .5):
                raise ValueError('Expired request')
            issue = self.link_issue(now)
            if issue:
                raise ValueError(issue)
            if action == 'reset':
                if self.phase not in ('FAULT', 'ESTOP') or not self.stopped() or self.nav.error:
                    raise ValueError('Wait for confirmed stop and healthy Nav2 lifecycle')
                self.mode = 'manual'
                self.transition('DISARMED')
            elif self.phase in ('FAULT', 'ESTOP', 'INITIALIZING', 'STOPPING'):
                raise ValueError('Wait for stop or reset')
            elif action in TOPICS:
                if action != self.mode:
                    self.mode = action
                    self.stop('Changing mode')
            elif action == 'arm':
                issue = self.arm_issue(now)
                if self.phase != 'DISARMED' or issue:
                    raise ValueError(issue or 'Not disarmed')
                self.transition('MANUAL' if self.mode == 'manual' else 'AUTO_READY')
                self.moving_since = now
            elif action == 'mission':
                if self.phase != 'AUTO_READY' or self.arm_issue(now):
                    raise ValueError('Autonomy is not armed and ready')
                points = data['points']
                if not isinstance(points, list) or not 1 <= len(points) <= 500:
                    raise ValueError('Invalid waypoint count')
                if any(not isinstance(p, list) or len(p) != 3 or
                       not all(type(x) in (float, int) and math.isfinite(x) for x in p) for p in points):
                    raise ValueError('Invalid waypoint')
                self.points = points
                self.index = 0
                self.start_goal(now)
            else:
                raise ValueError('Unknown request')
            self.last_event = ''
        except (ValueError, KeyError, TypeError, OverflowError) as error:
            self.last_event = f'Rejected: {error}'
            self.get_logger().warn(self.last_event)

    def start_goal(self, now):
        self.transition('SENDING_GOAL')
        self.nav.send(self.points[self.index], now)

    def stopped(self):
        return (self.stationary and self.last_odom > self.stop_since and not self.nav.busy
                and self.nav.lifecycle in ('cold', 'paused'))

    def update(self, now):
        if self.nav.error and self.phase not in ('FAULT', 'ESTOP'):
            self.stop(self.nav.error + ' · Restart simulation', 'FAULT')
        issue = self.link_issue(now)
        if self.phase == 'INITIALIZING':
            if not issue and self.stationary:
                self.transition('DISARMED')
            return
        if self.phase in ('STOPPING', 'FAULT', 'ESTOP'):
            self.nav.manage(False, now)
            if self.phase == 'STOPPING':
                if issue:
                    self.stop(issue, 'FAULT')
                elif self.stopped():
                    if self.mode == 'autonomous':
                        self.transition('PREPARING_AUTO', self.reason)
                        self.prepare_since = now
                    else:
                        self.transition('DISARMED', self.reason)
                elif now - self.stop_since > 50:
                    self.stop('Stop or lifecycle pause unconfirmed', 'FAULT')
            return
        if issue:
            if self.phase != 'DISARMED' or self.mode == 'autonomous':
                self.stop(issue, 'FAULT')
            return
        if self.mode == 'autonomous':
            issue = self.auto_issue(now) or self.source_issue(self.mode)
            if self.phase == 'PREPARING_AUTO':
                if not issue:
                    self.nav.manage(True, now)
                self.reason = issue or self.nav.ready(now)
                if not self.reason:
                    self.transition('DISARMED')
                elif now - self.prepare_since > 75:
                    self.stop(self.reason, 'FAULT')
                return
            issue = issue or self.nav.ready(now)
            if issue:
                self.stop(issue, 'FAULT')
                return
        if self.phase == 'NEXT_GOAL':
            # The smoother can still be decelerating after the action succeeds.
            stamp, values = self.commands.get('autonomous', (NEVER, None))
            if (self.stationary and self.last_odom > self.stop_since and stamp > self.stop_since
                    and now - stamp <= .3 and values == (0., 0.)):
                self.index += 1
                self.start_goal(now)
            elif now - self.stop_since > 5:
                self.stop('Waypoint stop unconfirmed', 'FAULT')
            return
        if self.phase == 'SENDING_GOAL' and self.nav.outcome == 'active':
            self.transition('AUTONOMOUS')
            self.moving_since = now
        if self.phase in ('SENDING_GOAL', 'AUTONOMOUS') and not self.nav.busy:
            if self.nav.outcome != 'succeeded':
                self.stop('Goal ' + self.nav.outcome, 'FAULT')
            elif self.index + 1 < len(self.points):
                self.stop_since = now
                self.transition('NEXT_GOAL')
            else:
                self.mode = 'manual'
                self.stop('Mission complete')

    def wheel_request(self, msg):
        values = msg.data
        self.wheel_sample = None
        if (self.phase == 'MANUAL' and len(values) == 8
                and all(math.isfinite(v) and abs(v) <= (85 if i < 4 else 35)
                        for i, v in enumerate(values))):
            self.wheel_sample = time.monotonic(), msg

    def wheel_command(self, now, velocity):
        stamp, body = self.commands.get('manual', (NEVER, None))
        if (self.phase == 'MANUAL' and self.wheel_sample and now - self.wheel_sample[0] < .15
                and stamp >= self.moving_since and now - stamp <= .3 and body == (0., 0.)
                and not velocity.linear.x and not velocity.angular.z):
            peers = self.get_publishers_info_by_topic('/sim/wheels_manual')
            if len(peers) == 1 and peers[0].node_namespace == '/' and peers[0].node_name == 'meseket_gui_telemetry':
                return self.wheel_sample[1]
        return Float64MultiArray()

    def output(self, now):
        out = Twist()
        if self.phase not in ('MANUAL', 'AUTONOMOUS'):
            return out
        issue = self.source_issue(self.mode)
        stamp, values = self.commands.get(self.mode, (NEVER, None))
        if issue or (stamp != NEVER and values is None):
            self.stop(issue or 'Invalid velocity', 'FAULT')
        elif now - max(stamp, self.moving_since) > .3:
            self.stop('Command timeout', 'FAULT')
        elif values is not None and stamp >= self.moving_since:
            out.linear.x = max(-.5, min(.5, values[0]))
            out.angular.z = max(-1., min(1., values[1]))
        return out

    def tick(self):
        now = time.monotonic()
        stamp = self.get_clock().now().nanoseconds
        if stamp < self.clock_ns:
            self.samples.clear()
            self.map_ok = False
            self.stop('Simulation clock reset', 'FAULT')
        if stamp > self.clock_ns:
            self.last_clock = now
        self.clock_ns = stamp
        if self.nav.lifecycle == 'paused' and not self.nav.manager.service_is_ready():
            self.nav.lifecycle = 'cold'
        if self.count_publishers('/map') != 1:
            self.map_ok = False
        self.nav.poll(now, self.phase in ('STOPPING', 'ESTOP', 'FAULT'))
        self.update(now)
        velocity = self.output(now)
        self.velocity.publish(velocity)
        self.wheel_output.publish(self.wheel_command(now, velocity))
        if now - self.last_report >= .095:
            self.last_report = now
            blocked = self.arm_issue(now) if self.phase in ('DISARMED', 'INITIALIZING') else ''
            state = dict(environment='simulation', session=self.session, epoch=self.epoch,
                         mode=self.mode, phase=self.phase, nav=self.nav.lifecycle,
                         armed=self.phase in ('MANUAL', 'AUTO_READY', 'SENDING_GOAL', 'AUTONOMOUS', 'NEXT_GOAL'),
                         ready=self.phase == 'DISARMED' and not blocked,
                         reason=blocked or self.reason, event=self.last_event,
                         waypoint=self.index + 1 if self.points else 0, total=len(self.points),
                         target=self.points[self.index] if self.points else None,
                         distance=self.nav.distance, outcome=self.nav.outcome)
            self.status.publish(String(data=json.dumps(state)))


def main():
    rclpy.init()
    node = SimulationSupervisor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.velocity.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
