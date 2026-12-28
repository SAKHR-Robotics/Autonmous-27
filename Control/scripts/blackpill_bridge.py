"""Single manual drive authority for the USB Black Pill, called by the GUI ROS worker.

Coordinates are signed wheel RPM (FL, FR, RL, RR). No simulated geometry.
Only a deliberate arm edge can start the reset / acknowledge handshake.
"""

import math
import time

from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float32MultiArray

MAX_RPM = 10
ZERO = (0.0,) * 4
STALE = 0.30
MAX_HOLD = 2.5


class BlackPillBridge:
    def __init__(self, node, report):
        self.node = node
        self.report = report
        self.arm = node.create_publisher(Bool, '/drive/arm', 1)
        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.speed = node.create_publisher(Float32MultiArray, '/wheel_cmd', best_effort)
        self.feedback = node.create_subscription(
            Float32MultiArray, '/wheel_state', self.receive, best_effort)
        self.data = None
        self.received = -math.inf
        self.phase = 'idle'
        self.last_send = -math.inf
        self.started = None
        self.message = 'Ready for operator'
        self.target = ZERO
        self.last_report = -math.inf

    def receive(self, msg):
        d = tuple(msg.data)
        if len(d) != 23 or not all(map(math.isfinite, d)) or d[22] not in (0, 1):
            self.data = None
            return
        self.data = d
        self.received = time.monotonic()

    def fault(self, now):
        if self.data is None or now - self.received > STALE:
            return 'No fresh /wheel_state'
        if self.data[10:12] != (1, 1):
            return 'Hoverboard offline'
        if any(self.data[6:10]):
            return 'Motor fault'
        if (self.node.count_publishers('/wheel_cmd') != 1
                or self.node.count_publishers('/drive/arm') != 1
                or self.node.count_publishers('/wheel_state') != 1):
            return 'Check for competing ROS publishers'
        if self.arm.get_subscription_count() != 1 or self.speed.get_subscription_count() != 1:
            return 'Check Black Pill subscriptions'
        return ''

    def stop(self, reason='Disarmed'):
        self.phase = 'idle'
        self.message = reason
        self.started = None
        self.target = ZERO
        self.arm.publish(Bool(data=False))
        self.speed.publish(Float32MultiArray(data=list(ZERO)))

    def tick(self, request, target, updated):
        now = time.monotonic()
        fault = self.fault(now)
        stale_ui = now - updated > STALE
        if request is False:
            self.stop()
        elif self.phase != 'idle' and (fault or stale_ui):
            self.stop(fault or 'Operator input timed out')
        elif self.phase == 'idle':
            if request is True:
                if fault or stale_ui or self.data[22] or any(self.data[:4]) or any(target):
                    self.message = fault or 'Release controls and wait for stationary wheels'
                else:
                    # Require the same node for feedback and both command subscriptions.
                    endpoints = (self.node.get_publishers_info_by_topic('/wheel_state'),
                                 self.node.get_subscriptions_info_by_topic('/wheel_cmd'),
                                 self.node.get_subscriptions_info_by_topic('/drive/arm'))
                    if any(len(peers) != 1 or peers[0].node_name != 'blackpill'
                           or peers[0].node_namespace != '/' for peers in endpoints):
                        self.message = 'Expected /blackpill on all drive topics'
                        return
                    self.arm.publish(Bool(data=False))
                    self.phase = 'reset'
                    self.message = 'Resetting authorization'
                    self.transition = now
        elif self.phase in ('reset', 'arming'):
            if now - self.transition > 1.5 or any(target) or any(self.data[:4]):
                self.stop('ARM not confirmed or controls not neutral')
            elif self.phase == 'reset' and self.received > self.transition + .15 and not self.data[22]:
                self.arm.publish(Bool(data=True))
                self.phase = 'arming'
                self.message = 'Waiting for ARM confirmation'
                self.transition = now
            elif self.phase == 'arming' and self.received > self.transition and self.data[22]:
                self.phase = 'live'
                self.message = 'Armed'
                self.last_send = -math.inf
        elif not self.data[22]:
            self.stop('Black Pill disarmed')
        elif len(target) != 4 or not all(math.isfinite(v) and abs(v) <= MAX_RPM for v in target):
            self.stop('Invalid target')
        elif now - self.last_send >= .05 or (not any(target) and any(self.target)):
            self.started = (self.started or now) if any(target) else None
            if self.started is not None and now - self.started >= MAX_HOLD:
                self.stop('Bench hold limit reached')
            else:
                self.target = target
                self.speed.publish(Float32MultiArray(data=list(target)))
                self.last_send = now

        if request is not None or now - self.last_report >= .05:
            data = self.data if now - self.received <= STALE else None
            reason = fault or self.message
            if self.phase == 'idle' and data and data[22]:
                reason = 'Hardware armed externally — DISARM'
            self.report(self.phase, data, self.target, reason, not fault, self.received)
            self.last_report = now
