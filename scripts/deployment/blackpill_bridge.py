"""Single manual drive authority for the USB Black Pill, shared by the bench and Jetson workers.

Coordinates are signed wheel RPM (FL, FR, RL, RR). No simulated geometry.
Only a deliberate arm edge can start the reset / acknowledge handshake.
"""

import math
import time

from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float32MultiArray, Int16, Int32

MAX_RPM = 200  # STM hover.c maps 200 RPM to full scale.
ZERO = (0.0,) * 4
STALE = 0.30
SEND_PERIOD = .020
ACCEL_RPM_S = 100.
DECEL_RPM_S = 400.


def wheel_sample(msg):
    d = tuple(msg.data)
    if (len(d) not in (23, 24) or not all(map(math.isfinite, d))
            or d[22] not in (0, 1) or (len(d) == 24 and d[23] < 0)):
        return None
    return d


def ramp(current, requested, dt):
    rate = DECEL_RPM_S if abs(requested) < abs(current) else ACCEL_RPM_S
    step = rate * dt
    if abs(requested - current) <= step:
        return requested
    return current + math.copysign(step, requested - current)


class BlackPillBridge:
    def __init__(self, node, report):
        self.node = node
        self.report = report
        self.arm = node.create_publisher(Bool, '/drive/arm', 1)
        best_effort = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.speed = node.create_publisher(Float32MultiArray, '/wheel_cmd', best_effort)
        self.feedback = node.create_subscription(
            Float32MultiArray, '/wheel_state', self.receive, best_effort)
        self.hub = node.create_publisher(Int16, '/DrillHub', best_effort)
        self.ogar = node.create_publisher(Bool, '/DrillOgar', best_effort)
        self.encoder = node.create_subscription(Int32, '/HubEncoder', self.receive_encoder, best_effort)
        self.counts = None
        self.encoder_time = -math.inf
        self.drill_command = (0, False)
        self.drill_neutral = 0
        self.data = None
        self.received = -math.inf
        self.phase = 'idle'
        self.last_send = -math.inf
        self.next_send = math.inf
        self.message = 'Ready for operator'
        self.target = ZERO
        self.last_report = -math.inf

    def receive_encoder(self, msg):
        self.counts = msg.data
        self.encoder_time = time.monotonic()

    def send_drill(self, hub=0, ogar=False):
        self.hub.publish(Int16(data=hub))
        self.ogar.publish(Bool(data=ogar))
        self.drill_command = (hub, ogar)
        if not hub and not ogar and self.drill_neutral < 3:
            self.drill_neutral += 1

    def receive(self, msg):
        self.data = wheel_sample(msg)
        if self.data is None:
            return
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
        if any(self.node.count_publishers(topic) != 1
               for topic in ('/DrillHub', '/DrillOgar', '/HubEncoder')):
            return 'Check drill publishers'
        if self.hub.get_subscription_count() != 1 or self.ogar.get_subscription_count() != 1:
            return 'Check drill subscriptions'
        return ''

    def stop(self, reason='Disarmed'):
        self.phase = 'idle'
        self.message = reason
        self.next_send = math.inf
        self.target = ZERO
        self.arm.publish(Bool(data=False))
        self.speed.publish(Float32MultiArray(data=list(ZERO)))
        self.send_drill()
        self.drill_neutral = 0

    def wheel_target(self, i, requested, dt):
        current = self.target[i]
        if current:
            self.direction[i] = current
        elif self.received > self.zero_since[i] and self.data[i] == 0:
            self.direction[i] = 0.
        # Keep sending zero until a new wheel sample confirms the stop.
        if self.direction[i] * requested < 0 or (not current and self.data[i] * requested < 0):
            requested = 0.
        return ramp(current, requested, dt)

    def tick(self, request, target, updated, pause=False, drill=(0, False)):
        now = time.monotonic()
        fault = self.fault(now)
        stale_ui = now - updated > STALE
        hub, ogar = drill
        drilling = bool(hub or ogar)
        if request is False:
            self.stop()
        elif self.phase != 'idle' and (fault or stale_ui):
            self.stop(fault or 'Operator input timed out')
        elif self.phase == 'idle':
            if request is True:
                if fault or stale_ui or self.data[22] or any(self.data[:4]) or any(target) or drilling:
                    self.message = fault or 'Release controls and wait for stationary wheels'
                else:
                    # Require the same node for all drive and drill endpoints.
                    endpoints = (self.node.get_publishers_info_by_topic('/wheel_state'),
                                 self.node.get_subscriptions_info_by_topic('/wheel_cmd'),
                                 self.node.get_subscriptions_info_by_topic('/drive/arm'),
                                 self.node.get_publishers_info_by_topic('/HubEncoder'),
                                 self.node.get_subscriptions_info_by_topic('/DrillHub'),
                                 self.node.get_subscriptions_info_by_topic('/DrillOgar'))
                    if any(len(peers) != 1 or peers[0].node_name != 'T_DBlackPill'
                           or peers[0].node_namespace != '/' for peers in endpoints):
                        self.message = 'Expected /T_DBlackPill on drive and drill topics'
                        return
                    self.arm.publish(Bool(data=False))
                    self.phase = 'reset'
                    self.message = 'Resetting authorization'
                    self.transition = now
        elif self.phase in ('reset', 'arming'):
            if now - self.transition > 1.5 or any(target) or drilling or any(self.data[:4]):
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
                self.next_send = now
                self.direction = list(ZERO)
                self.zero_since = [now] * 4
        elif not self.data[22]:
            self.stop('Black Pill disarmed')
        elif len(target) != 4 or not all(math.isfinite(v) and abs(v) <= MAX_RPM for v in target):
            self.stop('Invalid target')
        elif drilling and not pause and (
                type(hub) is not int or abs(hub) > 100 or type(ogar) is not bool
                or any(target) or any(self.target) or any(self.data[:4])
                or now - self.encoder_time > STALE):
            self.stop('Drill requires valid input, stationary wheels and fresh encoder')
        elif pause or now >= self.next_send:
            # Limit the step after a stalled worker. Never replay missed commands.
            dt = min(SEND_PERIOD * 2, now - self.last_send)
            previous = self.target
            if pause:
                # Losing the operator view must stop immediately without revoking ARM.
                for i, old in enumerate(previous):
                    if old:
                        self.direction[i] = old
                self.target = ZERO
                self.next_send = now
            else:
                self.target = tuple(self.wheel_target(i, rpm, dt) for i, rpm in enumerate(target))
            self.speed.publish(Float32MultiArray(data=list(self.target)))
            # Keep both firmware watchdogs fed and prime neutral after ARM.
            if pause or not drilling or self.drill_neutral < 3:
                self.send_drill()
            else:
                self.send_drill(hub, ogar)
            self.last_send = time.monotonic()
            for i, old in enumerate(previous):
                if old and not self.target[i]:
                    self.zero_since[i] = self.last_send
            self.next_send += SEND_PERIOD
            if self.next_send <= self.last_send:
                self.next_send = self.last_send + SEND_PERIOD

        if request is not None or now - self.last_report >= .05:
            data = self.data if now - self.received <= STALE else None
            reason = fault or self.message
            if self.phase == 'idle' and data and data[22]:
                reason = 'Hardware armed externally — DISARM'
            self.report(self.phase, data, self.target, reason, not fault, self.received,
                        self.counts, self.encoder_time, self.drill_command)
            self.last_report = now
