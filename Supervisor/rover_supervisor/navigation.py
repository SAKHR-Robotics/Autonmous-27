"""Nonblocking Nav2 operations for the supervised Gazebo session."""

import math

from action_msgs.msg import GoalStatus
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.action import ActionClient


class Navigation:
    def __init__(self, node):
        self.node = node
        self.manager = node.create_client(
            ManageLifecycleNodes, '/lifecycle_manager_pathplanning/manage_nodes')
        self.client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
        self.servers = {name: node.create_client(GetState, f'/{name}/get_state')
                        for name in ('planner_server', 'controller_server', 'behavior_server',
                                     'velocity_smoother', 'bt_navigator')}
        self.checked = {}
        self.checks = {}
        self.next_check = 0.
        self.lifecycle = 'cold'
        self.transition = None
        self.goal = None
        self.sending = None
        self.result = None
        self.cancel = None
        self.distance = None
        self.outcome = ''
        self.error = ''

    @property
    def busy(self):
        return self.sending is not None or self.goal is not None

    def ready(self, now):
        if self.lifecycle != 'active':
            return 'Nav2 ' + self.lifecycle
        if not self.manager.service_is_ready():
            return 'Waiting for navigation lifecycle manager'
        if not self.client.server_is_ready():
            return 'Waiting for NavigateToPose'
        for name in self.servers:
            if now - self.checked.get(name, -math.inf) > 1.5:
                return f'Waiting for active {name}'
        return ''

    def manage(self, activate, now):
        if self.transition or self.busy or self.error:
            return
        if activate and self.lifecycle in ('cold', 'paused'):
            operation = 'STARTUP' if self.lifecycle == 'cold' else 'RESUME'
        elif not activate and self.lifecycle == 'active':
            operation = 'PAUSE'
        else:
            return
        if not self.manager.service_is_ready():
            return
        request = ManageLifecycleNodes.Request()
        request.command = getattr(request, operation)
        self.lifecycle = operation.lower()
        self.checked.clear()
        self.checks.clear()
        self.transition = self.manager.call_async(request)
        self.deadline = now + 45.

    def send(self, point, now):
        x, y, yaw = point
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        self.outcome = 'pending'
        self.distance = None
        self.sending = self.client.send_goal_async(goal, feedback_callback=self.feedback)
        self.goal_deadline = now + 5.

    def feedback(self, msg):
        if self.goal and msg.goal_id == self.goal.goal_id:
            value = msg.feedback.distance_remaining
            if math.isfinite(value):
                self.distance = round(value, 2)

    def poll(self, now, stopping):
        # Keep draining late acceptances even after a timeout or operator stop.
        if self.transition:
            if self.transition.done():
                future, self.transition = self.transition, None
                if future.exception() or not future.result().success:
                    self.error = f'Nav2 {self.lifecycle} failed'
                    self.lifecycle = 'unknown'
                else:
                    self.lifecycle = 'paused' if self.lifecycle == 'pause' else 'active'
            elif now > self.deadline:
                self.error = 'Nav2 lifecycle timeout'
        if self.lifecycle == 'active':
            for name, client in self.servers.items():
                check = self.checks.get(name)
                if check and check.done():
                    del self.checks[name]
                    if not check.exception() and check.result().current_state.label == 'active':
                        self.checked[name] = now
                    else:
                        self.checked.pop(name, None)
                if now >= self.next_check and name not in self.checks and client.service_is_ready():
                    self.checks[name] = client.call_async(GetState.Request())
            if now >= self.next_check:
                self.next_check = now + .5
        if self.sending:
            if self.sending.done():
                future, self.sending = self.sending, None
                if future.exception():
                    self.error = 'Goal acceptance unknown'
                elif future.result().accepted:
                    self.goal = future.result()
                    self.result = self.goal.get_result_async()
                    self.outcome = 'active'
                else:
                    self.outcome = 'rejected'
            elif now > self.goal_deadline:
                self.error = 'Goal acceptance timeout'
        if self.result and self.result.done():
            future, self.result = self.result, None
            if future.exception():
                self.error = 'Goal result unknown'
            else:
                self.outcome = {GoalStatus.STATUS_SUCCEEDED: 'succeeded',
                                GoalStatus.STATUS_CANCELED: 'cancelled'}.get(
                                    future.result().status, 'failed')
                self.goal = self.cancel = None
                self.distance = None
        if stopping and self.goal:
            if not self.cancel:
                self.cancel = self.goal.cancel_goal_async()
                self.cancel_deadline = now + 5.
            elif now > self.cancel_deadline:
                self.error = 'Goal cancellation unconfirmed'
