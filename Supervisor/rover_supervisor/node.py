"""Observer for the existing drive session. The only application publisher is status."""

import json
from pathlib import Path
import time

from geometry_msgs.msg import Twist
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import String
from std_srvs.srv import SetBool

from .monitor import SourcePreview, drive_feedback, feedback_state, load_boards


SOURCES = {"manual": "/cmd_vel_manual", "autonomous": "/cmd_vel_auto"}


def endpoint(peer):
    return (f"{peer.node_namespace.rstrip('/')}/{peer.node_name}", peer.topic_type)


class Supervisor(Node):
    def __init__(self):
        super().__init__("rover_supervisor")
        fixed = ParameterDescriptor(read_only=True)
        self.environment = self.declare_parameter("environment", "physical", fixed).value
        self.state_pub = self.create_publisher(String, "/supervisor/state", 1)
        self.previous = None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        if self.environment == "physical":
            default_path = str(Path(__file__).with_name("boards.json"))
            registry = self.declare_parameter("boards_file", default_path, ParameterDescriptor(read_only=True))
            self.boards = load_boards(registry.value)
            self.samples = {}
            for name, spec in self.boards.items():
                if spec["enabled"]:
                    self.create_subscription(
                        get_message(spec["type"]), spec["topic"],
                        lambda msg, key=name: self.receive_board(key, msg), qos)
        elif self.environment == "simulation":
            self.preview = SourcePreview()
            for source, topic in SOURCES.items():
                self.create_subscription(
                    Twist, topic, lambda msg, key=source: self.receive_twist(key, msg), qos)
            self.create_service(SetBool, "/supervisor/preview_auto", self.select_preview)
        else:
            raise ValueError("environment must be physical or simulation")
        # A paused /clock must not freeze link expiry.
        self.create_timer(0.1, self.publish_state, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def receive_board(self, name, msg):
        fields = drive_feedback(msg.data) if name == "drive" else {"status": "fresh"}
        self.samples[name] = (time.monotonic(), fields)

    def receive_twist(self, source, msg):
        v, w = msg.linear, msg.angular
        self.preview.receive(source, (v.x, v.y, v.z, w.x, w.y, w.z), time.monotonic())

    def select_preview(self, request, response):
        self.preview.select("autonomous" if request.data else "manual")
        response.success = True
        response.message = f"Observing {self.preview.selected} only. Drive ownership is unchanged."
        return response

    def physical_state(self, now):
        boards = {}
        for name, spec in self.boards.items():
            if not spec["enabled"]:
                boards[name] = {"status": "disabled"}
                continue
            peers = self.get_publishers_info_by_topic(spec["topic"])
            fields = feedback_state(spec, [endpoint(p) for p in peers], self.samples.get(name), now)
            if fields["status"] in ("offline", "unexpected_publishers"):
                self.samples.pop(name, None)
            boards[name] = {"client": spec["client"], "agent_expected": spec["agent"], **fields}

        # Graph queries only. Subscribing to these topics would block the manual bridge.
        issues = []
        for topic, msg_type in (("/drive/arm", "std_msgs/msg/Bool"),
                                ("/wheel_cmd", "std_msgs/msg/Float32MultiArray"),
                                ("/DrillHub", "std_msgs/msg/Int16"),
                                ("/DrillOgar", "std_msgs/msg/Bool")):
            writers = self.get_publishers_info_by_topic(topic)
            readers = self.get_subscriptions_info_by_topic(topic)
            if [endpoint(p) for p in writers] != [("/manual_drive_bridge", msg_type)]:
                issues.append(f"{topic}: expected one /manual_drive_bridge publisher")
            if [endpoint(p) for p in readers] != [(self.boards["drive"]["client"], msg_type)]:
                issues.append(f"{topic}: expected one drive client subscriber")
        return {"boards": boards, "graph_issues": issues,
                "drive_link_ok": boards["drive"]["status"] == "ok" and not issues}

    def publish_state(self):
        now = time.monotonic()
        state = {"environment": self.environment, "authority": "observer", "controls_motion": False}
        if self.environment == "physical":
            state.update(self.physical_state(now))
        else:
            source = self.preview.selected
            state.update(preview_source=source, topic=SOURCES[source],
                         input_status=self.preview.status(now, self.count_publishers(SOURCES[source])))
        payload = json.dumps(state, sort_keys=True)
        self.state_pub.publish(String(data=payload))
        if payload != self.previous:
            self.get_logger().info(payload)
            self.previous = payload


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Supervisor()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
