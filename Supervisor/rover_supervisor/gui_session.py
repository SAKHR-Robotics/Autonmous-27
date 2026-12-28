"""Run with the dashboard. Relay the ROS status stream and own only a local observer."""

import json
import time

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from std_msgs.msg import String

from .node import Supervisor


TOPIC = "/supervisor/state"


def main():
    rclpy.init()
    listener = rclpy.create_node("rover_dashboard_status", use_global_arguments=False)
    executor = SingleThreadedExecutor()
    executor.add_node(listener)
    local = None
    missing_since = time.monotonic()

    def relay(msg):
        # Keep ROS logging separate from the line-delimited Qt channel.
        report = {"local": local is not None, "state": msg.data,
                  "publishers": listener.count_publishers(TOPIC)}
        print("STATE " + json.dumps(report), flush=True)

    listener.create_subscription(String, TOPIC, relay, 1)
    try:
        while rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
            if local is not None:
                continue
            # Give DDS discovery time to find an already running observer.
            if listener.count_publishers(TOPIC):
                missing_since = time.monotonic()
            elif time.monotonic() - missing_since >= 1.0:
                local = Supervisor()
                executor.add_node(local)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        if local is not None:
            local.destroy_node()
        listener.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
