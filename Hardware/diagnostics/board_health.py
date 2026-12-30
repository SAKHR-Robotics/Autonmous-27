"""Read-only feedback summaries for the Jetson and diagnostic launchers."""

import time
from pathlib import Path

from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

from Hardware.boards.imu.imu_monitor import describe as imu_state
from Hardware.boards.steering.steering_bridge import describe as steering_state
from rover_supervisor.monitor import drive_feedback, feedback_state, load_boards

REGISTRY = Path(__file__).resolve().parents[1] / 'micro_ros' / 'boards.yaml'


def endpoint(peer):
    return (f"{peer.node_namespace.rstrip('/')}/{peer.node_name}", peer.topic_type)


class BoardHealth:
    def __init__(self, node, selected, drive_source=None):
        self.node = node
        self.registry = load_boards(REGISTRY)
        self.selected = selected
        self.drive_source = drive_source
        self.samples = {}
        self.calibration = None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for name in selected:
            spec = self.registry[name]
            if not spec['enabled']:
                raise ValueError(f'{name} is disabled')
            if name == 'drive' and drive_source is not None:
                continue
            node.create_subscription(get_message(spec['type']), spec['topic'],
                                     lambda msg, key=name: self.receive(key, msg), qos)
            if name == 'imu':
                node.create_subscription(get_message('std_msgs/msg/UInt8MultiArray'),
                                         '/imu/calibration', self.receive_calibration, qos)

    def receive_calibration(self, msg):
        if len(msg.data) == 4 and all(level <= 3 for level in msg.data):
            self.calibration = (time.monotonic(), '/'.join(map(str, msg.data)))
        else:
            self.calibration = None

    def receive(self, name, msg):
        if name == 'steering':
            fields = steering_state(msg)
        elif name == 'imu':
            fields = imu_state(msg)
        elif name == 'drive':
            fields = drive_feedback(msg.data)
        else:
            fields = {'status': 'fresh'}
        self.samples[name] = time.monotonic(), fields

    def snapshot(self):
        now = time.monotonic()
        result = {}
        for name, spec in self.registry.items():
            board = result[name] = dict(label=spec['label'], topic=spec['topic'],
                                        device=self.selected.get(name), status='disabled')
            if not spec['enabled']:
                continue
            if name not in self.selected:
                board['status'] = 'inactive'
                continue
            if name == 'drive' and self.drive_source is not None:
                source = self.drive_source
                if source.data is not None:
                    self.samples[name] = source.received, drive_feedback(source.data)
                else:
                    self.samples.pop(name, None)
            sample = self.samples.get(name)
            publishers = [endpoint(p) for p in self.node.get_publishers_info_by_topic(spec['topic'])]
            board.update(feedback_state(spec, publishers, sample, now))
            if board['status'] in ('offline', 'unexpected_publishers'):
                self.samples.pop(name, None)
            elif sample:
                board['age_ms'] = round(max(0, now - sample[0]) * 1000)
            if name == 'imu' and board['status'] == 'fresh' and self.calibration:
                stamp, levels = self.calibration
                peers = self.node.get_publishers_info_by_topic('/imu/calibration')
                if (now - stamp < 2 and [endpoint(p) for p in peers]
                        == [(spec['client'], 'std_msgs/msg/UInt8MultiArray')]):
                    board['detail'] += f' · calibration {levels}'
            if name == 'drive' and board.get('faults'):
                board['detail'] = ', '.join(board['faults'])
        return result


def main():
    """Observe existing agents in a sourced ROS shell without opening serial ports."""
    import argparse
    import json
    import os

    import rclpy

    registry = load_boards(REGISTRY)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--board', choices=['all', *registry], default='all')
    name = parser.parse_args().board
    enabled = {k: None for k, spec in registry.items() if spec['enabled']}
    active = json.loads(os.environ['BOARD_DEVICES']) if 'BOARD_DEVICES' in os.environ else enabled
    if name != 'all' and name not in active:
        parser.error(f'{name} is disabled or outside this session')
    selected = active if name == 'all' else {name: active[name]}
    rclpy.init(args=[])
    node = rclpy.create_node('hardware_monitor_' + name)
    try:
        monitor = BoardHealth(node, selected)

        def report():
            for key, state in monitor.snapshot().items():
                if key in selected:
                    node.get_logger().info(f'{key} {json.dumps(state, ensure_ascii=False)}')

        node.create_timer(1., report)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
