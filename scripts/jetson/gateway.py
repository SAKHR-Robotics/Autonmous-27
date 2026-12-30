"""One SSH-forwarded operator, private ROS graph and local Black Pill timing."""

import json
import math
import os
from pathlib import Path
import secrets
import signal
import socket
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32MultiArray

from blackpill_bridge import BlackPillBridge, MAX_RPM, STALE, ZERO, wheel_sample

SOCKET = Path('/run/shakhr/drive.sock')
MAX_PERCENT = 10  # Initial bench ceiling, 20 RPM at 200 RPM full scale.
LEASE = .20
PERIOD = .04


class Session:
    """One outstanding challenge. A late reply cannot renew the previous input."""

    def __init__(self, client):
        self.client = client
        client.setblocking(False)
        self.buffer = bytearray()
        self.challenge = None
        self.issued = 0.
        self.generation = 0
        self.target = ZERO
        self.updated = -math.inf

    def exchange(self, state, manual):
        now = time.monotonic()
        if self.challenge is None:
            if now - self.issued < PERIOD:
                return None, False
            self.challenge = secrets.token_hex(12)
            self.issued = now
            packet = dict(state, protocol='shakhr-drive-1', board=os.environ['DRIVE_ID'],
                          challenge=self.challenge, generation=self.generation, manual=manual)
            # Backpressure fails closed instead of delaying the ROS worker.
            self.client.sendall((json.dumps(packet, allow_nan=False) + '\n').encode())
            return None, False
        if now - self.issued >= LEASE:
            raise TimeoutError('Operator reply expired')
        try:
            part = self.client.recv(1024)
        except BlockingIOError:
            return None, False
        if not part:
            raise ConnectionError('Operator left')
        self.buffer.extend(part)
        if len(self.buffer) > 1024:
            raise ValueError('Oversized input')
        if b'\n' not in self.buffer:
            return None, False
        packet = json.loads(self.buffer)
        self.buffer.clear()
        if not isinstance(packet, dict) or packet.get('challenge') != self.challenge:
            raise ValueError('Unexpected operator reply')
        self.challenge = None
        action = packet['action']
        generation = packet['generation']
        drive, yaw, speed = packet['drive'], packet['yaw'], packet['speed']
        if (type(generation) is not int or generation < self.generation
                or type(speed) is not int or not 0 <= speed <= MAX_PERCENT
                or any(type(v) is not int or v not in (-1, 0, 1) for v in (drive, yaw))
                or action not in ('input', 'pause', 'arm', 'disarm')
                or (action != 'input' and (drive or yaw))
                or ((action in ('arm', 'disarm')) != (generation > self.generation))
                or (not manual and (action == 'arm' or drive or yaw))):
            raise ValueError('Invalid input')
        self.generation = generation
        self.updated = self.issued
        scale = min(MAX_RPM * speed / 100., 20.) / max(1, abs(drive) + abs(yaw))
        self.target = (scale * (drive - yaw), scale * (drive + yaw)) * 2
        return {'arm': True, 'disarm': False}.get(action), action == 'pause'


class Drive:
    def __init__(self, node, mode):
        self.node = node
        self.stopping = False
        self.data = None
        self.received = -math.inf
        self.bridge = None
        if mode == 'manual':
            self.bridge = BlackPillBridge(node, lambda *_: None)
        elif mode == 'telemetry':
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            node.create_subscription(Float32MultiArray, '/wheel_state', self.receive, qos)
        else:
            raise ValueError('Expected telemetry or manual')

    def receive(self, msg):
        self.data = wheel_sample(msg)
        self.received = time.monotonic()

    def snapshot(self):
        now = time.monotonic()
        source = self.bridge or self
        age = now - source.received
        data = source.data if age <= STALE else None
        if self.bridge:
            fault = self.bridge.fault(now)
            return dict(data=data, age=age if data else None, target=self.bridge.target,
                        phase=self.bridge.phase, healthy=not fault, message=fault or self.bridge.message)
        return dict(data=data, age=age if data else None, target=ZERO, phase='idle',
                    healthy=False, message='Read only' if data else 'Waiting for /wheel_state')

    def shutdown(self, *_):
        self.stopping = True

    def serve(self, server):
        session = None
        try:
            while rclpy.ok() and not self.stopping:
                # Bound network work to a single small frame per ROS iteration.
                rclpy.spin_once(self.node, timeout_sec=.003)
                if self.stopping:
                    break
                try:
                    client, _ = server.accept()
                except BlockingIOError:
                    pass
                else:
                    if session:
                        client.close()
                    else:
                        session = Session(client)
                        print('Operator connected')
                if not session:
                    continue
                try:
                    bridge = self.bridge
                    if bridge and bridge.phase != 'idle' and time.monotonic() - session.updated >= LEASE:
                        raise TimeoutError('Motion lease expired')
                    request, pause = session.exchange(self.snapshot(), bridge is not None)
                    if bridge:
                        bridge.tick(request, session.target, session.updated, pause=pause)
                except (OSError, ValueError, KeyError, TypeError, OverflowError) as error:
                    if self.bridge:
                        self.bridge.stop('Operator session ended')
                    session.client.close()
                    session = None
                    print('Disconnected:', error)
        finally:
            if session:
                session.client.close()
            if self.bridge and rclpy.ok():
                self.bridge.stop('Gateway shutdown')
                # Keep DDS alive briefly to deliver the final disarm and neutral setpoints.
                time.sleep(.1)


def main():
    mode = os.environ['DRIVE_MODE']
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('jetson_drive')
    try:
        drive = Drive(node, mode)
        for sig in (signal.SIGTERM, signal.SIGINT):
            signal.signal(sig, drive.shutdown)
        with socket.socket(socket.AF_UNIX) as server:
            SOCKET.unlink(missing_ok=True)
            server.bind(str(SOCKET))
            SOCKET.chmod(0o600)
            server.listen(1)
            server.setblocking(False)
            print('Jetson', mode, os.environ['DRIVE_ID'], 'waiting for SSH client')
            drive.serve(server)
    finally:
        SOCKET.unlink(missing_ok=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
