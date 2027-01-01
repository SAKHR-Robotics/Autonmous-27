"""Backend-owned module processes. Local Unix socket, forwarded over SSH for remote operators."""
import base64
from collections import deque
import json
import os
from pathlib import Path
import signal
import socketserver
import subprocess
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message
import yaml

ROOT = Path(__file__).resolve().parents[2]
RUN = Path('/run/shakhr')
DATA = Path('/data')


def config(path):
    return yaml.safe_load((ROOT / path).read_text())


DEPS = config('Supervisor/config/modules.yaml')
PRESETS = config('Supervisor/config/presets.yaml')
CAMERA = '/camera/image_raw'
CLOUD = '/camera/depth/color/points'
FILTERED = '/odometry/filtered'
TOPICS = {
    CAMERA: 'sensor_msgs/msg/Image', '/camera/depth/image_raw': 'sensor_msgs/msg/Image',
    '/camera/camera_info': 'sensor_msgs/msg/CameraInfo', CLOUD: 'sensor_msgs/msg/PointCloud2',
    '/imu/data': 'sensor_msgs/msg/Imu', FILTERED: 'nav_msgs/msg/Odometry',
    '/map': 'nav_msgs/msg/OccupancyGrid', '/terrain/diagnostics': 'diagnostic_msgs/msg/DiagnosticArray',
    '/marker_detections': 'marker_detection_msgs/msg/MarkerDetectionArray',
    '/control/state': 'std_msgs/msg/String', '/wheel_state': 'std_msgs/msg/Float32MultiArray',
    '/plan': 'nav_msgs/msg/Path',
}


def dependencies(names):
    result = set(names)
    for name in reversed(DEPS):
        if name in result:
            result.update(DEPS[name])
    return result


def command(name, settings, simulated):
    clock = 'use_sim_time:=' + str(simulated).lower()
    launch = ['ros2', 'launch']
    if name == 'camera':
        return settings['camera_command']
    if name == 'recording':
        return ['ros2', 'bag', 'record', '-o', str(DATA / f'bag-{time.time_ns()}'),
                settings['odometry'], '/imu/data', '/tf', '/tf_static', '/wheel_state',
                FILTERED, '/map', '/plan', '/control/state']
    specs = {
        'localization': ['rover_slam', 'slam_bringup.launch.py', 'launch_rtabmap:=false',
                         'odom_topic:=' + settings['odometry']],
        'slam': ['rover_slam', 'slam_bringup.launch.py', 'launch_ekf:=false',
                 'database_path:=' + str(DATA / 'rtabmap.db'), 'delete_db_on_start:=false'],
        'terrain': ['terrain_geometry', 'terrain.launch.py', 'terrain_profile:=mars_rover1'],
        'markers': ['marker_detection', 'marker_detection.launch.py'],
        'planning': ['erc_path_planner', 'path_planning.launch.py', 'use_slam:=true',
                     'autostart:=false', 'guard_output:=' + settings['navigation_output']],
    }
    return launch + specs[name] + [clock]


class Manager:
    def __init__(self, node, environment):
        self.node = node
        self.environment = environment
        self.sim = environment == 'simulation'
        self.settings = config(f'Bringup/config/{environment}.yaml')
        self.desired = set()
        self.processes = {}
        self.stopping = {}
        self.failed = {}
        self.logs = {key: deque(maxlen=70) for key in DEPS}
        self.stamps = {}
        self.control = {}
        self.frame = self.map_image = ''
        self.plan = []
        self.pose = None
        self.last_image = self.last_map = 0
        self.cpu = (0, 0)
        self.odometry = self.settings['odometry']
        for topic, kind in {**TOPICS, self.odometry: 'nav_msgs/msg/Odometry'}.items():
            qos = (QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                   if topic == '/map' else qos_profile_sensor_data)
            node.create_subscription(get_message(kind), topic,
                                     lambda msg, t=topic: self.receive(t, msg), qos)

    def receive(self, topic, msg):
        now = time.monotonic()
        self.stamps[topic] = now
        if topic == '/control/state' and self.sim:
            self.control = json.loads(msg.data)
        elif topic == '/wheel_state' and not self.sim:
            from .monitor import drive_feedback
            state = drive_feedback(msg.data)
            self.control = dict(phase='DISARMED' if state.get('armed') is False
                                and state.get('stationary') else 'Check drive')
        elif topic == FILTERED:
            pos = msg.pose.pose.position
            self.pose = [round(pos.x, 2), round(pos.y, 2)]
        elif topic == '/plan':
            self.plan = [[p.pose.position.x, p.pose.position.y] for p in msg.poses[::4]][:500]
        elif topic == CAMERA and 'stream' in self.desired and now - self.last_image > .25:
            self.last_image = now
            if msg.encoding in ('bgr8', 'rgb8', 'bgra8', 'rgba8') and msg.width and msg.height:
                channels = 4 if 'a' in msg.encoding else 3
                if msg.step < msg.width * channels or len(msg.data) != msg.height * msg.step:
                    return
                pixels = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
                img = pixels[:, :msg.width*channels].reshape(msg.height, msg.width, channels)[:, :, :3]
                if msg.encoding.startswith('rgb'):
                    img = img[:, :, ::-1]
                self.frame = self.jpeg(img, 480)
        elif topic == '/map' and now - self.last_map > 1:
            self.last_map = now
            info = msg.info
            if len(msg.data) == info.width * info.height and len(msg.data) and info.resolution > 0:
                data = np.asarray(msg.data).reshape(info.height, info.width)
                img = np.where(data < 0, 125, 255 - data.astype(float)*2.55).astype('uint8')
                img = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
                origin = info.origin.position
                def pixel(point):
                    return (int((point[0]-origin.x)/info.resolution), int((point[1]-origin.y)/info.resolution))
                if self.fresh('/plan', 3):
                    for point in self.plan:
                        cv2.circle(img, pixel(point), 2, (255, 120, 0), -1)
                self.map_image = self.jpeg(cv2.flip(img, 0), 400)

    @staticmethod
    def jpeg(image, width):
        height = max(1, min(640, int(image.shape[0]*width/image.shape[1])))
        ok, data = cv2.imencode('.jpg', cv2.resize(image, (width, height)), [cv2.IMWRITE_JPEG_QUALITY, 70])
        return base64.b64encode(data).decode() if ok else ''

    def fresh(self, topic, ttl=2):
        if topic == '/map':
            return bool(self.map_image) and self.node.count_publishers(topic) == 1
        return time.monotonic() - self.stamps.get(topic, -100) < ttl

    def request(self, op, key):
        if op == 'status':
            return
        if op == 'preset' and key in PRESETS:
            desired = dependencies(PRESETS[key])
        elif op == 'start' and key in DEPS:
            desired = self.desired | dependencies([key])
        elif op == 'stop' and key in DEPS:
            desired = {k for k in self.desired if key not in dependencies([k])}
        else:
            raise ValueError('Unknown module request')
        if self.desired - desired:
            topic = '/control/state' if self.sim else '/wheel_state'
            if (not self.fresh(topic, .6) or self.control.get('phase') not in ('DISARMED', 'INITIALIZING')
                    or self.control.get('mode', 'manual') != 'manual'):
                raise ValueError('Switch to Manual, disarm and confirm stationary feedback first.')
        self.desired = desired
        self.failed.clear()
        self.reconcile()

    def missing(self, key):
        inputs = {
            'stream': [CAMERA], 'localization': [self.odometry, '/imu/data'],
            'slam': [FILTERED, CAMERA, '/camera/depth/image_raw', '/camera/camera_info'],
            'markers': [CAMERA, '/camera/camera_info'], 'terrain': [CLOUD],
            'planning': ['/map', FILTERED, '/terrain/diagnostics'],
        }
        return [topic for topic in inputs.get(key, []) if not self.fresh(topic, 5 if topic == '/map' else 2)]

    def launch(self, key):
        args = command(key, self.settings, self.sim)
        if not args:
            return
        log = self.logs[key]
        log.append('Starting ' + key)
        proc = subprocess.Popen(args, start_new_session=True, stdout=subprocess.PIPE,
                                stderr=subprocess.STDOUT, text=True, errors='replace')
        if key == 'slam':
            self.map_image = ''
            self.last_map = 0
        self.processes[key] = proc

        def drain():
            with proc.stdout:
                for line in proc.stdout:
                    log.append(line.rstrip()[:500])
        threading.Thread(target=drain, daemon=True).start()

    def reconcile(self):
        now = time.monotonic()
        for key in reversed(DEPS):
            proc = self.processes.get(key)
            if not proc:
                continue
            if proc.poll() is not None:
                if key not in self.stopping:
                    self.failed[key] = f'Exited {proc.returncode} · check logs'
                self.stopping.pop(key, None)
                del self.processes[key]
                continue
            if self.stopping:
                for pending, since in self.stopping.items():
                    if pending == key and now - since > 12:
                        os.killpg(proc.pid, signal.SIGKILL if now - since > 18 else signal.SIGTERM)
                continue
            if key not in self.desired:
                self.stopping[key] = now
                os.killpg(proc.pid, signal.SIGINT)
                break
        if self.stopping:
            return
        for key in DEPS:
            if (key in self.desired and key not in self.processes and key not in self.failed
                    and key != 'stream' and not self.missing(key)):
                try:
                    self.launch(key)
                except OSError as exc:
                    self.failed[key] = str(exc)

    def status(self, key):
        if key in self.stopping:
            return 'Stopping'
        if key in self.failed:
            return self.failed[key]
        if key not in self.desired:
            return 'Stopping' if key in self.processes else 'Off'
        missing = self.missing(key)
        if missing:
            return 'Waiting for ' + ', '.join(missing)
        if key == 'camera' and not self.settings['camera_command']:
            return 'External · live' if self.fresh(CAMERA) else 'Waiting for camera driver'
        if key != 'stream' and key not in self.processes:
            return 'Queued'
        topic = {'localization': FILTERED, 'slam': '/map', 'markers': '/marker_detections',
                 'terrain': '/terrain/diagnostics', 'camera': CAMERA}.get(key)
        if topic and not self.fresh(topic, 5 if key == 'slam' else 2):
            return 'Waiting for ' + topic
        if key == 'planning':
            return self.control.get('nav', 'Inactive') if 'planner_server' in self.node.get_node_names() else 'Starting'
        return 'Running'

    def resources(self):
        ticks = list(map(int, Path('/proc/stat').read_text().splitlines()[0].split()[1:9]))
        total, idle = sum(ticks), sum(ticks[3:5])
        used = 100*(1-(idle-self.cpu[1])/max(1, total-self.cpu[0]))
        self.cpu = total, idle
        mem = {line.split(':')[0]: int(line.split()[1]) for line in Path('/proc/meminfo').read_text().splitlines()[:3]}
        stats = [f'CPU {used:.0f}%', f"RAM {(mem['MemTotal']-mem['MemAvailable'])/1048576:.1f}/{mem['MemTotal']/1048576:.1f} GiB"]
        for label, pattern, divisor, unit in [('GPU', 'devices/platform/*gpu*/load', 10, '%'),
                                              ('Temp', 'class/thermal/thermal_zone*/temp', 1000, '°C')]:
            values = []
            for path in Path('/sys').glob(pattern):
                try:
                    values.append(int(path.read_text()) / divisor)
                except (OSError, ValueError):
                    pass
            stats.append(f'{label} {max(values):.0f}{unit}' if values else label+' unavailable')
        return '   ·   '.join(stats)

    def reply(self, msg):
        op, key = msg.get('op'), msg.get('key')
        if op == 'logs' and key in DEPS:
            return {'logs': '\n'.join(self.logs[key].copy()) or 'No process output yet'}
        self.request(op, key)
        return dict(environment=self.environment, modules={k: self.status(k) for k in DEPS},
                    enabled=sorted(self.desired), resources=self.resources(), phase=self.control.get('phase'),
                    odometry=self.fresh(self.odometry), imu=self.fresh('/imu/data'),
                    pose=self.pose if self.fresh(FILTERED) else None,
                    frame=self.frame if 'stream' in self.desired and self.fresh(CAMERA) else '',
                    map=self.map_image if self.fresh('/map', 5) else '')


class Handler(socketserver.StreamRequestHandler):
    timeout = .75

    def handle(self):
        try:
            msg = json.loads(self.rfile.readline(1024))
            result = self.server.manager.reply(msg)
        except (ValueError, TypeError, AttributeError, OSError) as exc:
            result = {'error': str(exc)}
        self.wfile.write(json.dumps(result).encode()+b'\n')


def main():
    environment = sys.argv[1]
    if os.environ.get('ROS_DOMAIN_ID') != {'simulation': '175', 'physical': '0'}[environment]:
        raise RuntimeError('Incorrect backend domain')
    rclpy.init(args=[])
    node = rclpy.create_node('rover_module_manager')
    manager = Manager(node, environment)
    path = RUN / 'modules.sock'
    path.unlink(missing_ok=True)
    with socketserver.UnixStreamServer(str(path), Handler) as server:
        server.manager = manager
        server.timeout = .01
        path.chmod(0o600)
        if os.getuid() == 0 and 'ROVER_UID' in os.environ:
            os.chown(path, int(os.environ['ROVER_UID']), int(os.environ['ROVER_GID']))
        try:
            while rclpy.ok():
                for _ in range(18):
                    rclpy.spin_once(node, timeout_sec=.001)
                server.handle_request()
                manager.reconcile()
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        finally:
            path.unlink(missing_ok=True)
            manager.desired.clear()
            while manager.processes:
                manager.reconcile()
                time.sleep(.1)
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
