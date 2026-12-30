"""Host-only Docker lifecycle. The GUI can request a drive connection, never arbitrary Docker commands."""

import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile

REGISTRY = Path(__file__).resolve().parents[2] / 'Hardware/micro_ros/boards.yaml'
DRIVE = json.loads(REGISTRY.read_text())['drive']
NAME = DRIVE['agent']
IMAGE = 'microros/micro-ros-agent:jazzy'
DEFAULT_DEVICE = DRIVE['device']


def docker(*args):
    return subprocess.check_output(['docker', *args], text=True, timeout=12).strip()


def connect_drive():
    device = os.environ.get('ROVER_DRIVE_DEVICE') or DEFAULT_DEVICE
    if not DRIVE['enabled'] or not device:
        raise RuntimeError('Enable drive and set a verified USB device first.')
    path = Path(device)
    if not path.is_char_device():
        raise RuntimeError(f'Drive USB missing: {path}. Check the cable and ROVER_DRIVE_DEVICE.')
    port = str(path.resolve())
    if NAME in docker('ps', '--format', '{{.Names}}').splitlines():
        info = json.loads(docker('inspect', NAME))[0]
        config = info['Config']
        host = info['HostConfig']
        env = dict(item.split('=', 1) for item in config['Env'] if '=' in item)
        devices = {item['PathInContainer']: item['PathOnHost'] for item in host['Devices'] or []}
        cmd = config['Cmd'] or []
        if (config['Image'] != IMAGE or host['NetworkMode'] != 'host'
                or env.get('ROS_DOMAIN_ID', '0') != '0' or cmd[:2] != ['serial', '--dev']
                or len(cmd) < 3 or devices.get(cmd[2]) != port):
            raise RuntimeError(f'Existing {NAME} has a different USB or ROS configuration. Check it first.')
        return None  # Borrowed. Never stop a manually started agent.
    return docker('run', '-d', '--pull=never', '--rm', '--name', NAME, '--network=host',
                  '--device', f'{port}:/dev/rover_drive', '-e', 'ROS_DOMAIN_ID=0',
                  '-e', 'FASTDDS_BUILTIN_TRANSPORTS=UDPv4', IMAGE,
                  'serial', '--dev', '/dev/rover_drive', '-b', str(DRIVE['baudrate']), '-v4')


def serve_connection(client, gui):
    owned = None
    try:
        owned = connect_drive()
        client.sendall(b'OK')
        client.settimeout(.3)
        while gui.poll() is None:
            try:
                if not client.recv(1):
                    break
            except socket.timeout:
                continue
    except (RuntimeError, OSError, subprocess.SubprocessError) as exc:
        print(exc, file=sys.stderr)
        try:
            client.sendall(str(exc).encode())
        except OSError:
            pass
    finally:
        if owned:
            subprocess.run(['docker', 'stop', '--time', '2', owned], check=False)


def main(compose, mode=None):
    gui_args = ['--select-environment'] if mode is None else ['--physical-mode', mode]
    with tempfile.TemporaryDirectory(prefix='sakhr-') as folder, socket.socket(socket.AF_UNIX) as server:
        server.bind(folder + '/drive.sock')
        server.listen(1)
        server.settimeout(.3)
        gui = subprocess.Popen([
            'docker', 'compose', '-f', compose, 'run', '--rm', '-T',
            '--name', 'sakhr_rover_session', '-v', f'{folder}:/run/sakhr:ro',
            '-e', 'FASTDDS_BUILTIN_TRANSPORTS=UDPv4', 'gui_teleop',
            'bash', '-c', 'source /opt/ros/jazzy/setup.bash && '
            'export PYTHONPATH="/workspace/Hardware/boards/hv_d:$PYTHONPATH" && '
            'exec /usr/bin/python3 /gui/control_station.py "$@"', 'rover-gui', *gui_args])
        try:
            while gui.poll() is None:
                try:
                    client, _ = server.accept()
                except socket.timeout:
                    continue
                with client:
                    serve_connection(client, gui)
            return gui.returncode
        finally:
            if gui.poll() is None:
                gui.terminate()
                gui.wait()


if __name__ == '__main__':
    sys.exit(main(*sys.argv[1:]))
